//! ArduPilot's published parameter documentation, which advises and never overrides the vehicle.
//! A stable release gets its own, kept on disk for good; any other firmware gets the latest.

use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, SystemTime};

use ap_mcp_core::{FirmwareVersion, VehicleKind};
use serde::{Deserialize, Serialize};
use tokio::sync::Mutex;

const DOCS_URL_BASE: &str = "https://autotest.ardupilot.org/Parameters";
const DOCS_FILE: &str = "apm.pdef.json";
const VERSIONED_DOCS_FILE: &str = "apm.pdef.xml";
/// A stable release's cached copy is named `{firmware}-stable-{version}.pdef.xml`.
const VERSIONED_CACHE_MARK: &str = "-stable-";
const VERSIONED_CACHE_SUFFIX: &str = ".pdef.xml";
/// How long a downloaded copy of the latest documentation is used before it is fetched again.
const CACHE_MAX_AGE: Duration = Duration::from_secs(7 * 24 * 60 * 60);
const DOWNLOAD_TIMEOUT: Duration = Duration::from_secs(30);
const CACHE_DIR_NAME: &str = "ap_mcp";
/// How much a query word found in the name counts, against one found in the text.
const NAME_MATCH_WEIGHT: usize = 3;

/// What is documented about one parameter.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ParamDoc {
    /// Full parameter name.
    pub name: String,
    /// Short human title.
    pub display_name: String,
    /// What the parameter does.
    pub description: String,
    /// Units of the value, when it has any.
    pub units: Option<String>,
    /// Lowest and highest documented value.
    pub range: Option<(f32, f32)>,
    /// The meaning of each allowed value, for parameters that are a choice.
    pub values: BTreeMap<String, String>,
    /// The meaning of each bit, for parameters that are a set of flags.
    pub bitmask: BTreeMap<String, String>,
    /// Whether the vehicle sets this itself.
    pub read_only: bool,
    /// Whether a change only takes effect after a reboot.
    pub reboot_required: bool,
}

impl ParamDoc {
    /// Checks a new value against what is documented, saying what is wrong with it.
    pub fn check_value(&self, value: f32) -> Result<(), String> {
        let name = &self.name;
        if let Some((low, high)) = self.range {
            if value < low || value > high {
                return Err(format!(
                    "{value} is outside the documented range of {name}, {low} to {high}"
                ));
            }
        } else if !self.values.is_empty() {
            let allowed = self
                .values
                .keys()
                .any(|key| key.parse::<f32>().is_ok_and(|choice| choice == value));
            if !allowed {
                let choices = self
                    .values
                    .iter()
                    .map(|(key, meaning)| format!("{key} ({meaning})"))
                    .collect::<Vec<_>>()
                    .join(", ");
                return Err(format!(
                    "{value} is not a documented value of {name}; the choices are {choices}"
                ));
            }
        }
        Ok(())
    }
}

/// One parameter as the documentation file spells it.
#[derive(Deserialize)]
#[serde(rename_all = "PascalCase")]
struct RawDoc {
    #[serde(default)]
    display_name: String,
    #[serde(default)]
    description: String,
    units: Option<String>,
    range: Option<RawRange>,
    #[serde(default)]
    values: BTreeMap<String, String>,
    #[serde(default)]
    bitmask: BTreeMap<String, String>,
    read_only: Option<String>,
    reboot_required: Option<String>,
}

#[derive(Deserialize)]
struct RawRange {
    low: String,
    high: String,
}

fn is_true(flag: Option<&str>) -> bool {
    flag == Some("True")
}

/// The version numbers of a stable release.
type Release = (u8, u8, u8);

fn release_text((major, minor, patch): Release) -> String {
    format!("{major}.{minor}.{patch}")
}

/// The documentation for one firmware.
#[derive(Debug, Default)]
pub struct ParamDocSet {
    by_name: BTreeMap<String, ParamDoc>,
    /// The stable release this describes, such as `4.7.1`; `None` for the latest.
    pub version: Option<String>,
}

impl ParamDocSet {
    /// Reads a documentation file's text. Entries that are not parameters are skipped.
    pub fn parse(json: &str) -> Result<Self, String> {
        let groups: BTreeMap<String, BTreeMap<String, serde_json::Value>> =
            serde_json::from_str(json)
                .map_err(|e| format!("the parameter documentation is not readable: {e}"))?;
        let mut by_name = BTreeMap::new();
        for (name, raw) in groups.into_values().flatten() {
            let Ok(raw) = serde_json::from_value::<RawDoc>(raw) else {
                continue;
            };
            let range = raw
                .range
                .and_then(|r| Some((r.low.trim().parse().ok()?, r.high.trim().parse().ok()?)));
            let doc = ParamDoc {
                name: name.clone(),
                display_name: raw.display_name,
                description: raw.description,
                units: raw.units,
                range,
                values: raw.values,
                bitmask: raw.bitmask,
                read_only: is_true(raw.read_only.as_deref()),
                reboot_required: is_true(raw.reboot_required.as_deref()),
            };
            by_name.insert(name, doc);
        }
        Ok(Self {
            by_name,
            version: None,
        })
    }

    /// Reads the XML form of a documentation file, which is how each stable
    /// release's documentation is published.
    pub fn parse_xml(xml: &str) -> Result<Self, String> {
        let document = roxmltree::Document::parse(xml)
            .map_err(|e| format!("the parameter documentation is not readable: {e}"))?;
        let mut by_name = BTreeMap::new();
        for param in document.descendants().filter(|n| n.has_tag_name("param")) {
            // Vehicle parameters are named like `ArduCopter:DISARM_DELAY`.
            let Some(name) = param.attribute("name").and_then(|n| n.rsplit(':').next()) else {
                continue;
            };
            let field = |wanted: &str| {
                param
                    .children()
                    .find(|n| n.has_tag_name("field") && n.attribute("name") == Some(wanted))
                    .and_then(|n| n.text())
                    .map(str::trim)
            };
            let coded = |group: &str| -> BTreeMap<String, String> {
                param
                    .children()
                    .filter(|n| n.has_tag_name(group))
                    .flat_map(|n| n.children())
                    .filter_map(|n| {
                        Some((n.attribute("code")?.to_owned(), n.text()?.trim().to_owned()))
                    })
                    .collect()
            };
            let range = field("Range").and_then(|text| {
                let mut ends = text.split_whitespace().map(str::parse::<f32>);
                Some((ends.next()?.ok()?, ends.next()?.ok()?))
            });
            let doc = ParamDoc {
                name: name.to_owned(),
                display_name: param.attribute("humanName").unwrap_or_default().to_owned(),
                description: param
                    .attribute("documentation")
                    .unwrap_or_default()
                    .to_owned(),
                units: field("Units").map(str::to_owned),
                range,
                values: coded("values"),
                bitmask: coded("bitmask"),
                read_only: is_true(field("ReadOnly")),
                reboot_required: is_true(field("RebootRequired")),
            };
            by_name.insert(name.to_owned(), doc);
        }
        Ok(Self {
            by_name,
            version: None,
        })
    }

    /// Reads a documentation file in either form.
    fn parse_any(text: &str) -> Result<Self, String> {
        if text.trim_start().starts_with('<') {
            Self::parse_xml(text)
        } else {
            Self::parse(text)
        }
    }

    /// What this describes, for telling the user.
    pub fn describes(&self) -> String {
        match &self.version {
            Some(version) => format!("ArduPilot {version}"),
            None => "the latest ArduPilot".to_owned(),
        }
    }

    /// What is documented about a parameter, by its full name.
    pub fn get(&self, name: &str) -> Option<&ParamDoc> {
        self.by_name.get(name)
    }

    /// How many parameters are documented.
    pub fn len(&self) -> usize {
        self.by_name.len()
    }

    /// Whether nothing is documented.
    pub fn is_empty(&self) -> bool {
        self.by_name.is_empty()
    }

    /// The parameters that best match the words in `query`, best first.
    ///
    /// Every word must appear somewhere in the parameter's name, title or description.
    pub fn search(&self, query: &str, limit: usize) -> Vec<&ParamDoc> {
        let words: Vec<String> = query
            .split_whitespace()
            .map(str::to_ascii_lowercase)
            .collect();
        if words.is_empty() {
            return Vec::new();
        }
        let mut scored: Vec<(usize, &ParamDoc)> = self
            .by_name
            .values()
            .filter_map(|doc| {
                let name = doc.name.to_ascii_lowercase();
                let text = format!("{} {}", doc.display_name, doc.description).to_ascii_lowercase();
                let mut score = 0;
                for word in &words {
                    if name.contains(word.as_str()) {
                        score += NAME_MATCH_WEIGHT;
                    } else if text.contains(word.as_str()) {
                        score += 1;
                    } else {
                        return None;
                    }
                }
                Some((score, doc))
            })
            .collect();
        // Stable, so equal scores stay in name order.
        scored.sort_by_key(|(score, _)| std::cmp::Reverse(*score));
        scored.into_iter().take(limit).map(|(_, doc)| doc).collect()
    }
}

/// Where the documentation comes from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DocSource {
    /// Downloaded from ArduPilot's site on first use and kept for a week.
    Download,
    /// One file, used for every vehicle.
    File(PathBuf),
    /// No documentation; nothing is downloaded.
    Off,
}

/// A firmware and, for one stable release's documentation, the release.
type DocKey = (VehicleKind, Option<Release>);

/// Parameter documentation, loaded the first time it is needed.
pub struct ParamDocs {
    source: DocSource,
    /// Where downloads are kept between runs, when the platform has such a place.
    cache_dir: Option<PathBuf>,
    /// One set used for every vehicle, when it is already in memory.
    fixed: Option<Arc<ParamDocSet>>,
    loaded: Mutex<HashMap<DocKey, Arc<ParamDocSet>>>,
}

impl ParamDocs {
    /// Documentation from `source`. Nothing is read or downloaded until it is asked for.
    pub fn new(source: DocSource) -> Self {
        Self::with_cache_dir(source, cache_dir())
    }

    /// As [`ParamDocs::new`], keeping downloads in `cache_dir`.
    pub fn with_cache_dir(source: DocSource, cache_dir: Option<PathBuf>) -> Self {
        Self {
            source,
            cache_dir,
            fixed: None,
            loaded: Mutex::new(HashMap::new()),
        }
    }

    /// Documentation that is already in memory, for every vehicle.
    pub fn fixed(set: ParamDocSet) -> Self {
        Self {
            fixed: Some(Arc::new(set)),
            ..Self::with_cache_dir(DocSource::Off, None)
        }
    }

    /// The documentation for a vehicle, or why there is none: its stable release's
    /// own when that is published, otherwise the latest.
    pub async fn for_vehicle(
        &self,
        kind: VehicleKind,
        firmware: Option<&FirmwareVersion>,
    ) -> Result<Arc<ParamDocSet>, String> {
        if let Some(set) = &self.fixed {
            return Ok(Arc::clone(set));
        }
        let release = firmware.and_then(FirmwareVersion::stable_release);
        if self.source == DocSource::Download
            && let Some(release) = release
        {
            match self.load(kind, Some(release)).await {
                Ok(set) => return Ok(set),
                Err(reason) => tracing::warn!("{reason}; using the latest documentation"),
            }
        }
        self.load(kind, None).await
    }

    /// The other stable releases, among those already kept on disk, that
    /// document a parameter. This is what tells a renamed parameter from a typo.
    pub async fn releases_documenting(&self, kind: VehicleKind, name: &str) -> Vec<String> {
        let mut found = Vec::new();
        for release in self.cached_releases(kind) {
            if let Ok(set) = self.load(kind, Some(release)).await
                && set.get(name).is_some()
            {
                found.push(release_text(release));
            }
        }
        found
    }

    /// The stable releases whose documentation is on disk, oldest first.
    fn cached_releases(&self, kind: VehicleKind) -> Vec<Release> {
        let (Some(dir), Some(firmware)) = (&self.cache_dir, versioned_directory(kind)) else {
            return Vec::new();
        };
        let prefix = format!("{firmware}{VERSIONED_CACHE_MARK}");
        let mut releases: Vec<Release> = std::fs::read_dir(dir)
            .into_iter()
            .flatten()
            .flatten()
            .filter_map(|entry| {
                let file = entry.file_name();
                let version = file
                    .to_str()?
                    .strip_prefix(&prefix)?
                    .strip_suffix(VERSIONED_CACHE_SUFFIX)?;
                let mut numbers = version.split('.').map(str::parse::<u8>);
                Some((
                    numbers.next()?.ok()?,
                    numbers.next()?.ok()?,
                    numbers.next()?.ok()?,
                ))
            })
            .collect();
        releases.sort_unstable();
        releases
    }

    /// Loads one set, from memory, then disk, then ArduPilot's site.
    async fn load(
        &self,
        kind: VehicleKind,
        release: Option<Release>,
    ) -> Result<Arc<ParamDocSet>, String> {
        let mut loaded = self.loaded.lock().await;
        if let Some(set) = loaded.get(&(kind, release)) {
            return Ok(Arc::clone(set));
        }
        let none_for_kind = || format!("there is no parameter documentation for a {kind:?}");
        let text = match (&self.source, release) {
            (DocSource::Off, _) => {
                return Err("parameter documentation is switched off".to_owned());
            }
            (DocSource::File(path), _) => read_file(path)?,
            (DocSource::Download, None) => {
                let firmware = firmware_directory(kind).ok_or_else(none_for_kind)?;
                let cached = self
                    .cache_dir
                    .as_ref()
                    .map(|dir| dir.join(format!("{firmware}-{DOCS_FILE}")));
                let url = format!("{DOCS_URL_BASE}/{firmware}/{DOCS_FILE}");
                fetch(cached, url, Some(CACHE_MAX_AGE)).await?
            }
            (DocSource::Download, Some(release)) => {
                let firmware = versioned_directory(kind).ok_or_else(none_for_kind)?;
                let version = release_text(release);
                let cached = self.cache_dir.as_ref().map(|dir| {
                    dir.join(format!(
                        "{firmware}{VERSIONED_CACHE_MARK}{version}{VERSIONED_CACHE_SUFFIX}"
                    ))
                });
                let url = format!(
                    "{DOCS_URL_BASE}/versioned/{firmware}/stable-{version}/{VERSIONED_DOCS_FILE}"
                );
                // A release never changes, so its copy is kept for good.
                fetch(cached, url, None).await?
            }
        };
        let mut set = ParamDocSet::parse_any(&text)?;
        set.version = release.map(release_text);
        let set = Arc::new(set);
        loaded.insert((kind, release), Arc::clone(&set));
        Ok(set)
    }
}

/// The directory on ArduPilot's site holding a firmware's latest documentation.
fn firmware_directory(kind: VehicleKind) -> Option<&'static str> {
    match kind {
        VehicleKind::Copter => Some("ArduCopter"),
        VehicleKind::Plane => Some("ArduPlane"),
        VehicleKind::Rover => Some("Rover"),
        VehicleKind::Sub => Some("ArduSub"),
        VehicleKind::Other => None,
    }
}

/// The directory holding a firmware's documentation for each stable release.
fn versioned_directory(kind: VehicleKind) -> Option<&'static str> {
    match kind {
        VehicleKind::Copter => Some("Copter"),
        VehicleKind::Plane => Some("Plane"),
        VehicleKind::Rover => Some("Rover"),
        VehicleKind::Sub => Some("Sub"),
        VehicleKind::Other => None,
    }
}

fn read_file(path: &Path) -> Result<String, String> {
    std::fs::read_to_string(path).map_err(|e| format!("could not read {}: {e}", path.display()))
}

/// The per-user cache directory for this program, when the platform has one.
fn cache_dir() -> Option<PathBuf> {
    let base = if cfg!(windows) {
        std::env::var_os("LOCALAPPDATA").map(PathBuf::from)
    } else if cfg!(target_os = "macos") {
        std::env::var_os("HOME").map(|home| PathBuf::from(home).join("Library/Caches"))
    } else {
        std::env::var_os("XDG_CACHE_HOME")
            .map(PathBuf::from)
            .or_else(|| std::env::var_os("HOME").map(|home| PathBuf::from(home).join(".cache")))
    };
    base.map(|base| base.join(CACHE_DIR_NAME))
}

/// Whether a cached copy can be used without downloading again. With no
/// `max_age` any copy can.
fn is_usable(path: &Path, max_age: Option<Duration>) -> bool {
    let Ok(meta) = std::fs::metadata(path) else {
        return false;
    };
    let Some(max_age) = max_age else {
        return true;
    };
    meta.modified()
        .ok()
        .and_then(|modified| SystemTime::now().duration_since(modified).ok())
        .is_some_and(|age| age < max_age)
}

/// Returns the text at `url`, from the copy at `cached` when that can be used.
async fn fetch(
    cached: Option<PathBuf>,
    url: String,
    max_age: Option<Duration>,
) -> Result<String, String> {
    tokio::task::spawn_blocking(move || cached_download(cached.as_deref(), &url, max_age))
        .await
        .map_err(|e| format!("the documentation download did not finish: {e}"))?
}

/// A failed download falls back to an old cached copy when there is one.
fn cached_download(
    cached: Option<&Path>,
    url: &str,
    max_age: Option<Duration>,
) -> Result<String, String> {
    if let Some(path) = cached.filter(|path| is_usable(path, max_age)) {
        return read_file(path);
    }
    match download(url) {
        Ok(text) => {
            if let Some(path) = cached {
                // Failing to save only means the next run downloads again.
                if let Some(dir) = path.parent() {
                    let _ = std::fs::create_dir_all(dir);
                }
                let _ = std::fs::write(path, &text);
            }
            Ok(text)
        }
        Err(reason) => match cached.filter(|path| path.exists()) {
            Some(stale) => {
                tracing::warn!("{reason}; using the older copy at {}", stale.display());
                read_file(stale)
            }
            None => Err(reason),
        },
    }
}

fn download(url: &str) -> Result<String, String> {
    tracing::info!("downloading parameter documentation from {url}");
    let failed = |e: ureq::Error| format!("could not download {url}: {e}");
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .timeout_global(Some(DOWNLOAD_TIMEOUT))
        .build()
        .into();
    let mut response = agent.get(url).call().map_err(failed)?;
    response.body_mut().read_to_string().map_err(failed)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    pub(crate) const SAMPLE: &str = r#"{
        "": {
            "WP_SPD": {
                "Description": "Defines the speed which the aircraft will attempt to maintain horizontally during a waypoint mission",
                "DisplayName": "Waypoint Speed",
                "Range": {"high": "20", "low": "0.1"},
                "Units": "m/s"
            },
            "FRAME_CLASS": {
                "Description": "Controls major frame class for multicopter component",
                "DisplayName": "Frame Class",
                "Values": {"0": "Undefined", "1": "Quad", "2": "Hexa"},
                "RebootRequired": "True"
            }
        },
        "BATT_": {
            "BATT_CAPACITY": {
                "Description": "Capacity of the battery in mAh when full",
                "DisplayName": "Battery capacity",
                "Units": "mAh"
            },
            "BATT_FS_LOW_ACT": {
                "Description": "What action the vehicle should perform if it hits a low battery failsafe",
                "DisplayName": "Low battery failsafe action",
                "Values": {"0": "None", "1": "Land", "2": "RTL"}
            }
        },
        "json": {"version": 0}
    }"#;

    pub(crate) fn sample() -> ParamDocSet {
        ParamDocSet::parse(SAMPLE).unwrap()
    }

    #[test]
    fn parameters_are_read_and_the_version_entry_is_skipped() {
        let set = sample();
        assert_eq!(set.len(), 4);
        let speed = set.get("WP_SPD").unwrap();
        assert_eq!(speed.units.as_deref(), Some("m/s"));
        assert_eq!(speed.range, Some((0.1, 20.0)));
        assert!(set.get("FRAME_CLASS").unwrap().reboot_required);
        assert!(set.get("version").is_none());
    }

    #[test]
    fn a_value_outside_the_range_is_explained() {
        let set = sample();
        let speed = set.get("WP_SPD").unwrap();
        assert!(speed.check_value(5.0).is_ok());
        let e = speed.check_value(50.0).unwrap_err();
        assert!(e.contains("0.1 to 20"), "{e}");
    }

    #[test]
    fn a_value_that_is_not_one_of_the_choices_lists_them() {
        let set = sample();
        let frame = set.get("FRAME_CLASS").unwrap();
        assert!(frame.check_value(1.0).is_ok());
        let e = frame.check_value(9.0).unwrap_err();
        assert!(e.contains("1 (Quad)"), "{e}");
    }

    #[test]
    fn a_parameter_with_no_range_or_choices_accepts_any_value() {
        assert!(
            sample()
                .get("BATT_CAPACITY")
                .unwrap()
                .check_value(1e6)
                .is_ok()
        );
    }

    #[test]
    fn search_needs_every_word_and_prefers_matches_in_the_name() {
        let set = sample();
        let names = |query: &str| -> Vec<&str> {
            set.search(query, 10)
                .iter()
                .map(|d| d.name.as_str())
                .collect()
        };
        assert_eq!(names("battery failsafe"), vec!["BATT_FS_LOW_ACT"]);
        assert_eq!(names("batt"), vec!["BATT_CAPACITY", "BATT_FS_LOW_ACT"]);
        assert_eq!(names("speed"), vec!["WP_SPD"]);
        assert!(names("gimbal").is_empty());
        assert!(names("   ").is_empty());
        assert_eq!(set.search("batt", 1).len(), 1);
    }

    const XML_4_6: &str = r#"<?xml version="1.0"?>
<paramfile>
  <vehicles><parameters name="ArduCopter">
    <param humanName="Disarm delay" name="ArduCopter:DISARM_DELAY" documentation="Delay before automatic disarm" user="Advanced">
      <field name="Units">s</field>
      <field name="Range">0 127</field>
      <field name="RebootRequired">True</field>
    </param>
  </parameters></vehicles>
  <libraries><parameters name="ARMING_">
    <param humanName="Arm Checks to Perform (bitmask)" name="ARMING_CHECK" documentation="Checks prior to arming motor" user="Standard">
      <bitmask><bit code="0">All</bit><bit code="1">Barometer</bit></bitmask>
    </param>
    <param humanName="Require" name="ARMING_REQUIRE" documentation="Arming method" user="Advanced">
      <values><value code="0">Disabled</value><value code="1">Rudder</value></values>
    </param>
  </parameters></libraries>
</paramfile>"#;

    #[test]
    fn the_xml_form_is_read_the_same_way() {
        let set = ParamDocSet::parse_xml(XML_4_6).unwrap();
        assert_eq!(set.len(), 3);
        let delay = set.get("DISARM_DELAY").unwrap();
        assert_eq!(delay.display_name, "Disarm delay");
        assert_eq!(delay.units.as_deref(), Some("s"));
        assert_eq!(delay.range, Some((0.0, 127.0)));
        assert!(delay.reboot_required && !delay.read_only);
        assert_eq!(set.get("ARMING_CHECK").unwrap().bitmask["1"], "Barometer");
        assert_eq!(set.get("ARMING_REQUIRE").unwrap().values["1"], "Rudder");
        assert!(ParamDocSet::parse_xml("<paramfile>").is_err());
    }

    pub(crate) fn stable(major: u8, minor: u8, patch: u8) -> FirmwareVersion {
        FirmwareVersion {
            major,
            minor,
            patch,
            release: ap_mcp_core::ReleaseType::Stable,
            git_hash: None,
        }
    }

    /// A cache directory holding the documentation of two Copter releases.
    pub(crate) fn two_releases(test: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("ap_mcp-{}-{test}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("Copter-stable-4.6.3.pdef.xml"), XML_4_6).unwrap();
        let newer = XML_4_6.replace("ARMING_CHECK", "ARMING_SKIPCHK");
        std::fs::write(dir.join("Copter-stable-4.7.1.pdef.xml"), newer).unwrap();
        dir
    }

    #[tokio::test]
    async fn a_stable_release_gets_its_own_documentation_from_the_copy_on_disk() {
        let dir = two_releases("own");
        let docs = ParamDocs::with_cache_dir(DocSource::Download, Some(dir.clone()));
        let set = docs
            .for_vehicle(VehicleKind::Copter, Some(&stable(4, 7, 1)))
            .await
            .unwrap();
        assert_eq!(set.describes(), "ArduPilot 4.7.1");
        assert!(set.get("ARMING_SKIPCHK").is_some() && set.get("ARMING_CHECK").is_none());
        let older = docs
            .for_vehicle(VehicleKind::Copter, Some(&stable(4, 6, 3)))
            .await
            .unwrap();
        assert!(older.get("ARMING_CHECK").is_some());
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[tokio::test]
    async fn the_releases_on_disk_say_where_else_a_parameter_is_documented() {
        let dir = two_releases("elsewhere");
        let docs = ParamDocs::with_cache_dir(DocSource::Download, Some(dir.clone()));
        let copter = VehicleKind::Copter;
        assert_eq!(
            docs.releases_documenting(copter, "ARMING_CHECK").await,
            vec!["4.6.3"]
        );
        assert_eq!(
            docs.releases_documenting(copter, "DISARM_DELAY").await,
            vec!["4.6.3", "4.7.1"]
        );
        assert!(docs.releases_documenting(copter, "NOPE").await.is_empty());
        assert!(
            docs.releases_documenting(VehicleKind::Plane, "ARMING_CHECK")
                .await
                .is_empty()
        );
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[tokio::test]
    async fn switched_off_documentation_says_so() {
        let docs = ParamDocs::new(DocSource::Off);
        let e = docs
            .for_vehicle(VehicleKind::Copter, None)
            .await
            .unwrap_err();
        assert!(e.contains("switched off"), "{e}");
    }

    #[tokio::test]
    async fn a_missing_file_is_named() {
        let docs = ParamDocs::new(DocSource::File("/nonexistent/pdef.json".into()));
        let e = docs
            .for_vehicle(VehicleKind::Copter, None)
            .await
            .unwrap_err();
        assert!(e.contains("/nonexistent/pdef.json"), "{e}");
    }
}
