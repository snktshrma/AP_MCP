//! The list of skills and the checks every call goes through.

use std::collections::BTreeMap;
use std::future::Future;
use std::pin::Pin;
use std::sync::Arc;

use schemars::JsonSchema;
use serde_json::{Map, Value};

use crate::{
    BackendError, Capability, Profile, RegistryError, Skill, SkillContext, SkillError, SkillInfo,
    SkillOutput,
};

/// The argument every vehicle skill uses to say which vehicle it means.
///
/// The registry reads it to check the vehicle before a skill that changes it runs.
pub const SYSTEM_ID_ARG: &str = "system_id";

type BoxFuture<T> = Pin<Box<dyn Future<Output = T> + Send>>;

/// A skill with its argument type hidden: JSON in, result out.
type Handler =
    Box<dyn Fn(SkillContext, Value) -> BoxFuture<Result<SkillOutput, SkillError>> + Send + Sync>;

/// A skill as the host sees it.
#[derive(Debug, Clone)]
pub struct ToolDescriptor {
    /// The fixed facts about the skill.
    pub info: SkillInfo,
    /// JSON Schema for the skill's arguments.
    pub input_schema: Map<String, Value>,
}

struct Entry {
    descriptor: ToolDescriptor,
    handler: Handler,
}

/// Every skill the server knows, keyed by name.
#[derive(Default)]
pub struct SkillRegistry {
    skills: BTreeMap<&'static str, Entry>,
}

impl SkillRegistry {
    /// An empty registry.
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a skill. Names must be unique.
    pub fn register<S: Skill>(&mut self, skill: S) -> Result<(), RegistryError> {
        let info = skill.info();
        let name = info.name;
        if self.skills.contains_key(name) {
            return Err(RegistryError::Duplicate(name));
        }

        let skill = Arc::new(skill);
        let handler: Handler = Box::new(move |ctx, args| {
            let skill = Arc::clone(&skill);
            Box::pin(async move {
                let args = if args.is_null() {
                    Value::Object(Map::new())
                } else {
                    args
                };
                let parsed: S::Args =
                    serde_json::from_value(args).map_err(|e| SkillError::InvalidArgs {
                        tool: name.to_owned(),
                        reason: e.to_string(),
                    })?;
                skill.run(&ctx, parsed).await
            })
        });

        let descriptor = ToolDescriptor {
            info,
            input_schema: input_schema::<S::Args>(),
        };
        self.skills.insert(
            name,
            Entry {
                descriptor,
                handler,
            },
        );
        Ok(())
    }

    /// The skills this profile offers on a backend with these capabilities, sorted by name.
    pub fn tools(&self, profile: Profile, caps: &[Capability]) -> Vec<&ToolDescriptor> {
        self.skills
            .values()
            .map(|entry| &entry.descriptor)
            .filter(|tool| profile.allows(&tool.info) && caps.contains(&tool.info.capability))
            .collect()
    }

    /// Runs a skill by name, after checking the profile, the backend's capabilities,
    /// the simulator rule and the arguments.
    pub async fn call(
        &self,
        name: &str,
        ctx: &SkillContext,
        args: Value,
    ) -> Result<SkillOutput, SkillError> {
        let entry = self
            .skills
            .get(name)
            .ok_or_else(|| SkillError::Unknown(name.to_owned()))?;
        let info = &entry.descriptor.info;
        let profile = ctx.safety.profile;
        if !profile.allows(info) {
            return Err(SkillError::NotInProfile(name.to_owned(), profile));
        }
        if !ctx.backend.capabilities().contains(&info.capability) {
            return Err(BackendError::Unsupported {
                backend: ctx.backend.name(),
                what: info.name,
            }
            .into());
        }
        if info.class.changes_vehicle() && ctx.safety.simulators_only {
            let vehicle = args
                .get(SYSTEM_ID_ARG)
                .and_then(Value::as_u64)
                .and_then(|id| u8::try_from(id).ok());
            if !ctx.backend.is_simulator(vehicle).await? {
                return Err(SkillError::Refused {
                    tool: name.to_owned(),
                    reason: "the vehicle does not report itself as a simulator, and the server \
                             was started with --simulators-only"
                        .to_owned(),
                });
            }
        }
        (entry.handler)(ctx.clone(), args).await
    }
}

fn input_schema<T: JsonSchema>() -> Map<String, Value> {
    match schemars::schema_for!(T).to_value() {
        Value::Object(schema) => schema,
        // A schema can also be a bare `true`, but MCP requires an object schema.
        _ => Map::from_iter([("type".to_owned(), Value::from("object"))]),
    }
}

#[cfg(test)]
mod tests {
    use async_trait::async_trait;
    use schemars::JsonSchema;
    use serde::Deserialize;
    use serde_json::json;

    use super::*;
    use crate::{FakeBackend, Safety, SafetyClass};

    struct Echo;

    #[derive(Deserialize, JsonSchema)]
    #[serde(deny_unknown_fields)]
    struct EchoArgs {
        text: String,
    }

    #[async_trait]
    impl Skill for Echo {
        type Args = EchoArgs;

        fn info(&self) -> SkillInfo {
            SkillInfo {
                name: "echo",
                description: "Returns the text it was given.",
                class: SafetyClass::Read,
                capability: Capability::VehicleState,
            }
        }

        async fn run(
            &self,
            _ctx: &SkillContext,
            args: EchoArgs,
        ) -> Result<SkillOutput, SkillError> {
            Ok(SkillOutput {
                summary: args.text,
                data: Value::Null,
            })
        }
    }

    #[derive(Deserialize, JsonSchema)]
    #[serde(deny_unknown_fields)]
    struct NoArgs {}

    /// A skill that takes no arguments and always gives the same reply.
    struct Fixed {
        name: &'static str,
        class: SafetyClass,
        reply: &'static str,
    }

    #[async_trait]
    impl Skill for Fixed {
        type Args = NoArgs;

        fn info(&self) -> SkillInfo {
            SkillInfo {
                name: self.name,
                description: "Gives a fixed reply.",
                class: self.class,
                capability: Capability::VehicleState,
            }
        }

        async fn run(&self, _ctx: &SkillContext, _args: NoArgs) -> Result<SkillOutput, SkillError> {
            Ok(SkillOutput {
                summary: self.reply.to_owned(),
                data: Value::Null,
            })
        }
    }

    /// Stands in for a skill that changes the vehicle, so the read-only profile must hide it.
    const ARM: Fixed = Fixed {
        name: "arm",
        class: SafetyClass::Actuate,
        reply: "armed",
    };

    const PING: Fixed = Fixed {
        name: "ping",
        class: SafetyClass::Read,
        reply: "pong",
    };

    fn reg() -> SkillRegistry {
        let mut r = SkillRegistry::new();
        r.register(Echo).unwrap();
        r.register(ARM).unwrap();
        r
    }

    async fn call(
        registry: &SkillRegistry,
        backend: FakeBackend,
        name: &str,
        args: Value,
    ) -> Result<SkillOutput, SkillError> {
        call_with(registry, backend, Safety::default(), name, args).await
    }

    async fn call_with(
        registry: &SkillRegistry,
        backend: FakeBackend,
        safety: Safety,
        name: &str,
        args: Value,
    ) -> Result<SkillOutput, SkillError> {
        let ctx = SkillContext {
            backend: Arc::new(backend),
            safety,
            motion_wait: std::time::Duration::ZERO,
        };
        registry.call(name, &ctx, args).await
    }

    fn simulators_only() -> Safety {
        Safety {
            simulators_only: true,
            ..Safety::default()
        }
    }

    #[tokio::test]
    async fn the_flight_profile_runs_a_skill_that_changes_a_simulated_vehicle() {
        let out = call_with(
            &reg(),
            FakeBackend::new(),
            simulators_only(),
            "arm",
            json!({}),
        )
        .await;
        assert_eq!(out.unwrap().summary, "armed");
    }

    #[tokio::test]
    async fn a_real_vehicle_is_changed_unless_the_server_is_kept_to_simulators() {
        let real = || FakeBackend::new().real_vehicle();
        assert!(call(&reg(), real(), "arm", json!({})).await.is_ok());

        let e = call_with(&reg(), real(), simulators_only(), "arm", json!({}))
            .await
            .unwrap_err();
        assert!(matches!(e, SkillError::Refused { .. }));
        assert!(e.to_string().contains("--simulators-only"), "{e}");
        // Reading a real vehicle is never held back.
        let read = call_with(
            &reg(),
            real(),
            simulators_only(),
            "echo",
            json!({"text": "hi"}),
        )
        .await;
        assert!(read.is_ok());
    }

    const ALL: &[Capability] = &[
        Capability::VehicleState,
        Capability::StatusMessages,
        Capability::ParamRead,
    ];

    #[test]
    fn duplicate_names_are_rejected() {
        let mut r = SkillRegistry::new();
        r.register(Echo).unwrap();
        assert!(matches!(
            r.register(Echo),
            Err(RegistryError::Duplicate("echo"))
        ));
    }

    #[test]
    fn readonly_profile_lists_only_read_skills() {
        let r = reg();
        let names: Vec<_> = r
            .tools(Profile::Readonly, ALL)
            .iter()
            .map(|t| t.info.name)
            .collect();
        assert_eq!(names, vec!["echo"]);
    }

    #[test]
    fn skills_needing_a_missing_capability_are_not_listed() {
        assert!(
            reg()
                .tools(Profile::Readonly, &[Capability::ParamRead])
                .is_empty()
        );
    }

    #[test]
    fn the_schema_comes_from_the_args_struct() {
        let r = reg();
        let t = r.tools(Profile::Readonly, ALL)[0];
        assert_eq!(t.input_schema["type"], "object");
        assert!(t.input_schema["properties"].get("text").is_some());
    }

    #[tokio::test]
    async fn a_valid_call_runs_the_skill() {
        let out = call(&reg(), FakeBackend::new(), "echo", json!({"text": "hi"}))
            .await
            .unwrap();
        assert_eq!(out.summary, "hi");
    }

    #[tokio::test]
    async fn unknown_tool_is_refused() {
        let e = call(&reg(), FakeBackend::new(), "nope", json!({}))
            .await
            .unwrap_err();
        assert!(matches!(e, SkillError::Unknown(_)));
    }

    #[tokio::test]
    async fn a_skill_outside_the_profile_is_refused_even_when_called_by_name() {
        let readonly = Safety {
            profile: Profile::Readonly,
            ..Safety::default()
        };
        let e = call_with(&reg(), FakeBackend::new(), readonly, "arm", json!({}))
            .await
            .unwrap_err();
        assert!(matches!(e, SkillError::NotInProfile(..)));
    }

    #[tokio::test]
    async fn wrong_type_missing_field_and_extra_field_are_each_refused_by_name() {
        let r = reg();
        for bad in [json!({"text": 5}), json!({}), json!({"text": "a", "x": 1})] {
            let e = call(&r, FakeBackend::new(), "echo", bad).await.unwrap_err();
            assert!(matches!(e, SkillError::InvalidArgs { .. }));
            assert!(e.to_string().contains("echo"));
        }
    }

    #[tokio::test]
    async fn null_arguments_mean_an_empty_object() {
        let mut r = SkillRegistry::new();
        r.register(PING).unwrap();
        let out = call(&r, FakeBackend::new(), "ping", Value::Null).await;
        assert!(out.is_ok());
    }

    #[tokio::test]
    async fn a_missing_backend_capability_is_refused_before_running() {
        let b = FakeBackend::new().with_capabilities(&[Capability::ParamRead]);
        let e = call(&reg(), b, "echo", json!({"text": "hi"}))
            .await
            .unwrap_err();
        assert!(matches!(
            e,
            SkillError::Backend(BackendError::Unsupported { .. })
        ));
    }
}
