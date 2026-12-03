//! The MAVLink mission protocol: download, upload and clear.

use std::time::Duration;

use ap_mcp_core::{BackendError, MissionItem};
use num_traits::{FromPrimitive, ToPrimitive};
use tokio::sync::broadcast;

use crate::ap::{self, MavMessage};
use crate::link::{Frame, wait_for_reply};
use crate::target::Target;

const DEG_E7_PER_DEG: f64 = 1e7;
/// How long the vehicle may take to ask for the next item of an upload.
const UPLOAD_STEP_TIMEOUT: Duration = Duration::from_secs(5);
const AUTOCONTINUE: u8 = 1;

/// What the vehicle sends during an upload.
enum UploadStep {
    Wants(u16),
    Done(ap::MavMissionResult),
}

impl Target {
    pub(crate) async fn mission(&self) -> Result<Vec<MissionItem>, BackendError> {
        let request_list = MavMessage::MISSION_REQUEST_LIST(ap::MISSION_REQUEST_LIST_DATA {
            target_system: self.system,
            target_component: self.component,
        });
        let count = self
            .link
            .request("the mission size", &request_list, |header, msg| match msg {
                MavMessage::MISSION_COUNT(count) if self.sent(header) => Some(count.count),
                _ => None,
            })
            .await?;

        let mut items = Vec::with_capacity(usize::from(count));
        for seq in 0..count {
            let request_item = MavMessage::MISSION_REQUEST_INT(ap::MISSION_REQUEST_INT_DATA {
                seq,
                target_system: self.system,
                target_component: self.component,
            });
            let what = format!("mission item {seq}");
            let item = self
                .link
                .request(&what, &request_item, |header, msg| match msg {
                    MavMessage::MISSION_ITEM_INT(item) if self.sent(header) && item.seq == seq => {
                        Some(from_wire(item))
                    }
                    _ => None,
                })
                .await?;
            items.push(item);
        }

        // Tells the vehicle the download is over; nothing comes back.
        let done = MavMessage::MISSION_ACK(ap::MISSION_ACK_DATA {
            target_system: self.system,
            target_component: self.component,
            mavtype: ap::MavMissionResult::MAV_MISSION_ACCEPTED,
        });
        self.link.send(&done).await?;
        Ok(items)
    }

    pub(crate) async fn set_mission(&self, items: &[MissionItem]) -> Result<(), BackendError> {
        let Ok(count) = u16::try_from(items.len()) else {
            return Err(BackendError::Rejected {
                what: "the mission".to_owned(),
                reason: format!("{} items is more than MAVLink can carry", items.len()),
            });
        };
        let mut wire = Vec::with_capacity(items.len());
        for (seq, item) in (0..count).zip(items) {
            wire.push(self.to_wire(seq, item)?);
        }

        let mut messages = self.link.subscribe();
        let announce = MavMessage::MISSION_COUNT(ap::MISSION_COUNT_DATA {
            count,
            target_system: self.system,
            target_component: self.component,
        });
        self.link.send(&announce).await?;

        // The vehicle drives the upload by asking for each item in turn.
        let mut sent_last_item = false;
        loop {
            match self.next_upload_step(&mut messages).await? {
                // An acceptance before the last item has gone is left over
                // from something earlier, or meant for a ground station.
                UploadStep::Done(ap::MavMissionResult::MAV_MISSION_ACCEPTED) => {
                    if sent_last_item {
                        return Ok(());
                    }
                }
                UploadStep::Done(result) => {
                    return Err(mission_rejected("the mission", result));
                }
                UploadStep::Wants(seq) => {
                    let Some(item) = wire.get(usize::from(seq)) else {
                        return Err(BackendError::Link(format!(
                            "the vehicle asked for mission item {seq} of {count}"
                        )));
                    };
                    self.link
                        .send(&MavMessage::MISSION_ITEM_INT(item.clone()))
                        .await?;
                    sent_last_item |= seq + 1 == count;
                }
            }
        }
    }

    // Vehicles may still ask with the older request message, and are answered the same way.
    #[allow(deprecated)]
    async fn next_upload_step(
        &self,
        messages: &mut broadcast::Receiver<Frame>,
    ) -> Result<UploadStep, BackendError> {
        let deadline = tokio::time::Instant::now() + UPLOAD_STEP_TIMEOUT;
        let step = wait_for_reply(messages, deadline, |header, msg| {
            if !self.sent(header) {
                return None;
            }
            match msg {
                MavMessage::MISSION_REQUEST_INT(request) => Some(UploadStep::Wants(request.seq)),
                MavMessage::MISSION_REQUEST(request) => Some(UploadStep::Wants(request.seq)),
                MavMessage::MISSION_ACK(ack) => Some(UploadStep::Done(ack.mavtype)),
                _ => None,
            }
        })
        .await?;
        step.ok_or_else(|| BackendError::Timeout {
            what: "the vehicle to continue the mission upload".to_owned(),
            after_s: UPLOAD_STEP_TIMEOUT.as_secs_f32(),
        })
    }

    pub(crate) async fn clear_mission(&self) -> Result<(), BackendError> {
        let clear = MavMessage::MISSION_CLEAR_ALL(ap::MISSION_CLEAR_ALL_DATA {
            target_system: self.system,
            target_component: self.component,
        });
        let result = self
            .link
            .request(
                "the mission to be cleared",
                &clear,
                |header, msg| match msg {
                    MavMessage::MISSION_ACK(ack) if self.sent(header) => Some(ack.mavtype),
                    _ => None,
                },
            )
            .await?;
        match result {
            ap::MavMissionResult::MAV_MISSION_ACCEPTED => Ok(()),
            other => Err(mission_rejected("clearing the mission", other)),
        }
    }

    fn to_wire(
        &self,
        seq: u16,
        item: &MissionItem,
    ) -> Result<ap::MISSION_ITEM_INT_DATA, BackendError> {
        let invalid = |what: &str| BackendError::Rejected {
            what: format!("mission item {seq}"),
            reason: what.to_owned(),
        };
        let command = ap::MavCmd::from_u16(item.command)
            .ok_or_else(|| invalid(&format!("{} is not a known MAV_CMD", item.command)))?;
        let frame = ap::MavFrame::from_u8(item.frame)
            .ok_or_else(|| invalid(&format!("{} is not a known MAV_FRAME", item.frame)))?;
        Ok(ap::MISSION_ITEM_INT_DATA {
            param1: item.param1,
            param2: item.param2,
            param3: item.param3,
            param4: item.param4,
            x: (item.lat_deg * DEG_E7_PER_DEG).round() as i32,
            y: (item.lon_deg * DEG_E7_PER_DEG).round() as i32,
            z: item.alt_m,
            seq,
            command,
            target_system: self.system,
            target_component: self.component,
            frame,
            current: 0,
            autocontinue: AUTOCONTINUE,
        })
    }
}

fn from_wire(item: &ap::MISSION_ITEM_INT_DATA) -> MissionItem {
    MissionItem {
        seq: item.seq,
        command: item.command.to_u16().unwrap_or(u16::MAX),
        frame: item.frame.to_u8().unwrap_or(u8::MAX),
        param1: item.param1,
        param2: item.param2,
        param3: item.param3,
        param4: item.param4,
        lat_deg: f64::from(item.x) / DEG_E7_PER_DEG,
        lon_deg: f64::from(item.y) / DEG_E7_PER_DEG,
        alt_m: item.z,
    }
}

fn mission_rejected(what: &str, result: ap::MavMissionResult) -> BackendError {
    let code = format!("{result:?}");
    BackendError::Rejected {
        what: what.to_owned(),
        reason: code
            .strip_prefix("MAV_MISSION_")
            .unwrap_or(&code)
            .to_owned(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_downloaded_item_is_converted_to_degrees_and_numbers() {
        let wire = ap::MISSION_ITEM_INT_DATA {
            x: -353_632_620,
            y: 1_491_652_370,
            z: 20.0,
            seq: 2,
            command: ap::MavCmd::MAV_CMD_NAV_WAYPOINT,
            frame: ap::MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
            ..Default::default()
        };
        let item = from_wire(&wire);
        assert_eq!((item.seq, item.command, item.frame), (2, 16, 3));
        assert!((item.lat_deg - -35.363_262).abs() < 1e-9);
        assert!((item.lon_deg - 149.165_237).abs() < 1e-9);
        assert_eq!(item.alt_m, 20.0);
    }

    #[test]
    fn a_refused_mission_names_the_reason() {
        let e = mission_rejected("the mission", ap::MavMissionResult::MAV_MISSION_NO_SPACE);
        assert_eq!(e.to_string(), "the vehicle refused the mission: NO_SPACE");
    }
}
