//! Commands that change what the vehicle is doing, each confirmed by its acknowledgement.

use std::time::Duration;

use ap_mcp_core::{BackendError, MoveTarget};
use tokio::sync::broadcast::error::RecvError;

use crate::ap::{self, MavMessage};
use crate::cache::text_until_nul;
use crate::modes::mode_number;
use crate::target::Target;

/// `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED`: the mode number is the autopilot's own.
const CUSTOM_MODE_ENABLED: f32 = 1.0;
const ARM: f32 = 1.0;
const DISARM: f32 = 0.0;
/// `MAV_CMD_COMPONENT_ARM_DISARM` parameter 2 value that skips the vehicle's checks.
const FORCE: f32 = 21196.0;
/// `MAV_CMD_DO_CHANGE_SPEED` speed type for ground speed.
const SPEED_TYPE_GROUND: f32 = 1.0;
/// `MAV_CMD_DO_CHANGE_SPEED` throttle value meaning "leave as it is".
const THROTTLE_UNCHANGED: f32 = -1.0;
const YAW_SHORTEST: f32 = 0.0;
const YAW_CLOCKWISE: f32 = 1.0;
const YAW_ANTICLOCKWISE: f32 = -1.0;
const DEG_E7_PER_DEG: f64 = 1e7;
/// Position only: velocity, acceleration, yaw and yaw rate are all ignored.
const POSITION_ONLY_MASK: u16 = 0x0DF8;
/// Velocity only: position, acceleration, yaw and yaw rate are all ignored.
const VELOCITY_ONLY_MASK: u16 = 0x0DC7;
/// After a refusal, wait this long for the vehicle's explanation to arrive.
const EXPLANATION_GRACE: Duration = Duration::from_millis(300);
/// A command the vehicle says is in progress is waited on for this long.
const IN_PROGRESS_PATIENCE: Duration = Duration::from_secs(10);

/// Whether a command may be sent again when its acknowledgement does not arrive.
/// The vehicle cannot tell a repeat from a new command.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Repeat {
    /// Doing it again changes nothing, as with arming or a mode change.
    Harmless,
    /// Doing it again would act twice, as with a turn by an angle.
    Never,
}

/// What came back for a command.
enum Reply {
    Ack(ap::MavResult),
    /// Text the vehicle sent meanwhile, which is how it explains a refusal.
    Text(String),
}

impl Target {
    /// Sends a `COMMAND_LONG` and waits for its acknowledgement. `what` names the
    /// command in errors; a refusal carries what the vehicle said while refusing.
    pub(crate) async fn command(
        &self,
        what: &str,
        command: ap::MavCmd,
        params: [f32; 7],
        repeat: Repeat,
    ) -> Result<(), BackendError> {
        let mut messages = self.link.subscribe();
        let mut said: Vec<String> = Vec::new();
        let options = &self.link.options;
        // Either way the vehicle is given the same total time to answer.
        let (attempts, patience) = match repeat {
            Repeat::Harmless => (options.request_attempts, options.request_timeout),
            Repeat::Never => (1, options.request_patience()),
        };

        for attempt in 0..attempts {
            let request = MavMessage::COMMAND_LONG(ap::COMMAND_LONG_DATA {
                target_system: self.system,
                target_component: self.component,
                command,
                // Tells the vehicle a repeat is the same command, not a new one.
                confirmation: u8::try_from(attempt).unwrap_or(u8::MAX),
                param1: params[0],
                param2: params[1],
                param3: params[2],
                param4: params[3],
                param5: params[4],
                param6: params[5],
                param7: params[6],
            });
            self.link.send(&request).await?;

            let mut deadline = tokio::time::Instant::now() + patience;
            loop {
                let reply = match tokio::time::timeout_at(deadline, messages.recv()).await {
                    Ok(Ok((header, msg))) if self.sent(&header) => match msg {
                        MavMessage::COMMAND_ACK(ack) if ack.command == command => {
                            Reply::Ack(ack.result)
                        }
                        MavMessage::STATUSTEXT(text) => {
                            Reply::Text(text_until_nul(text.text.as_slice()))
                        }
                        _ => continue,
                    },
                    Ok(Ok(_)) | Ok(Err(RecvError::Lagged(_))) => continue,
                    Ok(Err(RecvError::Closed)) => {
                        return Err(BackendError::Link(
                            "the MAVLink receiver stopped".to_owned(),
                        ));
                    }
                    Err(_elapsed) => break,
                };
                match reply {
                    Reply::Text(text) => said.push(text),
                    Reply::Ack(ap::MavResult::MAV_RESULT_ACCEPTED) => return Ok(()),
                    Reply::Ack(ap::MavResult::MAV_RESULT_IN_PROGRESS) => {
                        deadline = tokio::time::Instant::now() + IN_PROGRESS_PATIENCE;
                    }
                    Reply::Ack(result) => {
                        // The reason usually follows the refusal by a moment.
                        let grace = tokio::time::Instant::now() + EXPLANATION_GRACE;
                        while let Ok(Ok((header, msg))) =
                            tokio::time::timeout_at(grace, messages.recv()).await
                        {
                            if let MavMessage::STATUSTEXT(text) = msg
                                && self.sent(&header)
                            {
                                said.push(text_until_nul(text.text.as_slice()));
                            }
                        }
                        return Err(BackendError::Rejected {
                            what: what.to_owned(),
                            reason: refusal(result, &said),
                        });
                    }
                }
            }
        }
        Err(self
            .link
            .timeout(&format!("the vehicle to acknowledge {what}")))
    }

    /// Arms or disarms. Unless `force` is set the vehicle's own checks decide.
    pub(crate) async fn set_armed(&self, armed: bool, force: bool) -> Result<(), BackendError> {
        let (what, value) = if armed {
            ("arming", ARM)
        } else {
            ("disarming", DISARM)
        };
        let forced = if force { FORCE } else { 0.0 };
        let params = [value, forced, 0.0, 0.0, 0.0, 0.0, 0.0];
        let command = ap::MavCmd::MAV_CMD_COMPONENT_ARM_DISARM;
        self.command(what, command, params, Repeat::Harmless).await
    }

    pub(crate) async fn start_mission(&self) -> Result<(), BackendError> {
        let command = ap::MavCmd::MAV_CMD_MISSION_START;
        self.command("starting the mission", command, [0.0; 7], Repeat::Harmless)
            .await
    }

    pub(crate) async fn set_mode(&self, mode: &str) -> Result<(), BackendError> {
        let Some(number) = mode_number(self.kind, mode) else {
            return Err(BackendError::Rejected {
                what: format!("mode {mode}"),
                reason: format!("a {:?} has no mode of that name", self.kind),
            });
        };
        let params = [CUSTOM_MODE_ENABLED, number as f32, 0.0, 0.0, 0.0, 0.0, 0.0];
        let what = format!("mode {mode}");
        self.command(
            &what,
            ap::MavCmd::MAV_CMD_DO_SET_MODE,
            params,
            Repeat::Harmless,
        )
        .await
    }

    pub(crate) async fn takeoff(&self, altitude_m: f32) -> Result<(), BackendError> {
        let params = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, altitude_m];
        // A second take-off command is refused by a vehicle already climbing,
        // which would report a failure for a take-off that worked.
        self.command(
            "take-off",
            ap::MavCmd::MAV_CMD_NAV_TAKEOFF,
            params,
            Repeat::Never,
        )
        .await
    }

    pub(crate) async fn set_yaw(&self, yaw_deg: f32, relative: bool) -> Result<(), BackendError> {
        // To a heading, the vehicle picks the shorter way round; by an angle, the sign says which.
        let direction = match (relative, yaw_deg < 0.0) {
            (false, _) => YAW_SHORTEST,
            (true, false) => YAW_CLOCKWISE,
            (true, true) => YAW_ANTICLOCKWISE,
        };
        let relative_flag = if relative { 1.0 } else { 0.0 };
        // Parameter 2, the turn rate, is left at zero for the vehicle's default.
        let params = [yaw_deg.abs(), 0.0, direction, relative_flag, 0.0, 0.0, 0.0];
        self.command(
            "the turn",
            ap::MavCmd::MAV_CMD_CONDITION_YAW,
            params,
            Repeat::Never,
        )
        .await
    }

    pub(crate) async fn set_speed(&self, speed_m_s: f32) -> Result<(), BackendError> {
        let params = [
            SPEED_TYPE_GROUND,
            speed_m_s,
            THROTTLE_UNCHANGED,
            0.0,
            0.0,
            0.0,
            0.0,
        ];
        let command = ap::MavCmd::MAV_CMD_DO_CHANGE_SPEED;
        self.command("the speed change", command, params, Repeat::Harmless)
            .await
    }

    pub(crate) async fn set_current_mission_item(&self, seq: u16) -> Result<(), BackendError> {
        let params = [f32::from(seq), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let what = format!("mission item {seq}");
        let command = ap::MavCmd::MAV_CMD_DO_SET_MISSION_CURRENT;
        self.command(&what, command, params, Repeat::Harmless).await
    }

    /// Sends a position target. MAVLink has no acknowledgement for these, so
    /// the caller must watch the vehicle's position to see it obeyed.
    // MAVLink's replacement body frame is not one ArduPilot moves by, so the older one is used.
    #[allow(deprecated)]
    pub(crate) async fn move_to(&self, target: MoveTarget) -> Result<(), BackendError> {
        let type_mask = ap::PositionTargetTypemask::from_bits_truncate(POSITION_ONLY_MASK);
        let message = match target {
            MoveTarget::Global {
                lat_deg,
                lon_deg,
                alt_rel_m,
            } => MavMessage::SET_POSITION_TARGET_GLOBAL_INT(
                ap::SET_POSITION_TARGET_GLOBAL_INT_DATA {
                    lat_int: (lat_deg * DEG_E7_PER_DEG).round() as i32,
                    lon_int: (lon_deg * DEG_E7_PER_DEG).round() as i32,
                    alt: alt_rel_m,
                    type_mask,
                    target_system: self.system,
                    target_component: self.component,
                    coordinate_frame: ap::MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
                    ..Default::default()
                },
            ),
            MoveTarget::BodyOffset {
                forward_m,
                right_m,
                down_m,
            } => {
                MavMessage::SET_POSITION_TARGET_LOCAL_NED(ap::SET_POSITION_TARGET_LOCAL_NED_DATA {
                    x: forward_m,
                    y: right_m,
                    z: down_m,
                    type_mask,
                    target_system: self.system,
                    target_component: self.component,
                    coordinate_frame: ap::MavFrame::MAV_FRAME_BODY_OFFSET_NED,
                    ..Default::default()
                })
            }
        };
        self.link.send(&message).await
    }

    /// Sends a velocity target along the vehicle's own axes. Like a position
    /// target it is not acknowledged, and the vehicle drops it after a few
    /// seconds unless it is sent again.
    #[allow(deprecated)]
    pub(crate) async fn set_velocity(
        &self,
        forward_m_s: f32,
        right_m_s: f32,
        down_m_s: f32,
    ) -> Result<(), BackendError> {
        let message =
            MavMessage::SET_POSITION_TARGET_LOCAL_NED(ap::SET_POSITION_TARGET_LOCAL_NED_DATA {
                vx: forward_m_s,
                vy: right_m_s,
                vz: down_m_s,
                type_mask: ap::PositionTargetTypemask::from_bits_truncate(VELOCITY_ONLY_MASK),
                target_system: self.system,
                target_component: self.component,
                coordinate_frame: ap::MavFrame::MAV_FRAME_BODY_OFFSET_NED,
                ..Default::default()
            });
        self.link.send(&message).await
    }
}

/// A refusal in words: the result code, then what the vehicle said about it.
fn refusal(result: ap::MavResult, said: &[String]) -> String {
    let code = format!("{result:?}");
    let code = code.strip_prefix("MAV_RESULT_").unwrap_or(&code);
    if said.is_empty() {
        code.to_owned()
    } else {
        format!("{code} ({})", said.join("; "))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_refusal_names_the_code_and_what_the_vehicle_said() {
        let said = vec!["PreArm: Compass not calibrated".to_owned()];
        assert_eq!(
            refusal(ap::MavResult::MAV_RESULT_FAILED, &said),
            "FAILED (PreArm: Compass not calibrated)"
        );
        assert_eq!(refusal(ap::MavResult::MAV_RESULT_DENIED, &[]), "DENIED");
    }
}
