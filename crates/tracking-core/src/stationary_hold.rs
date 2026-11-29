//! Experimental stationary yaw-drift hold (ZARU — Zero Angular Rate Update).
//!
//! Off by default (`TrackingConfig::enable_stationary_yaw_hold = false`).
//!
//! When the live headset is nearly stationary (`|v_hmd| < 0.025 m/s`,
//! `|ω_hmd| < 2.0°/s`) and a core segment (`Role::CORE`) is valid, measured,
//! rotating slower than `1.5°/s`, tilting slower than `0.4°/s` and reporting
//! gravity-removed linear acceleration below `0.35 m/s²` continuously for
//! `1.0 s`, this layer assumes the segment is physically still and smoothly
//! cancels subsequent pure-yaw creep (up to `1.5°/s`, breaking immediately on
//! any `> 3.0°` jump or motion) into the segment's dynamic yaw (`yaw`), leaving
//! calibration mounting rotations untouched.
//!
//! # Assumptions & Failure Modes (EXPERIMENTAL)
//!
//! - **Synthetic validation only.** Passing synthetic tests shows that the hold
//!   behaves as designed against its stillness model; it does not establish
//!   real-world accuracy or superiority over other trackers.
//! - **Slow-pivot counterexample:** a real, smooth pure-yaw rotation of a core
//!   segment slower than `1.5°/s` while the headset stays still and the bone
//!   does not tilt is indistinguishable from gyro yaw drift and will be
//!   falsely cancelled until the turn exceeds the `3.0°` break threshold or
//!   motion exceeds the rate/headset gates.
//! - **Firmware-held segments:** a firmware-held segment (`held == true`)
//!   preserves an already-settled reference without advancing or breaking, and
//!   never starts a new hold without measured stillness.

use crate::chain::lateral_heading;
use crate::stance_heading::rotation_angle;
use crate::{wrap_angle, yaw_of};
use glam::{Quat, Vec3};

const N: usize = 6;

/// Continuous stillness duration required before yaw creep is cancelled.
pub const SETTLE_SECS: f64 = 1.0;
/// Maximum headset linear speed (m/s) allowed during a stillness hold.
pub const HMD_MAX_LINEAR_SPEED_MPS: f32 = 0.025;
/// Maximum headset angular speed (deg/s) allowed during a stillness hold.
pub const HMD_MAX_ANGULAR_SPEED_DPS: f32 = 2.0;
/// Maximum core sensor angular speed (deg/s) allowed during a stillness hold.
pub const SENSOR_MAX_ANGULAR_SPEED_DPS: f32 = 1.5;
/// Maximum core sensor inclination change rate (deg/s) allowed during a hold.
pub const SENSOR_MAX_TILT_RATE_DPS: f32 = 0.4;
/// Maximum gravity-removed linear acceleration (m/s²) allowed during a hold.
pub const SENSOR_MAX_ACCELERATION_MPS2: f32 = 0.35;
/// Heading excursion from the held reference (deg) that breaks the hold at once.
pub const BREAK_THRESHOLD_DEGREES: f32 = 3.0;
/// Maximum time gap (s) across which consecutive samples may be compared.
const MAX_GAP_SECS: f64 = 0.25;

#[derive(Clone, Copy, Debug, Default)]
struct SegmentHold {
    prev: Option<(f64, Quat)>,
    since: Option<f64>,
    reference: Option<f32>,
}

impl SegmentHold {
    fn clear_hold(&mut self) {
        self.since = None;
        self.reference = None;
    }
}

/// Per-frame live headset evidence for [`StationaryYawHold`].
#[derive(Clone, Copy, Debug)]
pub struct StationaryHmdInput {
    pub at_secs: f64,
    pub position: Vec3,
    pub rotation: Quat,
    pub reported_velocity: Option<Vec3>,
}

/// Per-core-segment evidence for [`StationaryYawHold`].
#[derive(Clone, Copy, Debug)]
pub struct StationarySegmentInput {
    pub rotation: Quat,
    pub angular_velocity: Vec3,
    pub acceleration_mps2: Option<f32>,
    pub valid: bool,
    pub held: bool,
}

#[derive(Clone, Debug, Default)]
pub struct StationaryYawHold {
    prev_hmd: Option<(f64, Vec3, Quat)>,
    hmd_still: bool,
    segments: [SegmentHold; N],
}

impl StationaryYawHold {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// True if segment `i` (`Role::CORE` index) currently holds a settled
    /// stationary yaw reference.
    pub fn is_holding(&self, index: usize) -> bool {
        self.segments
            .get(index)
            .is_some_and(|s| s.reference.is_some())
    }

    /// Evaluates one frame and returns the per-core-segment yaw deltas
    /// (radians, left world yaw) to fold into dynamic `yaw`.
    pub fn step(
        &mut self,
        now: f64,
        hmd: Option<StationaryHmdInput>,
        segments: &[StationarySegmentInput; N],
    ) -> [f32; N] {
        let mut steps = [0.0_f32; N];
        if !now.is_finite() {
            self.reset();
            return steps;
        }
        let hmd_ok = self.update_hmd(now, hmd);
        if !hmd_ok {
            for slot in &mut self.segments {
                slot.clear_hold();
            }
            // Keep `prev` updated for valid measured segments so stillness can
            // resume cleanly on the next quiet HMD frame.
            for (i, seg) in segments.iter().enumerate() {
                if seg.valid && !seg.held && seg.rotation.is_finite() {
                    self.segments[i].prev = Some((now, seg.rotation.normalize()));
                } else if !seg.valid {
                    self.segments[i].prev = None;
                }
            }
            return steps;
        }

        let max_omega = SENSOR_MAX_ANGULAR_SPEED_DPS.to_radians();
        let max_tilt_rate = SENSOR_MAX_TILT_RATE_DPS.to_radians();
        let break_rad = BREAK_THRESHOLD_DEGREES.to_radians();

        for (i, seg) in segments.iter().enumerate() {
            let slot = &mut self.segments[i];
            if !seg.valid || !seg.rotation.is_finite() {
                *slot = SegmentHold::default();
                continue;
            }
            let rot = seg.rotation.normalize();
            if seg.held {
                // Firmware confirmed stationary: keep an already-settled hold
                // alive, but never start or finish settling without measured
                // samples.
                if slot.reference.is_none() {
                    slot.since = None;
                }
                continue;
            }
            let Some((prev_t, prev_rot)) = slot.prev else {
                slot.prev = Some((now, rot));
                slot.clear_hold();
                continue;
            };
            let dt = now - prev_t;
            if !dt.is_finite() || dt <= 0.0 || dt > MAX_GAP_SECS {
                slot.prev = Some((now, rot));
                slot.clear_hold();
                continue;
            }
            let dt_f32 = dt as f32;
            let fd_omega = rotation_angle(rot * prev_rot.conjugate()) / dt_f32;
            let reported_omega = if seg.angular_velocity.is_finite() {
                seg.angular_velocity.length()
            } else {
                f32::INFINITY
            };
            let omega = fd_omega.max(reported_omega);
            let prev_up = prev_rot * Vec3::Y;
            let cur_up = rot * Vec3::Y;
            // Use atan2(|u × v|, u · v) instead of acos(u · v) so 1-ULP f32
            // rounding near dot = 1.0 never inflates tilt_rate.
            let tilt_change = prev_up.cross(cur_up).length().atan2(prev_up.dot(cur_up));
            let tilt_rate = tilt_change / dt_f32;
            let accel_ok = seg
                .acceleration_mps2
                .is_none_or(|a| a.is_finite() && a < SENSOR_MAX_ACCELERATION_MPS2);

            let still = omega.is_finite()
                && tilt_rate.is_finite()
                && omega < max_omega
                && tilt_rate < max_tilt_rate
                && accel_ok;

            if !still {
                slot.clear_hold();
                slot.prev = Some((now, rot));
                continue;
            }

            let heading = lateral_heading(rot).unwrap_or_else(|| yaw_of(rot));
            if !heading.is_finite() {
                slot.clear_hold();
                slot.prev = Some((now, rot));
                continue;
            }

            let since = *slot.since.get_or_insert(now);
            if now < since {
                slot.since = Some(now);
                slot.reference = None;
                slot.prev = Some((now, rot));
                continue;
            }

            let mut applied = 0.0_f32;
            if now - since >= SETTLE_SECS {
                match slot.reference {
                    None => {
                        slot.reference = Some(heading);
                    }
                    Some(reference) => {
                        let drift = wrap_angle(reference - heading);
                        if !drift.is_finite() || drift.abs() > break_rad {
                            slot.clear_hold();
                        } else {
                            let max_step = max_omega * dt_f32;
                            applied = drift.clamp(-max_step, max_step);
                        }
                    }
                }
            }
            steps[i] = applied;
            let post_rot = if applied != 0.0 {
                (Quat::from_rotation_y(applied) * rot).normalize()
            } else {
                rot
            };
            slot.prev = Some((now, post_rot));
        }

        steps
    }

    fn update_hmd(&mut self, now: f64, hmd: Option<StationaryHmdInput>) -> bool {
        let Some(hmd) = hmd else {
            self.prev_hmd = None;
            self.hmd_still = false;
            return false;
        };
        if !hmd.at_secs.is_finite() || !hmd.position.is_finite() || !hmd.rotation.is_finite() {
            self.prev_hmd = None;
            self.hmd_still = false;
            return false;
        }
        let rot = hmd.rotation.normalize();
        let Some((prev_t, prev_pos, prev_rot)) = self.prev_hmd else {
            self.prev_hmd = Some((hmd.at_secs, hmd.position, rot));
            self.hmd_still = false;
            return false;
        };
        let dt = hmd.at_secs - prev_t;
        if dt == 0.0 {
            if now - prev_t > MAX_GAP_SECS {
                self.hmd_still = false;
            }
            return self.hmd_still;
        }
        self.prev_hmd = Some((hmd.at_secs, hmd.position, rot));
        if !dt.is_finite() || dt < 0.0 || dt > MAX_GAP_SECS {
            self.hmd_still = false;
            return false;
        }
        let dt_f32 = dt as f32;
        let fd_speed = (hmd.position - prev_pos).length() / dt_f32;
        let linear_speed = hmd
            .reported_velocity
            .filter(|v| v.is_finite())
            .map_or(fd_speed, |v| v.length().max(fd_speed));
        let angular_speed = rotation_angle(rot * prev_rot.conjugate()) / dt_f32;
        self.hmd_still = linear_speed.is_finite()
            && angular_speed.is_finite()
            && linear_speed < HMD_MAX_LINEAR_SPEED_MPS
            && angular_speed < HMD_MAX_ANGULAR_SPEED_DPS.to_radians();
        self.hmd_still
    }
}
