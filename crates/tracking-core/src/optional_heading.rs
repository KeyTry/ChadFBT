//! Heading correction and plausibility guards for the optional foot and
//! upper-arm IMUs (EXPERIMENTAL, synthetic validation only).
//!
//! The stance heading filter covers the six core segments. An optional IMU has
//! no magnetometer either, so its world yaw drifts without bound unless some
//! other evidence holds it. Two independent priors do that here, both writing
//! the role's dynamic yaw (the same left world-yaw factor that recovery uses):
//!
//! * **Foot — ankle hinge.** Dorsi/plantar flexion turns the foot about the
//!   shin's lateral axis, so the horizontal directions of the calf's and the
//!   foot's lateral (+X) axes agree in every posture in which neither is near
//!   vertical. Their signed difference is the foot's yaw error relative to
//!   the calf, exactly (a yaw error rotates the axis about +Y by itself). The
//!   foot is steered toward the calf at a bounded rate outside a dead band
//!   that leaves room for real inversion and toe-out. The calf is the
//!   reference and is never moved: its own heading is the stance filter's job.
//! * **Upper arm — forearm length.** With a fresh, recently moved hand anchor
//!   the elbow `shoulder − Ry(δ)·R·Y·upper` must lie one forearm length from
//!   the wrist. The scalar residual is driven toward its dead band along `δ`
//!   when the geometry gives it enough leverage. Without a hand anchor the
//!   upper arm's heading is not observable and is left alone.
//!
//! * **Planted foot — heading anchor.** A foot IMU on a foot the contact gate
//!   holds planted, whose own angular speed and acceleration are near zero,
//!   is not turning: any slow change of its heading is drift and is cancelled
//!   (a zero-angular-rate hold; a real pivot is fast and ends the hold). Once
//!   the hold has lasted `anchor_settle_secs` the foot's heading is handed to
//!   the stance heading filter as the reference of an ankle hinge prior on the
//!   calf, so the low-drift foot holds the calf, and through the knee, pelvis
//!   and chest priors the rest of the chain. While the filter consumes the
//!   anchor the foot is not steered toward the calf; in swing, or without the
//!   filter, the foot follows the calf as above.
//!
//! Contact veto. A measured foot turning faster than
//! `foot_release_rate_degrees_per_sec` is not planted: both contact gates
//! release it.
//!
//! Guards. A foot whose hinge axis disagrees with its shin by more than
//! `foot_guard_enter_degrees`, or whose flexion is outside the anatomical
//! range, for `guard_hold_secs` is *suppressed*: it stops counting as a
//! measured foot (the published foot falls back to the inferred one) while the
//! correction re-acquires its heading at `foot_reacquire_rate`, and counts
//! again once it has agreed within `foot_guard_exit_degrees` for the hold
//! time. This also recovers a foot IMU that restarted with a new yaw origin.
//! An elbow that stays further than `arm_max_residual_m` from the forearm
//! sphere is published with reduced confidence; the hand anchor may be a
//! controller that is not in the hand, so it never invalidates the elbow.
//!
//! Limits: both priors are anatomical models, not measurements. A foot held
//! turned relative to the shin beyond the dead band is slowly drawn back; a
//! wrong forearm or upper-arm length, or a hand anchor far from the wrist,
//! biases the elbow heading by up to the dead band over the lever arm.
//! The hold also cancels a real planted-foot rotation slower than
//! `anchor_max_rate_degrees_per_sec`. Synthetic regressions
//! (`tests/optional_heading.rs`) show the hold cancelling foot gyro drift while
//! planted, but the ankle prior at its default strength only slows a fast calf
//! drift (it pulls against a filter that is confident while standing still)
//! rather than bounding it, and adds nothing while walking, where the
//! displacement measurement already keeps the calf inside its dead band. The
//! forearm-length residual is one scalar: it is driven only into its dead
//! band, and can stall where its yaw gradient vanishes.

use crate::{Anchors, Role, RoleSegments, Segment, TrackingCore, usable_anchor, wrap_angle};
use glam::{Quat, Vec3};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct OptionalHeadingConfig {
    /// Ankle-hinge heading correction and plausibility guard for foot IMUs.
    pub enable_foot: bool,
    /// Forearm-length heading correction for upper-arm IMUs (needs hands).
    pub enable_arm: bool,
    /// Planted-foot heading hold, the ankle anchor for the stance heading
    /// filter and the contact veto. Needs `enable_foot`.
    pub enable_foot_anchor: bool,
    /// The hold applies only below this foot angular speed ...
    pub anchor_max_rate_degrees_per_sec: f32,
    /// ... and this foot linear acceleration.
    pub anchor_max_acceleration_mps2: f32,
    /// A heading change beyond this during a hold is motion, not drift.
    pub anchor_break_degrees: f32,
    pub anchor_settle_secs: f64,
    /// A measured foot turning faster than this releases its contact.
    pub foot_release_rate_degrees_per_sec: f32,
    pub foot_deadband_degrees: f32,
    pub foot_rate_degrees_per_sec: f32,
    /// Rate while the foot is suppressed and its heading is being re-acquired.
    pub foot_reacquire_rate_degrees_per_sec: f32,
    pub foot_guard_enter_degrees: f32,
    pub foot_guard_exit_degrees: f32,
    /// Anatomical flexion range of the foot relative to the shin; positive is
    /// dorsiflexion (toes up).
    pub foot_min_flexion_degrees: f32,
    pub foot_max_flexion_degrees: f32,
    /// A condition must hold this long before a guard changes state.
    pub guard_hold_secs: f64,
    /// Squared horizontal length of a lateral axis below which the hinge
    /// direction is not used.
    pub min_axis_horizontal: f32,
    /// Sensor linear acceleration above which the frame is skipped.
    pub max_acceleration_mps2: f32,
    pub arm_deadband_m: f32,
    pub arm_max_residual_m: f32,
    pub arm_rate_degrees_per_sec: f32,
    /// Conservative bounded re-acquisition rate (deg/s) when an active,
    /// reachable hand anchor has sufficient yaw leverage while the elbow
    /// residual exceeds `arm_max_residual_m` (confidence stays demoted until
    /// residual settles back within bounds).
    #[serde(default = "default_arm_reacquire_rate")]
    pub arm_reacquire_rate_degrees_per_sec: f32,
    /// Minimum |d residual / d yaw| (m/rad) for the elbow to be steered.
    pub arm_min_gradient_m_per_rad: f32,
    /// Extra reach beyond the arm's length before the hand is ignored.
    pub arm_reach_margin_m: f32,
    /// A hand anchor counts as held only if it moved this far ...
    pub hand_motion_m: f32,
    /// ... within this time.
    pub hand_motion_window_secs: f64,
    /// Confidence factor of an elbow that disagrees with the hand.
    pub arm_inconsistent_confidence: f32,
}

fn default_arm_reacquire_rate() -> f32 {
    1.5
}

impl Default for OptionalHeadingConfig {
    fn default() -> Self {
        Self {
            enable_foot: false,
            enable_arm: false,
            enable_foot_anchor: false,
            anchor_max_rate_degrees_per_sec: 4.0,
            anchor_max_acceleration_mps2: 1.5,
            anchor_break_degrees: 10.0,
            anchor_settle_secs: 0.3,
            foot_release_rate_degrees_per_sec: 90.0,
            foot_deadband_degrees: 6.0,
            foot_rate_degrees_per_sec: 2.0,
            foot_reacquire_rate_degrees_per_sec: 45.0,
            foot_guard_enter_degrees: 45.0,
            foot_guard_exit_degrees: 20.0,
            foot_min_flexion_degrees: -75.0,
            foot_max_flexion_degrees: 50.0,
            guard_hold_secs: 0.5,
            min_axis_horizontal: 0.5,
            max_acceleration_mps2: 6.0,
            arm_deadband_m: 0.06,
            arm_max_residual_m: 0.25,
            arm_rate_degrees_per_sec: 3.0,
            arm_reacquire_rate_degrees_per_sec: default_arm_reacquire_rate(),
            arm_min_gradient_m_per_rad: 0.12,
            arm_reach_margin_m: 0.10,
            hand_motion_m: 0.01,
            hand_motion_window_secs: 2.0,
            arm_inconsistent_confidence: 0.5,
        }
    }
}

impl OptionalHeadingConfig {
    pub fn validate(&self) -> Result<(), crate::CoreError> {
        let angle = |v: f32| v.is_finite() && v > 0.0 && v < 180.0;
        let positive = |v: f32| v.is_finite() && v > 0.0 && v < 1000.0;
        let ok = positive(self.anchor_max_rate_degrees_per_sec)
            && positive(self.anchor_max_acceleration_mps2)
            && angle(self.anchor_break_degrees)
            && self.anchor_settle_secs.is_finite()
            && (0.0..=60.0).contains(&self.anchor_settle_secs)
            && positive(self.foot_release_rate_degrees_per_sec)
            && self.anchor_max_rate_degrees_per_sec < self.foot_release_rate_degrees_per_sec
            && angle(self.foot_deadband_degrees)
            && positive(self.foot_rate_degrees_per_sec)
            && positive(self.foot_reacquire_rate_degrees_per_sec)
            && angle(self.foot_guard_enter_degrees)
            && angle(self.foot_guard_exit_degrees)
            && self.foot_deadband_degrees < self.foot_guard_exit_degrees
            && self.foot_guard_exit_degrees < self.foot_guard_enter_degrees
            && self.foot_min_flexion_degrees.is_finite()
            && self.foot_max_flexion_degrees.is_finite()
            && self.foot_min_flexion_degrees < self.foot_max_flexion_degrees
            && (-180.0..=0.0).contains(&self.foot_min_flexion_degrees)
            && (0.0..=180.0).contains(&self.foot_max_flexion_degrees)
            && self.guard_hold_secs.is_finite()
            && (0.0..=60.0).contains(&self.guard_hold_secs)
            && self.min_axis_horizontal.is_finite()
            && self.min_axis_horizontal > 0.0
            && self.min_axis_horizontal < 1.0
            && positive(self.max_acceleration_mps2)
            && positive(self.arm_deadband_m)
            && positive(self.arm_max_residual_m)
            && self.arm_deadband_m < self.arm_max_residual_m
            && positive(self.arm_rate_degrees_per_sec)
            && positive(self.arm_reacquire_rate_degrees_per_sec)
            && positive(self.arm_min_gradient_m_per_rad)
            && self.arm_reach_margin_m.is_finite()
            && (0.0..=1.0).contains(&self.arm_reach_margin_m)
            && positive(self.hand_motion_m)
            && self.hand_motion_window_secs.is_finite()
            && self.hand_motion_window_secs > 0.0
            && self.hand_motion_window_secs <= 60.0
            && self.arm_inconsistent_confidence.is_finite()
            && (0.0..=1.0).contains(&self.arm_inconsistent_confidence);
        if ok {
            Ok(())
        } else {
            Err(crate::CoreError(
                "Invalid optional heading correction settings".into(),
            ))
        }
    }
}

/// Per-role diagnostics of one frame. `status` is a stable snake_case key.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OptionalHeadingDiagnostic {
    pub role: Role,
    pub status: String,
    /// Foot: hinge-axis yaw residual (degrees). Arm: forearm-length residual
    /// converted to centimetres. Zero when not evaluated.
    pub residual: f32,
    /// Yaw applied in this frame (degrees).
    pub applied_degrees: f32,
    /// Yaw applied by this layer since the last calibration (degrees).
    pub total_degrees: f32,
    /// Foot: the IMU is currently not used as a measured foot. Arm: the elbow
    /// is published with reduced confidence.
    pub guarded: bool,
    /// Foot: planted and not turning; its heading is held and offered to the
    /// stance heading filter as the calf's reference.
    #[serde(default)]
    pub anchored: bool,
}

/// What the ankle hinge says about a foot relative to its calf.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AnkleObservation {
    /// Yaw to add to the foot so its hinge axis matches the calf's (radians).
    pub residual: f32,
    /// Smaller squared horizontal length of the two lateral axes, 0..=1.
    pub geometry: f32,
    /// Flexion of the foot relative to the calf (radians, toes up positive).
    pub flexion: f32,
}

fn axis_heading(axis: Vec3) -> f32 {
    (-axis.z).atan2(axis.x)
}

/// `None` for non-finite input.
pub fn ankle_observation(calf: Quat, foot: Quat) -> Option<AnkleObservation> {
    if !calf.is_finite() || !foot.is_finite() {
        return None;
    }
    let (calf_axis, foot_axis) = (calf * Vec3::X, foot * Vec3::X);
    let horizontal = |a: Vec3| a.x * a.x + a.z * a.z;
    let tip = calf.conjugate() * (foot * Vec3::Y);
    let observation = AnkleObservation {
        residual: wrap_angle(axis_heading(calf_axis) - axis_heading(foot_axis)),
        geometry: horizontal(calf_axis).min(horizontal(foot_axis)),
        flexion: tip.z.atan2(tip.y),
    };
    (observation.residual.is_finite()
        && observation.geometry.is_finite()
        && observation.flexion.is_finite())
    .then_some(observation)
}

/// What the forearm length says about an upper arm's heading.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ElbowObservation {
    /// `|wrist − elbow| − forearm` (m).
    pub residual_m: f32,
    /// d residual / d yaw of the upper arm about +Y through the shoulder.
    pub gradient_m_per_rad: f32,
    /// `|wrist − shoulder|` (m).
    pub reach_m: f32,
}

pub fn elbow_observation(
    shoulder: Vec3,
    arm: Quat,
    wrist: Vec3,
    upper_arm_m: f32,
    forearm_m: f32,
) -> Option<ElbowObservation> {
    if !(shoulder.is_finite() && arm.is_finite() && wrist.is_finite()) {
        return None;
    }
    let elbow = shoulder - arm * Vec3::Y * upper_arm_m;
    let to_wrist = wrist - elbow;
    let distance = to_wrist.length();
    if !distance.is_finite() || distance < 1.0e-4 {
        return None;
    }
    let elbow_rate = Vec3::Y.cross(elbow - shoulder);
    let observation = ElbowObservation {
        residual_m: distance - forearm_m,
        gradient_m_per_rad: -(to_wrist / distance).dot(elbow_rate),
        reach_m: (wrist - shoulder).length(),
    };
    (observation.residual_m.is_finite()
        && observation.gradient_m_per_rad.is_finite()
        && observation.reach_m.is_finite())
    .then_some(observation)
}

/// A two-state latch whose transitions need their condition to hold for a
/// time: `enter` while clear sets it, `exit` while set clears it.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct HeldLatch {
    set: bool,
    since: Option<f64>,
}

impl HeldLatch {
    fn update(&mut self, now: f64, enter: bool, exit: bool, hold_secs: f64) -> bool {
        let pending = if self.set { exit } else { enter };
        if !pending {
            self.since = None;
        } else {
            let since = *self.since.get_or_insert(now);
            if now < since {
                self.since = Some(now);
            } else if now - since >= hold_secs {
                self.set = !self.set;
                self.since = None;
            }
        }
        self.set
    }

    fn force(&mut self, set: bool) {
        self.set = set;
        self.since = None;
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct HandMotion {
    reference: Option<Vec3>,
    moved_at: Option<f64>,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct OptionalHeadingState {
    foot_guard: [HeldLatch; 2],
    arm_guard: [HeldLatch; 2],
    hands: [HandMotion; 2],
    /// Held lateral heading of a quiet planted foot and when the hold began.
    foot_hold: [Option<(f32, f64)>; 2],
    /// The stance heading filter was stepped in the previous frame.
    pub(crate) filter_active: bool,
    /// Yaw applied since the last calibration: left foot, right foot, left
    /// arm, right arm.
    total: [f32; 4],
}

impl OptionalHeadingState {
    /// Calibration, assignment or mounting changed: start again.
    pub(crate) fn reset(&mut self) {
        *self = Self::default();
    }

    /// The previous frame is not comparable with the next: drop timers and
    /// hand history; suppression and totals stay.
    pub(crate) fn interrupt(&mut self) {
        for latch in self.foot_guard.iter_mut().chain(&mut self.arm_guard) {
            latch.since = None;
        }
        self.hands = Default::default();
        self.foot_hold = [None; 2];
        self.filter_active = false;
    }

    /// The yaw under every hold changed (recovery): drop the holds only.
    pub(crate) fn drop_holds(&mut self) {
        self.foot_hold = [None; 2];
    }

    /// The sensor assigned to `role` changed: nothing about the old one
    /// applies to the new one.
    pub(crate) fn forget_role(&mut self, role: Role) {
        let slot = match role {
            Role::LeftFoot => 0,
            Role::RightFoot => 1,
            Role::LeftUpperArm => 2,
            Role::RightUpperArm => 3,
            _ => return,
        };
        if slot < 2 {
            self.foot_guard[slot] = HeldLatch::default();
            self.foot_hold[slot] = None;
        } else {
            self.arm_guard[slot - 2] = HeldLatch::default();
            self.hands[slot - 2] = HandMotion::default();
        }
        self.total[slot] = 0.0;
    }

    pub(crate) fn foot_suppressed(&self, role: Role) -> bool {
        match role {
            Role::LeftFoot => self.foot_guard[0].set,
            Role::RightFoot => self.foot_guard[1].set,
            _ => false,
        }
    }

    pub(crate) fn arm_inconsistent(&self, role: Role) -> bool {
        match role {
            Role::LeftUpperArm => self.arm_guard[0].set,
            Role::RightUpperArm => self.arm_guard[1].set,
            _ => false,
        }
    }

    /// A foot IMU restarted: its yaw origin is unknown until re-acquired.
    pub(crate) fn suppress_foot(&mut self, role: Role) {
        match role {
            Role::LeftFoot => self.foot_guard[0].force(true),
            Role::RightFoot => self.foot_guard[1].force(true),
            _ => {}
        }
    }
}

fn rotate_segment(segment: Segment, step: f32) -> Segment {
    let yaw = Quat::from_rotation_y(step);
    Segment {
        rotation: (yaw * segment.rotation).normalize(),
        published_rotation: (yaw * segment.published_rotation).normalize(),
        angular_velocity: yaw * segment.angular_velocity,
        ..segment
    }
}

impl TrackingCore {
    /// An optional role holding a direction certification in this session,
    /// whether or not a guard currently suppresses it.
    fn optional_certified(&self, role: Role) -> bool {
        self.assignments.contains_key(&role)
            && self.mounting.contains_key(&role)
            && self.direction_session_valid
            && self.functional_roles.contains(&role)
    }

    pub(crate) fn sensor_acceleration(&self, role: Role) -> Option<f32> {
        self.assignments
            .get(&role)
            .and_then(|id| self.samples.get(id))
            .and_then(|state| state.latest.acceleration_mps2)
            .map(|a| Vec3::from_array(a).length())
    }

    /// The sensor has a live angular-rate estimate (two usable samples, not
    /// silent). Without one `Segment::angular_velocity` is zero for lack of
    /// evidence, which must never read as "not turning".
    fn sensor_rate_live(&self, role: Role, now: f64) -> bool {
        self.assignments
            .get(&role)
            .and_then(|id| self.samples.get(id))
            .is_some_and(|state| !state.sensor_unhealthy && state.rate.has_live_rate(now))
    }

    /// The transport is actively vouching for unchanged-rotation packet
    /// suppression on this sensor (even before `stale_after_secs` elapses and
    /// `Segment::held` flips true).
    fn sensor_has_active_hold(&self, role: Role, now: f64) -> bool {
        self.assignments
            .get(&role)
            .and_then(|id| self.samples.get(id))
            .is_some_and(|state| crate::held_evidence(state, now).is_some())
    }

    fn add_optional_yaw(
        &mut self,
        role: Role,
        slot: usize,
        step: f32,
        segments: &mut RoleSegments,
    ) {
        if step == 0.0 || !step.is_finite() {
            return;
        }
        let yaw = self.yaw.entry(role).or_insert(0.0);
        *yaw = wrap_angle(*yaw + step);
        self.optional_heading.total[slot] += step;
        let segment = segments[role];
        segments[role] = rotate_segment(segment, step);
    }

    /// The transport saw this sensor restart. A core role is the caller's
    /// business (the calibration is void). An upper arm loses its
    /// certification: without a hand anchor nothing could re-acquire its new
    /// yaw origin. A foot stays certified but suppressed until the ankle hinge
    /// has re-acquired its heading. Returns the optional role concerned.
    pub fn optional_sensor_restarted(&mut self, sensor_id: &str) -> Option<Role> {
        let role = crate::motion_calibration::OPTIONAL_ROLES
            .into_iter()
            .find(|role| self.assignments.get(role).is_some_and(|id| id == sensor_id))?;
        match role {
            Role::LeftFoot | Role::RightFoot
                if self.config.estimator.optional_heading.enable_foot =>
            {
                self.optional_heading.suppress_foot(role);
            }
            _ => {
                self.functional_roles.remove(&role);
            }
        }
        self.manual_mounts.remove(&role);
        Some(role)
    }

    /// Runs both priors and guards for this frame and applies their yaw steps
    /// to `segments` and the dynamic yaw. `neck` is the chain's neck position
    /// (the shoulders hang from it).
    pub(crate) fn correct_optional_heading(
        &mut self,
        now: f64,
        dt: f32,
        anchors: &Anchors,
        neck: Vec3,
        segments: &mut RoleSegments,
    ) -> Vec<OptionalHeadingDiagnostic> {
        let config = self.config.estimator.optional_heading.clone();
        let mut diagnostics = Vec::new();
        let ready = self.direction_calibrated();
        let mut foot_anchors = [None; 2];
        for (side, (foot_role, calf_role)) in [
            (Role::LeftFoot, Role::LeftCalf),
            (Role::RightFoot, Role::RightCalf),
        ]
        .into_iter()
        .enumerate()
        {
            if !self.assignments.contains_key(&foot_role) {
                continue;
            }
            let mut diagnostic = OptionalHeadingDiagnostic {
                role: foot_role,
                status: "disabled".into(),
                residual: 0.0,
                applied_degrees: 0.0,
                total_degrees: 0.0,
                guarded: false,
                anchored: false,
            };
            if !config.enable_foot {
                // A foot the guard stopped trusting (a restart with an unknown
                // yaw origin, a hinge disagreement) cannot become a measured
                // foot again just because the guard was switched off.
                if self.optional_heading.foot_guard[side].set {
                    self.functional_roles.remove(&foot_role);
                }
                self.optional_heading.foot_guard[side].force(false);
                self.optional_heading.foot_hold[side] = None;
            } else if !ready || !self.optional_certified(foot_role) || self.preview_calibration {
                diagnostic.status = "not_calibrated".into();
                self.optional_heading.foot_guard[side].force(false);
                self.optional_heading.foot_hold[side] = None;
            } else {
                diagnostic.status = self.correct_foot(
                    now,
                    dt,
                    side,
                    foot_role,
                    calf_role,
                    &config,
                    segments,
                    &mut diagnostic,
                );
                if diagnostic.anchored {
                    foot_anchors[side] =
                        crate::chain::lateral_heading(segments[foot_role].rotation);
                }
            }
            diagnostic.guarded = self.optional_heading.foot_guard[side].set;
            diagnostic.total_degrees = self.optional_heading.total[side].to_degrees();
            diagnostics.push(diagnostic);
        }
        self.stance.set_foot_anchor(foot_anchors);
        let body = self.config.anthropometrics.clone();
        let chest = segments[Role::Chest];
        for (side, (arm_role, hand, sign)) in [
            (Role::LeftUpperArm, anchors.left_hand.as_ref(), -1.0_f32),
            (Role::RightUpperArm, anchors.right_hand.as_ref(), 1.0),
        ]
        .into_iter()
        .enumerate()
        {
            if !self.assignments.contains_key(&arm_role) {
                continue;
            }
            let mut diagnostic = OptionalHeadingDiagnostic {
                role: arm_role,
                status: "disabled".into(),
                residual: 0.0,
                applied_degrees: 0.0,
                total_degrees: 0.0,
                guarded: false,
                anchored: false,
            };
            // The hand's own motion is tracked whenever it is usable.
            let wrist = usable_anchor(hand, now, self.config.stale_after_secs)
                .map(|hand| Vec3::from_array(hand.position))
                .filter(|p| p.is_finite());
            let motion = &mut self.optional_heading.hands[side];
            match wrist {
                Some(position) => {
                    if motion
                        .reference
                        .is_none_or(|r| r.distance(position) >= config.hand_motion_m)
                    {
                        if motion.reference.is_some() {
                            motion.moved_at = Some(now);
                        }
                        motion.reference = Some(position);
                    }
                }
                None => *motion = HandMotion::default(),
            }
            let hand_moving = motion
                .moved_at
                .is_some_and(|t| now >= t && now - t <= config.hand_motion_window_secs);
            let arm = segments[arm_role];
            let mut inconsistent = false;
            let mut consistent = false;
            diagnostic.status = if !config.enable_arm {
                "disabled"
            } else if !ready || !self.optional_certified(arm_role) || self.preview_calibration {
                "not_calibrated"
            } else if !chest.valid || !arm.valid {
                "stale_or_missing_inputs"
            } else if arm.held || chest.held {
                "firmware_held_input_is_not_new_motion_evidence"
            } else if let (Some(wrist), true) = (wrist, hand_moving) {
                let shoulder = neck
                    + chest.rotation * Vec3::new(sign * body.shoulder_width_m * 0.5, -0.035, 0.0);
                match elbow_observation(
                    shoulder,
                    arm.rotation,
                    wrist,
                    body.upper_arm_length_m,
                    body.forearm_length_m,
                ) {
                    None => "invalid_geometry",
                    Some(o)
                        if o.reach_m
                            > body.upper_arm_length_m
                                + body.forearm_length_m
                                + config.arm_reach_margin_m =>
                    {
                        "hand_out_of_reach"
                    }
                    Some(o) => {
                        diagnostic.residual = o.residual_m * 100.0;
                        let outside = o.residual_m.abs() - config.arm_deadband_m;
                        if o.residual_m.abs() > config.arm_max_residual_m {
                            inconsistent = true;
                            if o.gradient_m_per_rad.abs() >= config.arm_min_gradient_m_per_rad
                                && !self
                                    .sensor_acceleration(arm_role)
                                    .is_some_and(|a| a > config.max_acceleration_mps2)
                            {
                                let wanted =
                                    -o.residual_m.signum() * outside / o.gradient_m_per_rad;
                                let confidence = chest.confidence.min(arm.confidence);
                                let limit = config.arm_reacquire_rate_degrees_per_sec.to_radians()
                                    * dt
                                    * confidence;
                                let step = wanted.clamp(-limit, limit);
                                self.add_optional_yaw(arm_role, 2 + side, step, segments);
                                diagnostic.applied_degrees = step.to_degrees();
                                if step != 0.0 {
                                    "reacquiring_large_residual"
                                } else {
                                    "large_residual_hand_or_mounting_ambiguous"
                                }
                            } else {
                                "large_residual_hand_or_mounting_ambiguous"
                            }
                        } else if outside <= 0.0 {
                            consistent = true;
                            "within_deadband"
                        } else if o.gradient_m_per_rad.abs() < config.arm_min_gradient_m_per_rad {
                            "poor_geometry"
                        } else if self
                            .sensor_acceleration(arm_role)
                            .is_some_and(|a| a > config.max_acceleration_mps2)
                        {
                            "high_acceleration_constraint_unreliable"
                        } else {
                            consistent = true;
                            let wanted = -o.residual_m.signum() * outside / o.gradient_m_per_rad;
                            let confidence = chest.confidence.min(arm.confidence);
                            let limit =
                                config.arm_rate_degrees_per_sec.to_radians() * dt * confidence;
                            let step = wanted.clamp(-limit, limit);
                            self.add_optional_yaw(arm_role, 2 + side, step, segments);
                            diagnostic.applied_degrees = step.to_degrees();
                            if step != 0.0 {
                                "experimental_hand_correction"
                            } else {
                                "waiting_for_next_frame"
                            }
                        }
                    }
                }
            } else if wrist.is_none() {
                "no_hand_anchor"
            } else {
                "hand_at_rest_not_trusted"
            }
            .into();
            let latch = &mut self.optional_heading.arm_guard[side];
            if diagnostic.status == "disabled" || diagnostic.status == "not_calibrated" {
                latch.force(false);
            } else {
                latch.update(now, inconsistent, consistent, config.guard_hold_secs);
            }
            diagnostic.guarded = latch.set;
            diagnostic.total_degrees = self.optional_heading.total[2 + side].to_degrees();
            diagnostics.push(diagnostic);
        }
        diagnostics
    }

    #[allow(clippy::too_many_arguments)]
    fn correct_foot(
        &mut self,
        now: f64,
        dt: f32,
        side: usize,
        foot_role: Role,
        calf_role: Role,
        config: &OptionalHeadingConfig,
        segments: &mut RoleSegments,
        diagnostic: &mut OptionalHeadingDiagnostic,
    ) -> String {
        // A hold survives only a frame that re-confirms it below: any stale
        // input, unplanted state, break or unusable geometry ends it, so a
        // sensor that returns after a dropout never resumes an old reference.
        let previous_hold = self.optional_heading.foot_hold[side].take();
        let (calf, foot) = (segments[calf_role], segments[foot_role]);
        if !foot.valid {
            return "stale_or_missing_inputs".into();
        }
        // Firmware-held foot: transport confirmed stationary packet suppression
        // (either already past `stale_after_secs` so `foot.held` is true, or in
        // the `silence_secs..=stale_after_secs` transition window with an active
        // firmware-hold lease). Never steer the ankle hinge from held evidence,
        // but preserve an already-established planted hold while the foot stays
        // planted and unguarded.
        if foot.held
            || (previous_hold.is_some()
                && !self.sensor_rate_live(foot_role, now)
                && self.sensor_has_active_hold(foot_role, now))
        {
            let suppressed = self.optional_heading.foot_guard[side].set;
            if config.enable_foot_anchor
                && !suppressed
                && self.contact.contacts()[side].planted()
                && let Some((reference, since)) = previous_hold
                && now >= since
                && let Some(heading) = crate::chain::lateral_heading(foot.rotation)
            {
                let drift = wrap_angle(reference - heading);
                if drift.abs() <= config.anchor_break_degrees.to_radians() {
                    self.optional_heading.foot_hold[side] = Some((reference, since));
                    if self.optional_heading.filter_active {
                        diagnostic.anchored = now - since >= config.anchor_settle_secs;
                        return if diagnostic.anchored {
                            "anchoring_calf".into()
                        } else {
                            "settling_anchor".into()
                        };
                    }
                    return "holding_planted_heading".into();
                }
            }
            return "firmware_held_input_is_not_new_motion_evidence".into();
        }
        if !calf.valid {
            return "stale_or_missing_inputs".into();
        }
        // Calf is firmware-held while the foot is freshly measured: skip
        // ankle-hinge steering, but keep evaluating the foot's own stillness
        // hold and contact veto independently of calf packet suppression.
        if calf.held {
            let suppressed = self.optional_heading.foot_guard[side].set;
            let anchoring = config.enable_foot_anchor && !suppressed;
            let speed = foot.angular_velocity.length();
            if anchoring && speed > config.foot_release_rate_degrees_per_sec.to_radians() {
                self.contact.force_release(side, now);
                self.lock_contact.force_release(side, now);
            }
            if let Some(heading) = crate::chain::lateral_heading(foot.rotation) {
                let quiet = anchoring
                    && self.contact.contacts()[side].planted()
                    && self.sensor_rate_live(foot_role, now)
                    && speed < config.anchor_max_rate_degrees_per_sec.to_radians()
                    && self
                        .sensor_acceleration(foot_role)
                        .is_none_or(|a| a < config.anchor_max_acceleration_mps2);
                if quiet {
                    match previous_hold {
                        Some((reference, since)) if now >= since => {
                            let drift = wrap_angle(reference - heading);
                            if drift.abs() > config.anchor_break_degrees.to_radians() {
                                self.optional_heading.foot_hold[side] = Some((heading, now));
                            } else {
                                self.optional_heading.foot_hold[side] = Some((reference, since));
                                self.add_optional_yaw(foot_role, side, drift, segments);
                                diagnostic.applied_degrees += drift.to_degrees();
                                if self.optional_heading.filter_active {
                                    diagnostic.anchored = now - since >= config.anchor_settle_secs;
                                    return if diagnostic.anchored {
                                        "anchoring_calf".into()
                                    } else {
                                        "settling_anchor".into()
                                    };
                                }
                                return "holding_planted_heading".into();
                            }
                        }
                        _ => self.optional_heading.foot_hold[side] = Some((heading, now)),
                    }
                }
            }
            return "firmware_held_input_is_not_new_motion_evidence".into();
        }
        let Some(observation) = ankle_observation(calf.rotation, foot.rotation) else {
            return "invalid_geometry".into();
        };
        if observation.geometry < config.min_axis_horizontal {
            return "poor_joint_axis_geometry".into();
        }
        diagnostic.residual = observation.residual.to_degrees();
        let misaligned = observation.residual.abs();
        let flexion = observation.flexion.to_degrees();
        let flexion_ok =
            (config.foot_min_flexion_degrees..=config.foot_max_flexion_degrees).contains(&flexion);
        let suppressed = self.optional_heading.foot_guard[side].update(
            now,
            misaligned > config.foot_guard_enter_degrees.to_radians() || !flexion_ok,
            misaligned < config.foot_guard_exit_degrees.to_radians() && flexion_ok,
            config.guard_hold_secs,
        );
        let speed = foot.angular_velocity.length();
        let anchoring = config.enable_foot_anchor && !suppressed;
        if anchoring && speed > config.foot_release_rate_degrees_per_sec.to_radians() {
            // A foot turning this fast is not planted, whatever the ankle
            // position suggests.
            self.contact.force_release(side, now);
            self.lock_contact.force_release(side, now);
        }
        // A zero rate without a live estimate (first samples, a rate restart
        // after a jump or gap) is missing evidence, not stillness.
        let quiet = anchoring
            && self.contact.contacts()[side].planted()
            && self.sensor_rate_live(foot_role, now)
            && speed < config.anchor_max_rate_degrees_per_sec.to_radians()
            && self
                .sensor_acceleration(foot_role)
                .is_none_or(|a| a < config.anchor_max_acceleration_mps2);
        let heading = axis_heading(foot.rotation * Vec3::X);
        let mut held = false;
        if quiet {
            match previous_hold {
                Some((reference, since)) if now >= since => {
                    let drift = wrap_angle(reference - heading);
                    if drift.abs() > config.anchor_break_degrees.to_radians() {
                        self.optional_heading.foot_hold[side] = Some((heading, now));
                    } else {
                        // Slow heading change of a foot that is not turning.
                        self.optional_heading.foot_hold[side] = Some((reference, since));
                        self.add_optional_yaw(foot_role, side, drift, segments);
                        diagnostic.applied_degrees += drift.to_degrees();
                        held = true;
                        diagnostic.anchored = now - since >= config.anchor_settle_secs;
                    }
                }
                _ => self.optional_heading.foot_hold[side] = Some((heading, now)),
            }
        } else {
            self.optional_heading.foot_hold[side] = None;
        }
        if held && self.optional_heading.filter_active {
            // The filter moves the calf toward this foot; steering the foot
            // toward the calf as well would cancel the reference.
            return if diagnostic.anchored {
                "anchoring_calf".into()
            } else {
                "settling_anchor".into()
            };
        }
        if [calf_role, foot_role].into_iter().any(|role| {
            self.sensor_acceleration(role)
                .is_some_and(|a| a > config.max_acceleration_mps2)
        }) {
            return "high_acceleration_constraint_unreliable".into();
        }
        let outside = misaligned - config.foot_deadband_degrees.to_radians();
        if outside <= 0.0 {
            return if held {
                "holding_planted_heading".into()
            } else {
                "within_anatomical_deadband".into()
            };
        }
        let rate = if suppressed {
            config.foot_reacquire_rate_degrees_per_sec
        } else {
            config.foot_rate_degrees_per_sec
        };
        let confidence = calf.confidence.min(foot.confidence) * observation.geometry;
        let step = observation.residual.signum() * outside.min(rate.to_radians() * dt * confidence);
        self.add_optional_yaw(foot_role, side, step, segments);
        diagnostic.applied_degrees += step.to_degrees();
        // Without the filter nothing consumes the anchor: the foot follows the
        // calf and the hold moves with it.
        diagnostic.anchored = false;
        if let Some((reference, _)) = &mut self.optional_heading.foot_hold[side] {
            *reference = wrap_angle(*reference + step);
        }
        if step == 0.0 {
            "waiting_for_next_frame".into()
        } else if suppressed {
            "reacquiring_heading".into()
        } else {
            "experimental_hinge_correction".into()
        }
    }
}
