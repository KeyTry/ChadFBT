//! Heading correction, planted-foot anchor and plausibility guards of the optional foot and
//! upper-arm IMUs (`optional_heading`, EXPERIMENTAL).
//!
//! Synthetic only. Core truth comes from `synthetic::BodyGenerator`, which builds bodies with
//! the estimator's own kinematic model; feet are flat bones that share their calf's lateral
//! heading (`Ry(h_calf)`), arms are rigid bones hung from the estimator's own shoulder point,
//! and hand anchors lie exactly one model forearm from the true elbow. Sensors read the true
//! bone (identity mounting, zero sensor yaw origin) times injected yaw errors. Passing runs
//! show that the layer behaves as designed against that model. They are not evidence of
//! accuracy on a worn body, nor of any comparison with other tracking software. Numbers
//! printed by the drift comparisons are synthetic.

use glam::{Quat, Vec3};
use tracking_core::chain::lateral_heading;
use tracking_core::optional_heading::{
    OptionalHeadingConfig, OptionalHeadingDiagnostic, ankle_observation, elbow_observation,
};
use tracking_core::synthetic::{BodyGenerator, Motion, Scenario, TruthFrame, XorShift64};
use tracking_core::*;

const HZ: f64 = 100.0;
/// Scenario time zero on the core clock (calibration runs from 0 to 1 s).
const START: f64 = 1.2;
const LEFT: usize = 0;

// ---------------------------------------------------------------------------------------------
// Pure functions.

fn degrees(radians: f32) -> f32 {
    radians.to_degrees()
}

#[test]
fn ankle_observation_returns_the_yaw_that_aligns_the_foot_with_its_calf() {
    let mut rng = XorShift64::new(11);
    let mut uniform = |lo: f32, hi: f32| lo + (hi - lo) * rng.uniform() as f32;
    for _ in 0..500 {
        let heading = uniform(-3.1, 3.1);
        let calf = Quat::from_rotation_y(heading) * Quat::from_rotation_x(uniform(-1.0, 1.0));
        let flexion = uniform(-1.2, 0.8);
        let error = uniform(-2.5, 2.5);
        // The foot hinges about the calf's lateral axis, then carries a world-yaw error.
        let foot = Quat::from_rotation_y(error) * calf * Quat::from_rotation_x(flexion);
        let o = ankle_observation(calf, foot).expect("finite");
        assert!(
            (o.residual + error).abs() < 1.0e-3,
            "residual {} for error {}",
            degrees(o.residual),
            degrees(error)
        );
        assert!(o.geometry > 0.99, "pure pitch keeps the axes horizontal");
        // Adding the residual as a left yaw removes the error; the flexion of the corrected
        // foot is the hinge angle (with a yaw error and a tilted calf it is distorted).
        let fixed = ankle_observation(calf, Quat::from_rotation_y(o.residual) * foot).unwrap();
        assert!(fixed.residual.abs() < 1.0e-3);
        assert!(
            (fixed.flexion - flexion).abs() < 1.0e-3,
            "{} vs {flexion}",
            fixed.flexion
        );
    }
    // Toes up is positive flexion.
    let up = ankle_observation(Quat::IDENTITY, Quat::from_rotation_x(0.5)).unwrap();
    assert!(up.flexion > 0.0);
    assert!((Quat::from_rotation_x(0.5) * Vec3::NEG_Z).y > 0.0);
    // A lateral axis near vertical carries no heading: geometry collapses.
    let rolled = Quat::from_rotation_z(1.5);
    assert!(ankle_observation(rolled, rolled).unwrap().geometry < 0.01);
    // Nonfinite input is rejected.
    let nan = Quat::from_xyzw(f32::NAN, 0.0, 0.0, 1.0);
    assert!(ankle_observation(nan, Quat::IDENTITY).is_none());
    assert!(ankle_observation(Quat::IDENTITY, nan).is_none());
    let inf = Quat::from_xyzw(0.0, f32::INFINITY, 0.0, 1.0);
    assert!(ankle_observation(Quat::IDENTITY, inf).is_none());
}

/// A random arm pose with a wrist exactly one forearm from the true elbow.
fn random_arm(rng: &mut XorShift64) -> (Vec3, Quat, Vec3) {
    let mut uniform = |lo: f32, hi: f32| lo + (hi - lo) * rng.uniform() as f32;
    let shoulder = Vec3::new(uniform(-0.3, 0.3), uniform(1.2, 1.5), uniform(-0.3, 0.3));
    let arm = Quat::from_rotation_y(uniform(-3.1, 3.1))
        * Quat::from_rotation_x(uniform(-1.6, 1.6))
        * Quat::from_rotation_z(uniform(-0.6, 0.6));
    let elbow = shoulder - arm * Vec3::Y * UPPER;
    let direction = Vec3::new(uniform(-1.0, 1.0), uniform(-1.0, 1.0), uniform(-1.0, 1.0))
        .try_normalize()
        .unwrap_or(Vec3::X);
    (shoulder, arm, elbow + direction * FOREARM)
}

const UPPER: f32 = 0.30;
const FOREARM: f32 = 0.27;

#[test]
fn elbow_observation_gradient_matches_finite_differences_and_its_step_reduces_the_residual() {
    let mut rng = XorShift64::new(12);
    let mut checked = 0;
    let mut steered = 0;
    for _ in 0..2000 {
        let (shoulder, truth, wrist) = random_arm(&mut rng);
        let truth_residual = elbow_observation(shoulder, truth, wrist, UPPER, FOREARM)
            .unwrap()
            .residual_m;
        assert!(
            truth_residual.abs() < 1.0e-4,
            "the true elbow lies on the sphere"
        );
        let offset = (rng.uniform() as f32 - 0.5) * 1.4;
        let arm = Quat::from_rotation_y(offset) * truth;
        let Some(o) = elbow_observation(shoulder, arm, wrist, UPPER, FOREARM) else {
            continue;
        };
        let h = 1.0e-3;
        let residual_at = |delta: f32| {
            elbow_observation(
                shoulder,
                Quat::from_rotation_y(delta) * arm,
                wrist,
                UPPER,
                FOREARM,
            )
            .unwrap()
            .residual_m
        };
        let numeric = (residual_at(h) - residual_at(-h)) / (2.0 * h);
        assert!(
            (numeric - o.gradient_m_per_rad).abs() < 2.0e-3,
            "gradient {} vs numeric {numeric}",
            o.gradient_m_per_rad
        );
        checked += 1;
        // The layer's step: −sign(r)·(|r| − deadband)/g, clamped to a small rate.
        let deadband = 0.06;
        let outside = o.residual_m.abs() - deadband;
        if outside <= 0.0 || o.gradient_m_per_rad.abs() < 0.12 {
            continue;
        }
        let wanted = -o.residual_m.signum() * outside / o.gradient_m_per_rad;
        let step = wanted.clamp(-0.0005, 0.0005);
        assert!(
            residual_at(step).abs() < o.residual_m.abs(),
            "a step against the residual made it larger"
        );
        steered += 1;
    }
    assert!(checked > 1500 && steered > 200, "{checked} {steered}");
    // Geometry and nonfinite gates.
    let nan = Vec3::new(f32::NAN, 0.0, 0.0);
    assert!(elbow_observation(nan, Quat::IDENTITY, Vec3::ZERO, UPPER, FOREARM).is_none());
    assert!(elbow_observation(Vec3::ZERO, Quat::IDENTITY, nan, UPPER, FOREARM).is_none());
    let bad = Quat::from_xyzw(0.0, f32::INFINITY, 0.0, 1.0);
    assert!(elbow_observation(Vec3::ZERO, bad, Vec3::ZERO, UPPER, FOREARM).is_none());
    // Wrist exactly on the elbow: no direction.
    let elbow = Vec3::new(0.0, -UPPER, 0.0);
    assert!(elbow_observation(Vec3::ZERO, Quat::IDENTITY, elbow, UPPER, FOREARM).is_none());
}

// ---------------------------------------------------------------------------------------------
// TrackingCore harness.

fn id(role: Role) -> String {
    format!("optional-heading-{role:?}")
}

fn sample(role: Role, at: f64, q: Quat) -> SensorSample {
    SensorSample {
        id: id(role),
        orientation_xyzw: q.normalize().to_array(),
        received_at_secs: at,
        acceleration_mps2: None,
        provenance: SensorProvenance::Measured,
    }
}

fn anchor(at: f64, position: Vec3, rotation: Quat) -> AnchorPose {
    AnchorPose {
        position: position.to_array(),
        orientation_xyzw: rotation.to_array(),
        received_at_secs: at,
        valid: true,
        linear_velocity: None,
        angular_velocity: None,
    }
}

fn config(stance: bool, foot: bool, anchor: bool, arm: bool) -> TrackingConfig {
    let mut config = TrackingConfig::default();
    config.estimator.enable_stance_heading = stance;
    config.estimator.optional_heading = OptionalHeadingConfig {
        enable_foot: foot,
        enable_foot_anchor: anchor,
        enable_arm: arm,
        ..OptionalHeadingConfig::default()
    };
    config
}

/// Injected world-yaw error (degrees) of each sensor at scenario time `t`.
type Errors = dyn Fn(Role, f64) -> f32;

fn no_errors() -> Box<Errors> {
    Box::new(|_, _| 0.0)
}

struct Sim {
    core: TrackingCore,
    generator: BodyGenerator,
    roles: Vec<Role>,
    /// True upper-arm bones `[left, right]` (fixed).
    arms: [Quat; 2],
    /// Per scenario time, the left/right hand anchor positions.
    hands: Box<dyn Fn(f64) -> [Option<Vec3>; 2]>,
    errors: Box<Errors>,
    /// Sensors that send nothing.
    silent: Vec<Role>,
    /// Override of a foot's true bone relative to the flat foot (left world factor first,
    /// right factor second), for flexion tests.
    foot_flexion: Box<dyn Fn(usize, f64) -> f32>,
    preview: bool,
    tick: u64,
}

fn foot_truth(truth: &TruthFrame, side: usize) -> Quat {
    let calf = truth.rotations[4 + side];
    Quat::from_rotation_y(lateral_heading(calf).unwrap_or(0.0))
}

impl Sim {
    fn new(config: TrackingConfig, roles: &[Role], script: Vec<Motion>) -> Self {
        Self::with(config, roles, script, false)
    }

    fn with(config: TrackingConfig, roles: &[Role], script: Vec<Motion>, preview: bool) -> Self {
        let generator = Scenario::new("optional-heading", script).generator();
        let mut core = TrackingCore::new(config).unwrap();
        core.set_assignments(
            roles
                .iter()
                .map(|role| RoleAssignment {
                    sensor_id: id(*role),
                    role: *role,
                })
                .collect(),
        )
        .unwrap();
        // Identity sensors at a neutral that the generator's standing pose reproduces
        // closely; the mounting is identity, so later segments are the fed bones.
        let head = generator.frame(0.0).head_position;
        for tick in 0..=100 {
            let at = tick as f64 / HZ;
            for role in roles {
                core.ingest(sample(*role, at, Quat::IDENTITY)).unwrap();
            }
            let anchors = Anchors {
                hmd: Some(anchor(at, head, Quat::IDENTITY)),
                ..Default::default()
            };
            core.solve(at, &anchors);
        }
        let anchors = Anchors {
            hmd: Some(anchor(1.0, head, Quat::IDENTITY)),
            ..Default::default()
        };
        core.calibrate_neutral(1.0, &anchors, preview).unwrap();
        for role in roles {
            core.confirm_manual_mount(*role).unwrap();
        }
        assert!(core.direction_calibrated());
        Self {
            core,
            generator,
            roles: roles.to_vec(),
            arms: [Quat::IDENTITY; 2],
            hands: Box::new(|_| [None, None]),
            errors: no_errors(),
            silent: Vec::new(),
            foot_flexion: Box::new(|_, _| 0.0),
            preview,
            tick: 0,
        }
    }

    fn t(&self) -> f64 {
        self.tick as f64 / HZ
    }

    fn bone(&self, role: Role, truth: &TruthFrame, t: f64) -> Quat {
        let core_index = Role::CORE.iter().position(|r| *r == role);
        let bone = match (core_index, role) {
            (Some(i), _) => truth.rotations[i],
            (None, Role::LeftFoot) => {
                foot_truth(truth, 0) * Quat::from_rotation_x((self.foot_flexion)(0, t))
            }
            (None, Role::RightFoot) => {
                foot_truth(truth, 1) * Quat::from_rotation_x((self.foot_flexion)(1, t))
            }
            (None, Role::LeftUpperArm) => self.arms[0],
            (None, Role::RightUpperArm) => self.arms[1],
            _ => Quat::IDENTITY,
        };
        Quat::from_rotation_y((self.errors)(role, t).to_radians()) * bone
    }

    /// One frame; returns the truth and the frame.
    fn step(&mut self) -> (TruthFrame, TrackingFrame) {
        self.tick += 1;
        let t = self.t();
        let at = START + t;
        let truth = self.generator.frame(t);
        for role in self.roles.clone() {
            if !self.silent.contains(&role) {
                self.core
                    .ingest(sample(role, at, self.bone(role, &truth, t)))
                    .unwrap();
            }
        }
        let hands = (self.hands)(t);
        let anchors = Anchors {
            hmd: Some(anchor(at, truth.head_position, truth.head_rotation)),
            left_hand: hands[0].map(|p| anchor(at, p, Quat::IDENTITY)),
            right_hand: hands[1].map(|p| anchor(at, p, Quat::IDENTITY)),
        };
        let frame = self.core.solve(at, &anchors);
        assert_finite(&frame);
        if self.preview {
            assert!(frame.preview_only);
            assert!(frame.targets.iter().all(|t| !t.valid));
        }
        (truth, frame)
    }

    fn run(&mut self, until: f64, mut each: impl FnMut(&Sim, &TruthFrame, &TrackingFrame)) {
        while self.t() + 1.0e-9 < until {
            let (truth, frame) = self.step();
            each(self, &truth, &frame);
        }
    }

    fn last(&mut self, until: f64) -> (TruthFrame, TrackingFrame) {
        let mut last = None;
        while self.t() + 1.0e-9 < until {
            last = Some(self.step());
        }
        last.expect("at least one frame")
    }
}

fn assert_finite(frame: &TrackingFrame) {
    for t in &frame.targets {
        assert!(
            t.position
                .iter()
                .chain(&t.orientation_xyzw)
                .chain(&t.linear_velocity)
                .chain(&t.angular_velocity)
                .all(|v| v.is_finite())
                && t.confidence.is_finite(),
            "{t:?}"
        );
    }
    for j in &frame.joints {
        assert!(j.position.iter().all(|v| v.is_finite()), "{j:?}");
    }
    for s in &frame.segments {
        assert!(s.orientation_xyzw.iter().all(|v| v.is_finite()), "{s:?}");
    }
    for d in &frame.estimator.optional_heading {
        assert!(
            d.residual.is_finite() && d.applied_degrees.is_finite() && d.total_degrees.is_finite(),
            "{d:?}"
        );
    }
}

fn ten() -> Vec<Role> {
    Role::ALL.to_vec()
}

fn eight_with_feet() -> Vec<Role> {
    Role::CORE
        .into_iter()
        .chain([Role::LeftFoot, Role::RightFoot])
        .collect()
}

fn target(frame: &TrackingFrame, role: TargetRole) -> &TargetPose {
    frame
        .targets
        .iter()
        .find(|t| t.role == role)
        .unwrap_or_else(|| panic!("{role:?} missing"))
}

fn segment_rotation(frame: &TrackingFrame, role: Role) -> Quat {
    Quat::from_array(
        frame
            .segments
            .iter()
            .find(|s| s.role == role)
            .unwrap()
            .orientation_xyzw,
    )
}

fn diagnostic(frame: &TrackingFrame, role: Role) -> &OptionalHeadingDiagnostic {
    frame
        .estimator
        .optional_heading
        .iter()
        .find(|d| d.role == role)
        .unwrap_or_else(|| panic!("no diagnostic for {role:?}"))
}

fn wrap_degrees(value: f32) -> f32 {
    (value + 180.0).rem_euclid(360.0) - 180.0
}

/// Signed lateral-heading error of a published segment against a true bone (degrees).
fn heading_error(published: Quat, truth: Quat) -> f32 {
    wrap_degrees(degrees(
        lateral_heading(published).unwrap() - lateral_heading(truth).unwrap(),
    ))
}

fn foot_error(frame: &TrackingFrame, truth: &TruthFrame, side: usize) -> f32 {
    let role = [Role::LeftFoot, Role::RightFoot][side];
    heading_error(segment_rotation(frame, role), foot_truth(truth, side))
}

fn calf_error(frame: &TrackingFrame, truth: &TruthFrame, side: usize) -> f32 {
    let role = [Role::LeftCalf, Role::RightCalf][side];
    heading_error(segment_rotation(frame, role), truth.rotations[4 + side])
}

// ---------------------------------------------------------------------------------------------
// (1) A drifting foot IMU, standing still with a live headset and the stance filter.

const DRIFT_SECS: f64 = 60.0;
const FOOT_DRIFT_DPS: f32 = 0.5;

fn foot_drift_run(foot: bool, anchor: bool) -> (f32, f32) {
    let mut sim = Sim::new(
        config(true, foot, anchor, false),
        &eight_with_feet(),
        vec![Motion::stand(DRIFT_SECS)],
    );
    sim.errors = Box::new(|role, t| {
        if role == Role::LeftFoot {
            FOOT_DRIFT_DPS * t as f32
        } else {
            0.0
        }
    });
    let mut worst = 0.0_f32;
    let mut anchored_frames = 0;
    let (truth, frame) = {
        let mut last = None;
        sim.run(DRIFT_SECS, |_, truth, frame| {
            worst = worst.max(foot_error(frame, truth, LEFT).abs());
            if anchor && diagnostic(frame, Role::LeftFoot).anchored {
                anchored_frames += 1;
            }
            last = Some((*truth, frame.clone()));
        });
        last.unwrap()
    };
    if anchor {
        assert!(anchored_frames > 5000, "anchored {anchored_frames} frames");
    }
    (foot_error(&frame, &truth, LEFT), worst)
}

#[test]
fn a_planted_foot_anchor_cancels_foot_gyro_drift() {
    let (off, off_worst) = foot_drift_run(false, false);
    let (leash, leash_worst) = foot_drift_run(true, false);
    let (anchored, anchored_worst) = foot_drift_run(true, true);
    println!(
        "foot drift {FOOT_DRIFT_DPS}°/s over {DRIFT_SECS} s: final|worst foot heading error \
         off {off:.2}|{off_worst:.2}°, hinge leash {leash:.2}|{leash_worst:.2}°, \
         leash + anchor {anchored:.2}|{anchored_worst:.2}°"
    );
    let injected = FOOT_DRIFT_DPS * DRIFT_SECS as f32;
    assert!((off - injected).abs() < 1.0, "{off}");
    // The leash bounds it at its deadband (the calf is truthful here).
    let deadband = OptionalHeadingConfig::default().foot_deadband_degrees;
    assert!(leash_worst < deadband + 1.0, "{leash_worst}");
    // The anchor holds the planted foot's heading instead.
    assert!(anchored_worst < 1.0, "{anchored_worst}");
}

// ---------------------------------------------------------------------------------------------
// (2) A drifting CALF with a truthful foot: the anchored foot holds the calf.

const CALF_DRIFT_DPS: f32 = 0.3;

struct CalfRun {
    calf_final: f32,
    calf_worst: f32,
    foot_worst: f32,
    ankle_updates: u32,
}

fn calf_drift_run(foot: bool, anchor: bool, script: Vec<Motion>) -> CalfRun {
    let secs = script.iter().map(Motion::duration).sum::<f64>();
    let mut sim = Sim::new(
        config(true, foot, anchor, false),
        &eight_with_feet(),
        script,
    );
    sim.errors = Box::new(|role, t| {
        if role == Role::LeftCalf {
            CALF_DRIFT_DPS * t as f32
        } else {
            0.0
        }
    });
    let mut run = CalfRun {
        calf_final: 0.0,
        calf_worst: 0.0,
        foot_worst: 0.0,
        ankle_updates: 0,
    };
    sim.run(secs, |_, truth, frame| {
        let calf = calf_error(frame, truth, LEFT);
        run.calf_final = calf;
        run.calf_worst = run.calf_worst.max(calf.abs());
        run.foot_worst = run.foot_worst.max(foot_error(frame, truth, LEFT).abs());
        run.ankle_updates = frame.estimator.stance.priors.ankle[LEFT].updates;
    });
    run
}

#[test]
fn an_anchored_foot_holds_a_drifting_calf_through_the_ankle_prior() {
    let script = || vec![Motion::stand(DRIFT_SECS)];
    let off = calf_drift_run(false, false, script());
    let leash = calf_drift_run(true, false, script());
    let anchored = calf_drift_run(true, true, script());
    for (label, run) in [
        ("stance only", &off),
        ("hinge leash", &leash),
        ("leash + anchor", &anchored),
    ] {
        println!(
            "calf drift {CALF_DRIFT_DPS}°/s standing {DRIFT_SECS} s, {label}: calf final \
             {:.2}° worst {:.2}°, foot worst {:.2}°, ankle prior updates {}",
            run.calf_final, run.calf_worst, run.foot_worst, run.ankle_updates
        );
    }
    let injected = CALF_DRIFT_DPS * DRIFT_SECS as f32;
    // Standing still, nothing else observes the calf heading.
    assert!(off.calf_final.abs() > 0.8 * injected, "{}", off.calf_final);
    assert_eq!(off.ankle_updates, 0);
    // Without the anchor the leash drags the truthful foot along with the drifting calf.
    assert!(leash.calf_final.abs() > 0.8 * injected);
    assert_eq!(leash.ankle_updates, 0);
    assert!(leash.foot_worst > 5.0, "{}", leash.foot_worst);
    // With it, the truthful foot stays put and the ankle prior holds the calf: the error
    // settles a few degrees outside the prior's deadband (the lag of a filter that models
    // a constant yaw against a steady ramp) instead of growing with time. Measured, not
    // designed: see the printed numbers.
    let deadband = StanceDeadband::ankle();
    assert!(anchored.ankle_updates > 0);
    assert!(anchored.foot_worst < 1.0, "{}", anchored.foot_worst);
    assert!(
        anchored.calf_final.abs() < 0.8 * off.calf_final.abs(),
        "{} vs {}",
        anchored.calf_final,
        off.calf_final
    );
    assert!(
        anchored.calf_final.abs() > deadband,
        "corrected only outside the deadband"
    );
    assert!(
        anchored.calf_worst < deadband + 6.0,
        "bounded near the deadband: {}",
        anchored.calf_worst
    );
}

struct StanceDeadband;
impl StanceDeadband {
    fn ankle() -> f32 {
        tracking_core::stance_heading::StanceHeadingConfig::default()
            .ankle_prior
            .deadband_degrees
    }
}

#[test]
fn walking_with_a_drifting_calf_quantifies_the_anchor() {
    // Walking: the stance filter's displacement measurement already observes the legs. This
    // records how much the anchor adds; it asserts only that it does not make things worse.
    let script = || {
        vec![
            Motion::stand(2.0),
            Motion::walk(24),
            Motion::turn(180.0),
            Motion::walk(24),
            Motion::stand(2.0),
        ]
    };
    let off = calf_drift_run(false, false, script());
    let anchored = calf_drift_run(true, true, script());
    for (label, run) in [("stance only", &off), ("leash + anchor", &anchored)] {
        println!(
            "calf drift {CALF_DRIFT_DPS}°/s walking, {label}: calf final {:.2}° worst {:.2}°, \
             foot worst {:.2}°, ankle prior updates {}",
            run.calf_final, run.calf_worst, run.foot_worst, run.ankle_updates
        );
    }
    assert!(anchored.calf_worst <= off.calf_worst + 1.0);
}

// ---------------------------------------------------------------------------------------------
// (3) A real pivot of a planted foot is not cancelled by the hold.

#[test]
fn a_fast_pivot_of_a_planted_foot_is_followed_not_cancelled() {
    let script = vec![Motion::stand(3.0), Motion::turn(90.0), Motion::stand(2.0)];
    let secs = script.iter().map(Motion::duration).sum::<f64>();
    let mut sim = Sim::new(config(true, true, true, false), &eight_with_feet(), script);
    let mut anchored_before = false;
    let mut worst_after = 0.0_f32;
    let mut worst = 0.0_f32;
    sim.run(secs, |sim, truth, frame| {
        let error = foot_error(frame, truth, LEFT)
            .abs()
            .max(foot_error(frame, truth, 1).abs());
        worst = worst.max(error);
        if sim.t() < 3.0 && diagnostic(frame, Role::LeftFoot).anchored {
            anchored_before = true;
        }
        if sim.t() > secs - 1.0 {
            worst_after = worst_after.max(error);
        }
    });
    println!("90° pivot with the anchor: worst foot error {worst:.2}°, after {worst_after:.2}°");
    assert!(anchored_before, "the feet were anchored before the turn");
    assert!(worst_after < 2.0, "{worst_after}");
    assert!(worst < 6.0, "{worst}");
}

#[test]
fn a_recovery_under_an_anchored_foot_is_not_undone_by_the_hold() {
    let mut sim = Sim::new(
        config(true, true, true, false),
        &eight_with_feet(),
        vec![Motion::stand(9.0)],
    );
    // Inside the leash deadband, so only recovery can remove it.
    sim.errors = Box::new(|role, _| if role == Role::LeftFoot { 4.0 } else { 0.0 });
    let (truth, frame) = sim.last(4.0);
    assert!(diagnostic(&frame, Role::LeftFoot).anchored);
    assert!((foot_error(&frame, &truth, LEFT) - 4.0).abs() < 0.1);
    assert!((diagnostic(&frame, Role::LeftFoot).residual + 4.0).abs() < 0.1);
    sim.core.request_recovery(START + sim.t());
    let mut applied = false;
    let mut worst_after = 0.0_f32;
    sim.run(9.0, |sim, _, frame| {
        if matches!(frame.recovery, RecoveryState::Applied { .. }) {
            applied = true;
        }
        // Recovery re-heads every validated segment to the headset (which also removes the
        // generator's toe-out, by design of recovery): compare the foot with its calf.
        if sim.t() > 6.0 {
            worst_after = worst_after.max(diagnostic(frame, Role::LeftFoot).residual.abs());
        }
    });
    assert!(applied, "recovery applied");
    println!("anchored foot 4° off, after recovery: worst foot-calf residual {worst_after:.2}°");
    assert!(worst_after < 0.5, "{worst_after}");
}

// ---------------------------------------------------------------------------------------------
// (4) Hinge leash without contact: bounded rate, stops at the deadband.

#[test]
fn without_contacts_the_leash_pulls_a_yaw_offset_foot_to_its_deadband_at_a_bounded_rate() {
    // Stance and leg IK off: no contact gate runs, so nothing is planted (as when seated or
    // in swing).
    let mut sim = Sim::new(
        config(false, true, true, false),
        &eight_with_feet(),
        vec![Motion::stand(15.0)],
    );
    sim.errors = Box::new(|role, _| if role == Role::LeftFoot { 20.0 } else { 0.0 });
    let defaults = OptionalHeadingConfig::default();
    let limit = defaults.foot_rate_degrees_per_sec / HZ as f32 + 1.0e-3;
    let mut previous = None;
    let mut max_step = 0.0_f32;
    let (truth, frame) = {
        let mut last = None;
        sim.run(15.0, |_, truth, frame| {
            let d = diagnostic(frame, Role::LeftFoot);
            assert!(!d.anchored && !d.guarded, "{d:?}");
            assert!(d.applied_degrees <= 0.0, "toward the calf only: {d:?}");
            // The first frame after calibration has the clamped 50 ms dt.
            if previous.is_some() {
                max_step = max_step.max(d.applied_degrees.abs());
            }
            let error = foot_error(frame, truth, LEFT);
            if let Some(previous) = previous {
                assert!(
                    error <= previous + 1.0e-3,
                    "monotone: {previous} -> {error}"
                );
            }
            previous = Some(error);
            last = Some((*truth, frame.clone()));
        });
        last.unwrap()
    };
    let error = foot_error(&frame, &truth, LEFT);
    println!("leash: 20° -> {error:.2}° in 15 s, largest step {max_step:.4}°");
    assert!(max_step <= limit, "{max_step} > {limit}");
    assert!(
        (error - defaults.foot_deadband_degrees).abs() < 0.1,
        "stops at the deadband: {error}"
    );
    assert_eq!(
        target(&frame, TargetRole::LeftFoot).orientation_source,
        Evidence::MeasuredOrientation
    );
}

// ---------------------------------------------------------------------------------------------
// (5) Guards: a sudden yaw jump (reboot) and an implausible flexion.

fn source_timeline(sim: &mut Sim, until: f64) -> Vec<(f64, Evidence, f32)> {
    let mut out = Vec::new();
    sim.run(until, |sim, truth, frame| {
        out.push((
            sim.t(),
            target(frame, TargetRole::LeftFoot).orientation_source,
            foot_error(frame, truth, LEFT),
        ));
    });
    out
}

fn assert_suppressed_then_reacquired(timeline: &[(f64, Evidence, f32)], from: f64, label: &str) {
    let measured = Evidence::MeasuredOrientation;
    assert!(
        timeline
            .iter()
            .filter(|(t, ..)| *t < from)
            .all(|(_, s, _)| *s == measured),
        "{label}: measured before"
    );
    let first_inferred = timeline
        .iter()
        .find(|(t, s, _)| *t >= from && *s == Evidence::Inferred)
        .unwrap_or_else(|| panic!("{label}: never suppressed"))
        .0;
    let back = timeline
        .iter()
        .find(|(t, s, _)| *t > first_inferred && *s == measured)
        .unwrap_or_else(|| panic!("{label}: never re-acquired"))
        .0;
    let (_, last_source, last_error) = *timeline.last().unwrap();
    println!(
        "{label}: suppressed after {:.2} s, measured again after {:.2} s, final error {last_error:.2}°",
        first_inferred - from,
        back - from
    );
    assert_eq!(last_source, measured, "{label}");
    assert!(
        last_error.abs() < OptionalHeadingConfig::default().foot_deadband_degrees + 0.5,
        "{label}: {last_error}"
    );
}

#[test]
fn a_foot_that_jumps_in_yaw_is_suppressed_then_reacquired() {
    for (stance, label) in [(false, "no contacts"), (true, "standing, stance on")] {
        let mut sim = Sim::new(
            config(stance, true, true, false),
            &eight_with_feet(),
            vec![Motion::stand(12.0)],
        );
        sim.errors = Box::new(|role, t| {
            if role == Role::LeftFoot && t >= 4.0 {
                100.0
            } else {
                0.0
            }
        });
        let timeline = source_timeline(&mut sim, 12.0);
        // The guard needs its hold time before suppressing.
        let first_inferred = timeline
            .iter()
            .find(|(_, s, _)| *s == Evidence::Inferred)
            .unwrap()
            .0;
        assert!(first_inferred >= 4.0 + 0.49, "{label}: {first_inferred}");
        assert_suppressed_then_reacquired(&timeline, 4.0, label);
    }
}

#[test]
fn a_reported_restart_suppresses_the_foot_at_once() {
    let mut sim = Sim::new(
        config(true, true, true, false),
        &eight_with_feet(),
        vec![Motion::stand(12.0)],
    );
    sim.errors = Box::new(|role, t| {
        if role == Role::LeftFoot && t >= 4.0 {
            -70.0
        } else {
            0.0
        }
    });
    let mut timeline = source_timeline(&mut sim, 4.0);
    // The transport reports the reboot before the first sample with the new origin.
    assert_eq!(
        sim.core.optional_sensor_restarted(&id(Role::LeftFoot)),
        Some(Role::LeftFoot)
    );
    assert_eq!(sim.core.optional_sensor_restarted("unknown"), None);
    assert_eq!(sim.core.optional_sensor_restarted(&id(Role::Chest)), None);
    let (_, frame) = sim.step();
    assert_eq!(
        target(&frame, TargetRole::LeftFoot).orientation_source,
        Evidence::Inferred
    );
    assert!(diagnostic(&frame, Role::LeftFoot).guarded);
    timeline.extend(source_timeline(&mut sim, 12.0));
    assert_suppressed_then_reacquired(&timeline, 4.0, "restart reported");
    // The certification survived: the foot never had to be calibrated again.
    assert!(
        sim.core
            .export_profile()
            .direction_calibrated_roles
            .contains(&Role::LeftFoot)
    );
}

#[test]
fn a_restarted_foot_is_not_trusted_again_by_switching_the_guard_off() {
    let mut sim = Sim::new(
        config(false, true, false, false),
        &eight_with_feet(),
        vec![Motion::stand(3.0)],
    );
    sim.last(1.0);
    sim.core.optional_sensor_restarted(&id(Role::LeftFoot));
    let mut off = sim.core.config().clone();
    off.estimator.optional_heading.enable_foot = false;
    sim.core.set_config(off).unwrap();
    let (_, frame) = sim.last(1.5);
    assert_eq!(
        target(&frame, TargetRole::LeftFoot).orientation_source,
        Evidence::Inferred
    );
    assert!(
        !sim.core
            .export_profile()
            .direction_calibrated_roles
            .contains(&Role::LeftFoot)
    );
    // Without the guard a restart simply ends the certification.
    sim.core.optional_sensor_restarted(&id(Role::RightFoot));
    let (_, frame) = sim.last(2.0);
    assert_eq!(
        target(&frame, TargetRole::RightFoot).orientation_source,
        Evidence::Inferred
    );
}

#[test]
fn a_foot_bent_beyond_the_anatomical_range_is_suppressed_until_it_returns() {
    let mut sim = Sim::new(
        config(false, true, false, false),
        &eight_with_feet(),
        vec![Motion::stand(10.0)],
    );
    // 70° toes up (beyond the 50° default) between 3 s and 6 s.
    sim.foot_flexion = Box::new(|side, t| {
        if side == 0 && (3.0..6.0).contains(&t) {
            70.0_f32.to_radians()
        } else {
            0.0
        }
    });
    let mut timeline = Vec::new();
    sim.run(10.0, |sim, _, frame| {
        timeline.push((
            sim.t(),
            target(frame, TargetRole::LeftFoot).orientation_source,
            diagnostic(frame, Role::LeftFoot).residual,
        ));
    });
    let inferred: Vec<f64> = timeline
        .iter()
        .filter(|(_, s, _)| *s == Evidence::Inferred)
        .map(|(t, ..)| *t)
        .collect();
    println!(
        "flexion guard: inferred from {:.2} s to {:.2} s",
        inferred.first().unwrap(),
        inferred.last().unwrap()
    );
    assert!(*inferred.first().unwrap() >= 3.49);
    assert!(*inferred.first().unwrap() <= 3.6);
    assert!(*inferred.last().unwrap() < 6.6);
    assert_eq!(timeline.last().unwrap().1, Evidence::MeasuredOrientation);
    // The heading itself was never wrong: no yaw was applied.
    assert!(timeline.iter().all(|(_, _, residual)| residual.abs() < 0.5));
}

// ---------------------------------------------------------------------------------------------
// (6) Upper arm from the hand anchor.

struct ArmPose {
    /// True left/right upper-arm bones.
    arms: [Quat; 2],
    /// Forearm directions (unit) from the elbow, per side.
    forearms: [Vec3; 2],
}

fn arm_pose(raise_degrees: f32, across: f32) -> ArmPose {
    let raise = Quat::from_rotation_x(raise_degrees.to_radians());
    ArmPose {
        arms: [raise, raise],
        // Toward the midline (left arm: +X), slightly up and forward.
        forearms: [
            Vec3::new(across, 0.3, -0.4).normalize(),
            Vec3::new(-across, 0.3, -0.4).normalize(),
        ],
    }
}

fn shoulders(frame: &TrackingFrame) -> [Vec3; 2] {
    [JointRole::LeftShoulder, JointRole::RightShoulder].map(|role| {
        Vec3::from_array(
            frame
                .joints
                .iter()
                .find(|j| j.joint == role)
                .unwrap()
                .position,
        )
    })
}

fn true_elbows(shoulders: [Vec3; 2], pose: &ArmPose, upper: f32) -> [Vec3; 2] {
    [0, 1].map(|s| shoulders[s] - pose.arms[s] * Vec3::Y * upper)
}

enum Hand {
    None,
    Moving,
    Resting,
    OutOfReach,
    /// A moving anchor far off the forearm sphere but within reach.
    Inconsistent,
}

struct ArmRun {
    initial_error_m: f32,
    final_error_m: f32,
    final_frame: TrackingFrame,
    max_step: f32,
    guarded: bool,
}

fn arm_run(pose: ArmPose, offset_degrees: f32, hand: Hand, enable: bool, secs: f64) -> ArmRun {
    let mut sim = Sim::new(
        config(false, false, false, enable),
        &ten(),
        vec![Motion::stand(secs + 1.0)],
    );
    sim.arms = pose.arms;
    let (_, first) = sim.step();
    let shoulder = shoulders(&first);
    let body = sim.core.config().anthropometrics.clone();
    let elbows = true_elbows(shoulder, &pose, body.upper_arm_length_m);
    let forearm = body.forearm_length_m;
    let forearms = pose.forearms;
    sim.hands = Box::new(move |t| {
        let wobble = |s: usize| {
            let phase = (t * 1.3) as f32 + s as f32;
            (forearms[s] + 0.15 * Vec3::new(phase.sin(), phase.cos(), 0.0)).normalize()
        };
        match hand {
            Hand::None => [None, None],
            Hand::Moving => [0, 1].map(|s| Some(elbows[s] + wobble(s) * forearm)),
            Hand::Resting => [0, 1].map(|s| Some(elbows[s] + forearms[s] * forearm)),
            Hand::OutOfReach => {
                [0, 1].map(|s| Some(shoulder[s] + Vec3::new(0.0, 0.0, -1.2) + 0.1 * wobble(s)))
            }
            // A controller held above the shoulder: within reach, about 0.3 m off the
            // forearm sphere.
            Hand::Inconsistent => {
                [0, 1].map(|s| Some(2.0 * shoulder[s] - elbows[s] + 0.05 * wobble(s)))
            }
        }
    });
    // Mirror-symmetric offsets: the left arm turned outward-forward, the right likewise.
    sim.errors = Box::new(move |role, _| match role {
        Role::LeftUpperArm => offset_degrees,
        Role::RightUpperArm => -offset_degrees,
        _ => 0.0,
    });
    let elbow_error = |frame: &TrackingFrame| {
        [TargetRole::LeftElbow, TargetRole::RightElbow]
            .iter()
            .enumerate()
            .map(|(s, role)| Vec3::from_array(target(frame, *role).position).distance(elbows[s]))
            .fold(0.0_f32, f32::max)
    };
    let (_, frame) = sim.step();
    let initial_error_m = elbow_error(&frame);
    let mut max_step = 0.0_f32;
    let mut guarded = false;
    let mut last = frame;
    sim.run(secs, |_, _, frame| {
        for role in [Role::LeftUpperArm, Role::RightUpperArm] {
            let d = diagnostic(frame, role);
            max_step = max_step.max(d.applied_degrees.abs());
            guarded |= d.guarded;
        }
        for role in [TargetRole::LeftElbow, TargetRole::RightElbow] {
            assert!(target(frame, role).valid, "an elbow is never invalidated");
        }
        last = frame.clone();
    });
    ArmRun {
        initial_error_m,
        final_error_m: elbow_error(&last),
        final_frame: last,
        max_step,
        guarded,
    }
}

#[test]
fn a_moving_hand_anchor_steers_a_yaw_offset_upper_arm_toward_the_true_elbow() {
    let run = arm_run(arm_pose(60.0, 1.0), 30.0, Hand::Moving, true, 30.0);
    let limit = OptionalHeadingConfig::default().arm_rate_degrees_per_sec / HZ as f32 + 1.0e-3;
    let deadband = OptionalHeadingConfig::default().arm_deadband_m;
    for role in [Role::LeftUpperArm, Role::RightUpperArm] {
        let d = diagnostic(&run.final_frame, role);
        println!("{role:?}: {d:?}");
        assert!(d.residual.abs() <= deadband * 100.0 + 0.5, "{d:?}");
        assert!(!d.guarded);
    }
    println!(
        "arm 30° yaw offset, moving hand: elbow error {:.3} m -> {:.3} m, largest step {:.4}°",
        run.initial_error_m, run.final_error_m, run.max_step
    );
    assert!(run.max_step <= limit);
    assert!(run.final_error_m < 0.5 * run.initial_error_m);
    // The scalar forearm constraint only brings the residual inside its deadband: the
    // elbow is not driven to the truth exactly.
    assert!(run.final_error_m < 0.08, "{}", run.final_error_m);
}

#[test]
fn without_a_usable_moving_hand_the_upper_arm_is_left_alone() {
    let reference = arm_run(arm_pose(60.0, 1.0), 30.0, Hand::Moving, false, 4.0);
    for (hand, status) in [
        (Hand::None, "no_hand_anchor"),
        (Hand::Resting, "hand_at_rest_not_trusted"),
        (Hand::OutOfReach, "hand_out_of_reach"),
    ] {
        let run = arm_run(arm_pose(60.0, 1.0), 30.0, hand, true, 4.0);
        for role in [Role::LeftUpperArm, Role::RightUpperArm] {
            let d = diagnostic(&run.final_frame, role);
            assert_eq!(d.status, status);
            assert_eq!(d.total_degrees, 0.0, "{d:?}");
            assert!(!d.guarded);
        }
        for role in [TargetRole::LeftElbow, TargetRole::RightElbow] {
            assert_eq!(
                target(&run.final_frame, role).position,
                target(&reference.final_frame, role).position,
                "{status}"
            );
        }
        assert_eq!(run.max_step, 0.0, "{status}");
    }
}

#[test]
fn arm_steps_never_grow_the_residual_across_a_sweep_of_poses() {
    let mut rng = XorShift64::new(31);
    let mut corrected = 0;
    for _ in 0..8 {
        let raise = 20.0 + 80.0 * rng.uniform() as f32;
        let across = 0.3 + 0.9 * rng.uniform() as f32;
        let offset = (rng.uniform() as f32 - 0.5) * 60.0;
        let mut sim = Sim::new(
            config(false, false, false, true),
            &ten(),
            vec![Motion::stand(4.0)],
        );
        let pose = arm_pose(raise, across);
        sim.arms = pose.arms;
        let (_, first) = sim.step();
        let shoulder = shoulders(&first);
        let body = sim.core.config().anthropometrics.clone();
        let elbows = true_elbows(shoulder, &pose, body.upper_arm_length_m);
        let forearm = body.forearm_length_m;
        let forearms = pose.forearms;
        sim.hands = Box::new(move |t| {
            [0, 1].map(|s| {
                let phase = (t * 1.3) as f32 + s as f32;
                let direction =
                    (forearms[s] + 0.15 * Vec3::new(phase.sin(), phase.cos(), 0.0)).normalize();
                Some(elbows[s] + direction * forearm)
            })
        });
        sim.errors = Box::new(move |role, _| {
            if matches!(role, Role::LeftUpperArm | Role::RightUpperArm) {
                offset
            } else {
                0.0
            }
        });
        let mut previous: [Option<f32>; 2] = [None, None];
        sim.run(4.0, |_, _, frame| {
            for (s, role) in [Role::LeftUpperArm, Role::RightUpperArm].iter().enumerate() {
                let d = diagnostic(frame, *role);
                // Residual evaluated before this frame's step: it must not grow while the
                // hand moves only slowly.
                if let Some(p) = previous[s]
                    && d.applied_degrees != 0.0
                {
                    assert!(
                        d.residual.abs() <= p.abs() + 0.3,
                        "raise {raise} across {across} offset {offset}: {p} -> {}",
                        d.residual
                    );
                    corrected += 1;
                }
                previous[s] = (d.status == "experimental_hand_correction").then_some(d.residual);
            }
        });
    }
    assert!(corrected > 100, "{corrected}");
}

#[test]
fn a_persistently_inconsistent_hand_demotes_the_elbow_but_never_invalidates_it() {
    let consistent = arm_run(arm_pose(60.0, 1.0), 0.0, Hand::Moving, true, 3.0);
    let run = arm_run(arm_pose(60.0, 1.0), 0.0, Hand::Inconsistent, true, 3.0);
    assert!(run.guarded);
    for (role, arm) in [
        (TargetRole::LeftElbow, Role::LeftUpperArm),
        (TargetRole::RightElbow, Role::RightUpperArm),
    ] {
        let d = diagnostic(&run.final_frame, arm);
        assert_eq!(d.status, "large_residual_hand_or_mounting_ambiguous");
        assert!(d.guarded);
        assert_eq!(d.total_degrees, 0.0, "a large residual never steers");
        let demoted = target(&run.final_frame, role);
        let normal = target(&consistent.final_frame, role);
        assert!(demoted.valid);
        let factor = OptionalHeadingConfig::default().arm_inconsistent_confidence;
        assert!(
            (demoted.confidence - normal.confidence * factor).abs() < 1.0e-4,
            "{} vs {}",
            demoted.confidence,
            normal.confidence
        );
        assert_eq!(demoted.position, normal.position);
    }
}

// ---------------------------------------------------------------------------------------------
// (7) Stale optional sensor, preview and switched-off layers.

#[test]
fn a_stale_foot_invalidates_its_target_and_offers_no_anchor() {
    let mut sim = Sim::new(
        config(true, true, true, false),
        &eight_with_feet(),
        vec![Motion::stand(8.0)],
    );
    let (_, frame) = sim.last(3.0);
    assert!(diagnostic(&frame, Role::LeftFoot).anchored);
    assert!(frame.estimator.stance.priors.ankle[LEFT].active);
    sim.silent = vec![Role::LeftFoot];
    let stale_after = sim.core.config().stale_after_secs;
    sim.run(3.0 + stale_after + 0.05, |_, _, _| {});
    sim.run(4.0, |_, _, frame| {
        let foot = target(frame, TargetRole::LeftFoot);
        assert!(!foot.valid && foot.confidence == 0.0, "{foot:?}");
        let d = diagnostic(frame, Role::LeftFoot);
        assert!(!d.anchored, "{d:?}");
        assert_eq!(d.status, "stale_or_missing_inputs");
        assert!(!frame.estimator.stance.priors.ankle[LEFT].active);
        assert!(target(frame, TargetRole::RightFoot).valid);
    });
    // Back: valid at once, but the anchor is not resumed from the old hold; it needs a live
    // rate estimate and a full settling time again.
    sim.silent.clear();
    let back = sim.t();
    let settle = OptionalHeadingConfig::default().anchor_settle_secs;
    sim.run(back + settle - 0.02, |_, _, frame| {
        assert!(target(frame, TargetRole::LeftFoot).valid);
        assert!(!diagnostic(frame, Role::LeftFoot).anchored);
    });
    let (_, frame) = sim.last(back + 1.0);
    assert!(diagnostic(&frame, Role::LeftFoot).anchored);
}

#[test]
fn preview_never_runs_the_optional_layers() {
    let mut sim = Sim::with(
        config(true, true, true, true),
        &ten(),
        vec![Motion::stand(4.0)],
        true,
    );
    sim.errors = Box::new(|role, t| {
        if role == Role::LeftFoot {
            20.0 + t as f32
        } else {
            0.0
        }
    });
    sim.run(4.0, |_, _, frame| {
        assert!(frame.estimator.contacts.iter().all(|c| !c.planted()));
        for d in &frame.estimator.optional_heading {
            assert_eq!(d.status, "not_calibrated", "{d:?}");
            assert!(!d.anchored && !d.guarded);
            assert_eq!(d.applied_degrees, 0.0);
        }
    });
}

/// The frame without the optional-heading diagnostics, which do not exist before this layer.
fn comparable(frame: &TrackingFrame) -> String {
    let mut frame = frame.clone();
    frame.estimator.optional_heading.clear();
    serde_json::to_string(&frame).unwrap()
}

fn errors_everywhere() -> Box<Errors> {
    Box::new(|role, t| {
        let i = Role::ALL.iter().position(|r| *r == role).unwrap() as f32;
        (0.4 + 0.1 * i) * t as f32 + 3.0 * (i - 4.0)
    })
}

#[test]
fn switched_off_or_with_six_trackers_every_output_is_unchanged() {
    let script = || {
        vec![
            Motion::stand(1.0),
            Motion::walk(6),
            Motion::turn(90.0),
            Motion::stand(1.0),
        ]
    };
    let secs = script().iter().map(Motion::duration).sum::<f64>();
    // Six trackers: all three enables make no difference at all.
    let mut on = Sim::new(config(true, true, true, true), &Role::CORE, script());
    let mut off = Sim::new(config(true, false, false, false), &Role::CORE, script());
    for sim in [&mut on, &mut off] {
        sim.errors = errors_everywhere();
    }
    while on.t() + 1.0e-9 < secs {
        let (_, a) = on.step();
        let (_, b) = off.step();
        assert!(a.estimator.optional_heading.is_empty());
        assert_eq!(
            serde_json::to_string(&a).unwrap(),
            serde_json::to_string(&b).unwrap()
        );
    }
    // Ten trackers, all enables off: tuning values are inert, every optional segment is the
    // raw measurement, and the six core segments are those of the six-tracker run.
    let mut tuned = config(true, false, false, false);
    tuned.estimator.optional_heading.foot_rate_degrees_per_sec = 30.0;
    tuned
        .estimator
        .optional_heading
        .anchor_max_rate_degrees_per_sec = 50.0;
    tuned.estimator.optional_heading.guard_hold_secs = 0.0;
    let mut a = Sim::new(config(true, false, false, false), &ten(), script());
    let mut b = Sim::new(tuned, &ten(), script());
    let mut six = Sim::new(config(true, false, false, false), &Role::CORE, script());
    for sim in [&mut a, &mut b, &mut six] {
        sim.errors = errors_everywhere();
    }
    let hands = |t: f64| {
        [
            Some(Vec3::new(-0.3, 1.0 + 0.1 * t.sin() as f32, -0.3)),
            Some(Vec3::new(0.3, 1.0, -0.3 - 0.1 * t.cos() as f32)),
        ]
    };
    a.hands = Box::new(hands);
    b.hands = Box::new(hands);
    while a.t() + 1.0e-9 < secs {
        let (truth, x) = a.step();
        let (_, y) = b.step();
        let (_, z) = six.step();
        assert_eq!(comparable(&x), comparable(&y));
        for d in &x.estimator.optional_heading {
            assert_eq!(d.status, "disabled");
            assert_eq!(d.applied_degrees, 0.0);
            assert!(!d.guarded && !d.anchored);
        }
        for role in Role::CORE {
            assert_eq!(
                segment_rotation(&x, role).to_array(),
                segment_rotation(&z, role).to_array(),
                "{role:?}"
            );
        }
        let t = a.t();
        for role in motion_calibration::OPTIONAL_ROLES {
            let raw = a.bone(role, &truth, t);
            let published = segment_rotation(&x, role);
            assert!(raw.dot(published).abs() > 1.0 - 1.0e-6, "{role:?}");
        }
    }
}
