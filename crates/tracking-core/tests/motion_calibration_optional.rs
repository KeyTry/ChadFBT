//! Movement calibration of the optional roles (feet and upper arms), EXPERIMENTAL.
//!
//! Synthetic only. Core truth comes from the parametric generator in `motion_support`; feet
//! and upper arms are added here as rigid bones that rotate in the body's sagittal plane
//! (`bone = Ry(h)·Rx(−tilt)`, tilt = top of the bone forward). A foot plantarflexes on top of
//! its calf during knee lifts; an upper arm raised forward has a NEGATIVE top-forward tilt
//! (its shoulder end tips backward, the elbow goes forward). Sensors read
//! `q = Ry(−psi)·B·M⁻¹` with arbitrary heading offsets and mountings. Everything shares the
//! estimator's own model (rigid segments, upright neutral, yaw-only sensor-world offsets), so
//! passing runs show agreement with that model, not accuracy on a worn body.

mod motion_support;

use std::collections::BTreeSet;

use glam::{Quat, Vec3};
use motion_support::*;
use tracking_core::forward_calibration::ForwardAlignment;
use tracking_core::motion_calibration::*;
use tracking_core::synthetic::XorShift64;
use tracking_core::*;

const OPT: [Role; 4] = OPTIONAL_ROLES;
const LEFT_FOOT: usize = 0;
const RIGHT_FOOT: usize = 1;
const LEFT_ARM: usize = 2;
const RIGHT_ARM: usize = 3;
const RATE_HZ: f64 = 100.0;

// ---------------------------------------------------------------------------------------------
// Ten-bone synthetic script.

/// Optional-bone movement for one phase, in [`OPTIONAL_ROLES`] order.
#[derive(Clone, Copy, Debug)]
enum Extra {
    /// Feet flat, arms hanging.
    Rest,
    /// Each foot tips `gain` times as far as its calf (calf tilt plus plantarflexion).
    FeetHang { gain: f32 },
    /// Both arms raised straight forward and lowered again (repeated bumps).
    ArmRaise { left: f32, right: f32, period: f64 },
    /// Arms held rigidly against the torso: same rotation as the chest.
    ArmsWithChest,
    /// Feet rock toes-up and toes-down symmetrically (two-sided).
    FeetRock { degrees: f32, period: f64 },
    /// Ramp (1 s smoothstep, as `hold` does for the core) into fixed tilts.
    Hold { tilts: [f32; 4] },
}

struct Script {
    core: Modified<Parametric>,
    extras: Vec<(f64, Extra)>,
}

impl Script {
    fn new(head_yaw_degrees: f32) -> Self {
        Self {
            core: Modified {
                inner: Parametric::new(HEADING, Vec::new()),
                mods: Mods {
                    head_yaw_degrees,
                    ..Mods::default()
                },
            },
            extras: Vec::new(),
        }
    }

    fn then(mut self, phase: Phase, extra: Extra) -> Self {
        self.extras.push((phase.secs, extra));
        self.core.inner.phases.push(phase);
        self
    }

    fn duration(&self) -> f64 {
        self.core.duration()
    }

    fn top_forward_degrees(bone: Quat) -> f32 {
        let tip = Quat::from_rotation_y(-HEADING) * bone * Vec3::Y;
        (-tip.z).atan2(tip.y).to_degrees()
    }

    fn extra_tilts(&self, at: f64, core: &Truth) -> [f32; 4] {
        let mut start = 0.0;
        let mut found = None;
        for (secs, extra) in &self.extras {
            if at < start + secs {
                found = Some((*extra, at - start));
                break;
            }
            start += secs;
        }
        let (extra, t) = match found {
            Some(found) => found,
            None => match self.extras.last() {
                Some((secs, extra @ Extra::Hold { .. })) => (*extra, *secs),
                _ => (Extra::Rest, 0.0),
            },
        };
        let bump = |period: f64| (0.5 * (1.0 - (std::f64::consts::TAU * t / period).cos())) as f32;
        match extra {
            Extra::Rest => [0.0; 4],
            Extra::FeetHang { gain } => [
                gain * Self::top_forward_degrees(core.bones[4]),
                gain * Self::top_forward_degrees(core.bones[5]),
                0.0,
                0.0,
            ],
            Extra::ArmRaise {
                left,
                right,
                period,
            } => [0.0, 0.0, -left * bump(period), -right * bump(period)],
            Extra::ArmsWithChest => {
                let chest = Self::top_forward_degrees(core.bones[0]);
                [0.0, 0.0, chest, chest]
            }
            Extra::FeetRock { degrees, period } => {
                let s = degrees * (std::f64::consts::TAU * t / period).sin() as f32;
                [s, -s, 0.0, 0.0]
            }
            Extra::Hold { tilts } => {
                let x = t.clamp(0.0, 1.0);
                let s = (x * x * (3.0 - 2.0 * x)) as f32;
                tilts.map(|v| v * s)
            }
        }
    }

    /// Core truth and the four optional bones.
    fn truth(&self, at: f64) -> (Truth, [Quat; 4]) {
        let core = self.core.truth(at);
        let yaw = Quat::from_rotation_y(HEADING);
        let tilts = self.extra_tilts(at, &core);
        (
            core,
            tilts.map(|t| (yaw * Quat::from_rotation_x(-t.to_radians())).normalize()),
        )
    }
}

/// Sensor heading offsets and mountings of the four optional sensors.
#[derive(Clone, Debug)]
struct OptRig {
    psi: [f32; 4],
    mounts: [Quat; 4],
}

impl OptRig {
    fn new(psi_degrees: [f32; 4]) -> Self {
        Self {
            psi: psi_degrees.map(f32::to_radians),
            mounts: std::array::from_fn(|i| {
                let i = i as f32;
                (Quat::from_rotation_z(0.9 - 0.5 * i)
                    * Quat::from_rotation_x(-0.6 + 0.37 * i)
                    * Quat::from_rotation_y(1.1 + 0.8 * i))
                .normalize()
            }),
        }
    }

    fn clean(&self, bone: Quat, i: usize) -> Quat {
        (Quat::from_rotation_y(-self.psi[i]) * bone * self.mounts[i].conjugate()).normalize()
    }
}

fn noisy(q: Quat, rng: &mut XorShift64, sigma_degrees: f32) -> Quat {
    let noise = Vec3::new(
        rng.gaussian() as f32,
        rng.gaussian() as f32,
        rng.gaussian() as f32,
    ) * sigma_degrees.to_radians();
    (q * Quat::from_scaled_axis(noise)).normalize()
}

fn angle_degrees(a: Quat, b: Quat) -> f32 {
    2.0 * a.dot(b).abs().clamp(0.0, 1.0).acos().to_degrees()
}

/// Arbitrary non-neutral bone rotations (tilt, abduction and twist mixed) for checking that a
/// solved alignment is the true one everywhere, not only at the neutral it is built from.
fn probe_bones() -> Vec<Quat> {
    let yaw = Quat::from_rotation_y(HEADING);
    [
        (0.7, 0.0, 0.0),
        (-1.1, 0.0, 0.0),
        (0.4, 0.5, -0.3),
        (-0.9, -0.4, 1.2),
        (1.3, 0.2, 2.5),
    ]
    .into_iter()
    .map(|(x, z, y)| {
        (yaw * Quat::from_rotation_x(x) * Quat::from_rotation_z(z) * Quat::from_rotation_y(y))
            .normalize()
    })
    .collect()
}

// ---------------------------------------------------------------------------------------------
// Calibrator-level runner.

#[derive(Clone, Copy, Debug)]
struct Feed {
    /// Optional roles registered with `add_optional`.
    register: [bool; 4],
    /// Optional roles whose samples are fed.
    feed: [bool; 4],
    /// Feed the six core streams.
    core: bool,
    /// Stop the chest stream after this time.
    chest_until: Option<f64>,
    /// The left-foot sensor is on the right foot and vice versa.
    swap_feet: bool,
}

impl Feed {
    fn all() -> Self {
        Self {
            register: [true; 4],
            feed: [true; 4],
            core: true,
            chest_until: None,
            swap_feet: false,
        }
    }
    fn none() -> Self {
        Self {
            register: [false; 4],
            feed: [false; 4],
            ..Self::all()
        }
    }
}

const NEUTRAL: f64 = 0.5;

struct Outcome {
    status: MotionCalibrationStatus,
    solution: Result<MotionCalibrationSolution, CoreError>,
    optional_outcomes: Vec<(Role, SampleOutcome)>,
}

fn run_calibrator(script: &Script, rig: &Rig, opt: &OptRig, feed: Feed, seed: u64) -> Outcome {
    let mut calibrator = MotionCalibrator::new(MotionCalibrationConfig::default()).unwrap();
    let (neutral_truth, neutral_extra) = script.truth(NEUTRAL);
    let neutral: [Quat; 6] = std::array::from_fn(|i| rig.clean(&neutral_truth, i));
    // Reference = true body heading: a perfect solve maps sensors to the true bones.
    calibrator.begin(NEUTRAL, neutral, HEADING, None).unwrap();
    for (j, role) in OPT.iter().enumerate() {
        if feed.register[j] {
            calibrator
                .add_optional(*role, opt.clean(neutral_extra[j], j))
                .unwrap();
        }
    }
    // Separate noise streams keep the core input identical whatever is optional.
    let mut core_rng = XorShift64::new(seed);
    let mut opt_rng = XorShift64::new(seed ^ 0x9e37_79b9_7f4a_7c15);
    let mut optional_outcomes = Vec::new();
    let mut k = 1_u64;
    loop {
        let at = NEUTRAL + k as f64 / RATE_HZ;
        if at > script.duration() + 1.0e-9 {
            break;
        }
        let (truth, extra) = script.truth(at);
        if feed.core {
            for i in 0..6 {
                let q = noisy(rig.clean(&truth, i), &mut core_rng, 0.3);
                if i == 0 && feed.chest_until.is_some_and(|until| at > until) {
                    continue;
                }
                calibrator.observe_sensor(i, at, q);
            }
        }
        for (j, role) in OPT.iter().enumerate() {
            let bone = if feed.swap_feet && j < 2 {
                extra[1 - j]
            } else {
                extra[j]
            };
            let q = noisy(opt.clean(bone, j), &mut opt_rng, 0.3);
            if feed.feed[j] {
                optional_outcomes.push((*role, calibrator.observe_optional(*role, at, q)));
            }
        }
        k += 1;
    }
    let status = calibrator.status();
    let solution = calibrator.solve();
    Outcome {
        status,
        solution,
        optional_outcomes,
    }
}

fn optional_status(status: &MotionCalibrationStatus, role: Role) -> &MotionSegmentStatus {
    status
        .optional_segments
        .iter()
        .find(|s| s.role == role)
        .unwrap_or_else(|| panic!("{role:?} not registered"))
}

fn optional_alignment(
    solution: &MotionCalibrationSolution,
    role: Role,
) -> Option<ForwardAlignment> {
    solution
        .optional_alignments
        .iter()
        .find(|(r, _)| *r == role)
        .map(|(_, a)| *a)
}

fn gates(segment: &MotionSegmentStatus) -> Vec<MotionGate> {
    segment.blockers.iter().map(|b| b.gate).collect()
}

/// Max angle between `Ry(psi)·q·M` and the true bone over the probe poses, and the heading
/// error of the solved `psi` (degrees).
fn solved_errors(alignment: &ForwardAlignment, opt: &OptRig, j: usize) -> (f32, f32) {
    let yaw = Quat::from_rotation_y(alignment.heading_alignment_radians);
    let mount = Quat::from_array(alignment.mounting_xyzw);
    let pose = probe_bones()
        .into_iter()
        .map(|bone| angle_degrees((yaw * opt.clean(bone, j) * mount).normalize(), bone))
        .fold(0.0_f32, f32::max);
    let psi = wrap_degrees((alignment.heading_alignment_radians - opt.psi[j]).to_degrees());
    (pose, psi)
}

/// Bow, knee lifts with hanging feet, then forward arm raises with an upright torso.
fn instructed_script() -> Script {
    Script::new(0.0)
        .then(stand(1.0), Extra::Rest)
        .then(bows(2, 60.0, 30.0), Extra::Rest)
        .then(march(4), Extra::FeetHang { gain: 2.5 })
        .then(
            stand(8.0),
            Extra::ArmRaise {
                left: 70.0,
                right: 60.0,
                period: 2.0,
            },
        )
        .then(stand(1.0), Extra::Rest)
}

// ---------------------------------------------------------------------------------------------
// (a) Instructed movement solves feet and arms, including sensor yaws near ±180°.

#[test]
fn feet_and_upper_arms_solve_the_true_rotation_at_non_neutral_poses() {
    let script = instructed_script();
    let yaw_sets = [
        [179.5, -179.5, 180.0, -178.0],
        [-179.9, 179.9, 90.0, -90.0],
        [10.0, -135.0, 177.0, -2.0],
    ];
    for (n, psi) in yaw_sets.into_iter().enumerate() {
        let opt = OptRig::new(psi);
        let result = run_calibrator(&script, &Rig::standard(40 + n as u64), &opt, Feed::all(), 7);
        assert!(
            result.status.ready,
            "core blockers {:?}",
            result.status.blockers
        );
        assert!(result.status.optional_ready());
        let solution = result.solution.as_ref().expect("solution");
        assert_eq!(solution.optional_alignments.len(), 4);
        for (j, role) in OPT.iter().enumerate() {
            let segment = optional_status(&result.status, *role);
            assert!(segment.ready, "{role:?}: {:?}", segment.blockers);
            assert!(
                matches!(segment.sign, SignEvidence::OneSided { .. }),
                "{role:?} {:?}",
                segment.sign
            );
            let alignment = optional_alignment(solution, *role).unwrap();
            let (pose, psi_error) = solved_errors(&alignment, &opt, j);
            println!("psi set {n} {role:?}: pose error {pose:.2}°, heading error {psi_error:.2}°");
            assert!(psi_error.abs() < 2.0, "{role:?} heading error {psi_error}°");
            assert!(pose < 2.0, "{role:?} pose error {pose}°");
        }
    }
}

// ---------------------------------------------------------------------------------------------
// (b) The chest gate.

#[test]
fn arms_held_against_a_bowing_torso_give_no_excitation_and_no_sign() {
    let bows_only = Script::new(0.0)
        .then(stand(1.0), Extra::Rest)
        .then(bows(3, 60.0, 30.0), Extra::ArmsWithChest)
        .then(stand(1.0), Extra::Rest);
    let opt = OptRig::new([30.0, -60.0, 170.0, -100.0]);
    let result = run_calibrator(&bows_only, &Rig::standard(3), &opt, Feed::all(), 3);
    let gate = MotionCalibrationConfig::default().arm_max_chest_tilt_degrees;
    for role in [Role::LeftUpperArm, Role::RightUpperArm] {
        let arm = optional_status(&result.status, role);
        println!("{role:?} against a bowing torso: {arm:?}");
        assert!(!arm.ready);
        // Only samples taken while the chest was within the gate count (plus noise).
        assert!(arm.max_tilt_degrees < gate + 1.5, "{role:?} {arm:?}");
        assert!(gates(arm).contains(&MotionGate::Excitation));
        assert!(
            !matches!(arm.sign, SignEvidence::OneSided { .. }),
            "{role:?}: the torso-locked arm produced a sign {:?}",
            arm.sign
        );
        assert!(arm.sensor_forward_heading_radians.is_none());
    }
    assert!(!result.status.optional_ready());
    // The same torso-locked bows followed by the instructed movement solve correctly.
    let full = Script::new(0.0)
        .then(stand(1.0), Extra::Rest)
        .then(bows(3, 60.0, 30.0), Extra::ArmsWithChest)
        .then(march(4), Extra::FeetHang { gain: 2.5 })
        .then(
            stand(8.0),
            Extra::ArmRaise {
                left: 70.0,
                right: 60.0,
                period: 2.0,
            },
        )
        .then(stand(1.0), Extra::Rest);
    let result = run_calibrator(&full, &Rig::standard(3), &opt, Feed::all(), 3);
    let solution = result.solution.as_ref().expect("core solves");
    for (j, role) in [
        (LEFT_ARM, Role::LeftUpperArm),
        (RIGHT_ARM, Role::RightUpperArm),
    ] {
        let arm = optional_status(&result.status, role);
        assert!(arm.ready, "{role:?} {:?}", arm.blockers);
        let alignment = optional_alignment(solution, role).unwrap();
        let (pose, psi_error) = solved_errors(&alignment, &opt, j);
        assert!(
            psi_error.abs() < 2.0 && pose < 2.0,
            "{role:?} {psi_error} {pose}"
        );
    }
}

#[test]
fn arm_samples_without_a_fresh_chest_sample_are_never_evidence() {
    let raise = Script::new(0.0).then(stand(2.0), Extra::Rest).then(
        stand(8.0),
        Extra::ArmRaise {
            left: 70.0,
            right: 60.0,
            period: 2.0,
        },
    );
    let opt = OptRig::new([0.0, 0.0, 120.0, -45.0]);
    let arms_only = Feed {
        register: [false, false, true, true],
        feed: [false, false, true, true],
        core: false,
        chest_until: None,
        swap_feet: false,
    };
    // No core stream at all.
    let result = run_calibrator(&raise, &Rig::standard(4), &opt, arms_only, 4);
    // Chest stops 1 s after neutral; hip and legs keep streaming.
    let chest_stops = Feed {
        core: true,
        chest_until: Some(NEUTRAL + 1.0),
        ..arms_only
    };
    let stale = run_calibrator(&raise, &Rig::standard(4), &opt, chest_stops, 4);
    for (label, result) in [("no chest", &result), ("stale chest", &stale)] {
        assert!(
            result
                .optional_outcomes
                .iter()
                .all(|(_, o)| !matches!(o, SampleOutcome::Accepted { evidence: true })),
            "{label}"
        );
        for role in [Role::LeftUpperArm, Role::RightUpperArm] {
            let arm = optional_status(&result.status, role);
            assert!(!arm.ready, "{label}");
            // Only resting samples (noise) counted while the chest was still fresh.
            assert!(arm.max_tilt_degrees < 1.5, "{label} {arm:?}");
            assert_eq!(arm.evidence_secs, 0.0, "{label}");
            assert_eq!(arm.sign, SignEvidence::Unknown, "{label}");
            assert!(
                arm.accepted_samples > 900,
                "{label}: samples are still accepted"
            );
        }
    }
}

// ---------------------------------------------------------------------------------------------
// (c) Isolation from the core solve and input validation.

#[test]
fn optional_segments_never_change_the_core_solve() {
    let script = instructed_script();
    let rig = Rig::standard(12);
    let opt = OptRig::new([179.5, -179.5, 180.0, -178.0]);
    let baseline = run_calibrator(&script, &rig, &opt, Feed::none(), 12);
    assert!(baseline.status.ready);
    assert!(baseline.status.optional_segments.is_empty());
    assert!(baseline.status.optional_ready(), "vacuously ready");
    let base = baseline.solution.as_ref().unwrap();
    assert!(base.optional_alignments.is_empty());
    let silent = Feed {
        feed: [false; 4],
        ..Feed::all()
    };
    let unmoved = Script::new(0.0)
        .then(stand(1.0), Extra::Rest)
        .then(bows(2, 60.0, 30.0), Extra::Rest)
        .then(march(4), Extra::Rest)
        .then(stand(9.0), Extra::Rest);
    let variants = [
        (
            "registered but silent",
            run_calibrator(&script, &rig, &opt, silent, 12),
        ),
        (
            "fed but unmoved",
            run_calibrator(&unmoved, &rig, &opt, Feed::all(), 12),
        ),
        (
            "fed and solved",
            run_calibrator(&script, &rig, &opt, Feed::all(), 12),
        ),
    ];
    let unmoved_core = run_calibrator(&unmoved, &rig, &opt, Feed::none(), 12);
    for (label, result) in &variants {
        let reference = if *label == "fed but unmoved" {
            &unmoved_core
        } else {
            &baseline
        };
        assert_eq!(result.status.ready, reference.status.ready, "{label}");
        assert_eq!(result.status.segments, reference.status.segments, "{label}");
        assert_eq!(result.status.blockers, reference.status.blockers, "{label}");
        let solution = result.solution.as_ref().expect(label);
        let expected = reference.solution.as_ref().unwrap();
        assert_eq!(
            format!("{:?}", solution.alignments),
            format!("{:?}", expected.alignments),
            "{label}: core alignments must be bit-identical"
        );
        assert_eq!(
            solution.reference_heading_radians.to_bits(),
            expected.reference_heading_radians.to_bits()
        );
        assert_eq!(result.status.optional_segments.len(), 4, "{label}");
    }
    for (label, result) in &variants[..2] {
        assert!(!result.status.optional_ready(), "{label}");
        assert!(
            result
                .solution
                .as_ref()
                .unwrap()
                .optional_alignments
                .is_empty(),
            "{label}"
        );
        for segment in &result.status.optional_segments {
            assert!(!segment.ready, "{label} {segment:?}");
        }
    }
    let silent = &variants[0].1;
    for segment in &silent.status.optional_segments {
        assert_eq!(gates(segment)[0], MotionGate::NoData);
        assert_eq!(segment.accepted_samples, 0);
    }
}

#[test]
fn optional_samples_are_validated() {
    let mut calibrator = MotionCalibrator::new(MotionCalibrationConfig::default()).unwrap();
    assert!(
        calibrator
            .add_optional(Role::LeftFoot, Quat::IDENTITY)
            .is_err()
    );
    assert_eq!(
        calibrator.observe_optional(Role::LeftFoot, 1.0, Quat::IDENTITY),
        SampleOutcome::Rejected {
            reason: RejectReason::NotActive
        }
    );
    calibrator
        .begin(1.0, [Quat::IDENTITY; 6], 0.0, None)
        .unwrap();
    // Core and unknown roles are not optional roles.
    assert!(
        calibrator
            .add_optional(Role::Chest, Quat::IDENTITY)
            .is_err()
    );
    assert!(
        calibrator
            .add_optional(Role::LeftFoot, Quat::from_xyzw(f32::NAN, 0.0, 0.0, 1.0))
            .is_err()
    );
    assert!(
        calibrator
            .add_optional(Role::LeftFoot, Quat::from_xyzw(0.0, 0.0, 0.0, 0.0))
            .is_err()
    );
    calibrator
        .add_optional(Role::LeftFoot, Quat::IDENTITY)
        .unwrap();
    let invalid_role = SampleOutcome::Rejected {
        reason: RejectReason::InvalidRole,
    };
    assert_eq!(
        calibrator.observe_optional(Role::RightUpperArm, 1.1, Quat::IDENTITY),
        invalid_role,
        "registered roles only"
    );
    assert_eq!(
        calibrator.observe_optional(Role::Chest, 1.1, Quat::IDENTITY),
        invalid_role
    );
    let nonfinite = SampleOutcome::Rejected {
        reason: RejectReason::NonFinite,
    };
    assert_eq!(
        calibrator.observe_optional(
            Role::LeftFoot,
            1.1,
            Quat::from_xyzw(0.0, f32::INFINITY, 0.0, 1.0)
        ),
        nonfinite
    );
    assert_eq!(
        calibrator.observe_optional(Role::LeftFoot, f64::NAN, Quat::IDENTITY),
        nonfinite
    );
    assert_eq!(
        calibrator.observe_optional(Role::LeftFoot, 0.9, Quat::IDENTITY),
        SampleOutcome::Rejected {
            reason: RejectReason::BeforeNeutral
        }
    );
    assert_eq!(
        calibrator.observe_optional(Role::LeftFoot, 1.2, Quat::IDENTITY),
        SampleOutcome::Accepted { evidence: false }
    );
    let out_of_order = SampleOutcome::Rejected {
        reason: RejectReason::OutOfOrder,
    };
    assert_eq!(
        calibrator.observe_optional(Role::LeftFoot, 1.2, Quat::IDENTITY),
        out_of_order
    );
    assert_eq!(
        calibrator.observe_optional(Role::LeftFoot, 1.15, Quat::IDENTITY),
        out_of_order
    );
    let status = calibrator.status();
    assert_eq!(status.optional_segments.len(), 1);
    let foot = &status.optional_segments[0];
    assert_eq!(foot.role, Role::LeftFoot);
    assert_eq!((foot.accepted_samples, foot.rejected_samples), (1, 5));
    // Rejected optional samples never touched the core segments.
    assert!(status.segments.iter().all(|s| s.accepted_samples == 0));
    // Shared clock: an optional sample far ahead makes older core samples stale, exactly as
    // a core stream ahead of the others does.
    assert_eq!(
        calibrator.observe_optional(Role::LeftFoot, 2.0, Quat::IDENTITY),
        SampleOutcome::ResumedAfterGap
    );
    assert_eq!(
        calibrator.observe_sensor(0, 1.5, Quat::IDENTITY),
        SampleOutcome::Rejected {
            reason: RejectReason::Stale
        }
    );
}

// ---------------------------------------------------------------------------------------------
// (d) Two-sided foot motion leaves the sign undetermined.

#[test]
fn feet_rocking_both_ways_stay_undetermined_instead_of_guessing() {
    let script = Script::new(0.0)
        .then(stand(1.0), Extra::Rest)
        .then(bows(2, 60.0, 30.0), Extra::Rest)
        .then(march(4), Extra::Rest)
        .then(
            stand(8.0),
            Extra::FeetRock {
                degrees: 30.0,
                period: 1.6,
            },
        )
        .then(stand(1.0), Extra::Rest);
    let opt = OptRig::new([175.0, -170.0, 0.0, 0.0]);
    let feet = Feed {
        register: [true, true, false, false],
        feed: [true, true, false, false],
        ..Feed::all()
    };
    let result = run_calibrator(&script, &Rig::standard(5), &opt, feet, 5);
    assert!(result.status.ready, "the core still solves");
    let solution = result.solution.as_ref().unwrap();
    assert!(solution.optional_alignments.is_empty());
    for role in [Role::LeftFoot, Role::RightFoot] {
        let foot = optional_status(&result.status, role);
        println!("{role:?} rocking: one-sidedness {:?}", foot.one_sidedness);
        assert!(!foot.ready);
        assert_eq!(foot.sign, SignEvidence::Undetermined);
        assert!(gates(foot).contains(&MotionGate::OneSidedness), "{foot:?}");
        assert!(foot.sensor_forward_heading_radians.is_none());
        assert!(foot.heading_alignment_radians.is_none());
        // Excitation and planarity themselves pass: only the sign is missing.
        assert!(!gates(foot).contains(&MotionGate::Excitation));
        assert!(!gates(foot).contains(&MotionGate::Planarity));
    }
}

// ---------------------------------------------------------------------------------------------
// (e) Left/right foot swap guard.

fn swap_warned(status: &MotionCalibrationStatus) -> bool {
    status.warnings.iter().any(|w| {
        w.kind == MotionWarningKind::SuspectedLeftRightSwap
            && w.roles == vec![Role::LeftFoot, Role::RightFoot]
    })
}

#[test]
fn correctly_assigned_feet_are_not_suspected_of_a_swap() {
    let opt = OptRig::new([30.0, -60.0, 0.0, 0.0]);
    let result = run_calibrator(
        &instructed_script(),
        &Rig::standard(6),
        &opt,
        Feed::all(),
        6,
    );
    for role in [Role::LeftFoot, Role::RightFoot] {
        let foot = optional_status(&result.status, role);
        assert!(foot.ready, "{role:?} {:?}", foot.blockers);
        assert!(!gates(foot).contains(&MotionGate::SuspectedSwap));
    }
    assert!(!swap_warned(&result.status));
}

#[test]
fn swapped_feet_are_blocked_and_warned_without_touching_the_core() {
    let opt = OptRig::new([30.0, -60.0, 0.0, 0.0]);
    let swapped = Feed {
        swap_feet: true,
        ..Feed::all()
    };
    let result = run_calibrator(&instructed_script(), &Rig::standard(6), &opt, swapped, 6);
    let reference = run_calibrator(
        &instructed_script(),
        &Rig::standard(6),
        &opt,
        Feed::all(),
        6,
    );
    for role in [Role::LeftFoot, Role::RightFoot] {
        let foot = optional_status(&result.status, role);
        println!("{role:?} swapped: {:?}", foot.blockers);
        assert!(!foot.ready);
        assert!(gates(foot).contains(&MotionGate::SuspectedSwap), "{foot:?}");
    }
    assert!(swap_warned(&result.status));
    let solution = result.solution.as_ref().expect("the core still solves");
    assert!(
        solution
            .optional_alignments
            .iter()
            .all(|(role, _)| !matches!(role, Role::LeftFoot | Role::RightFoot)),
        "a swapped foot is never certified"
    );
    // Arms and the core are unaffected.
    assert!(result.status.ready);
    assert_eq!(result.status.segments, reference.status.segments);
    assert_eq!(
        format!("{:?}", solution.alignments),
        format!("{:?}", reference.solution.as_ref().unwrap().alignments)
    );
    for role in [Role::LeftUpperArm, Role::RightUpperArm] {
        assert!(optional_status(&result.status, role).ready, "{role:?}");
    }
}

fn squat_tilts(t: f64) -> [f32; 6] {
    let phi = (0.5 * (1.0 - (std::f64::consts::TAU * t / 2.5).cos())) as f32;
    [
        0.0,
        25.0 * phi,
        -50.0 * phi,
        -50.0 * phi,
        40.0 * phi,
        40.0 * phi,
    ]
}

#[test]
fn squats_lift_both_thighs_and_never_suggest_a_foot_swap() {
    // Heels rise with the calves (feet tip half as far): both thighs are lifted whenever a
    // foot tilts, so the same-side and other-side times are equal.
    let script = Script::new(0.0)
        .then(stand(1.0), Extra::Rest)
        .then(
            Phase {
                movement: Movement::Custom { tilts: squat_tilts },
                secs: 10.0,
            },
            Extra::FeetHang { gain: 0.5 },
        )
        .then(stand(1.0), Extra::Rest);
    let opt = OptRig::new([30.0, -60.0, 0.0, 0.0]);
    for feed in [
        Feed::all(),
        Feed {
            swap_feet: true,
            ..Feed::all()
        },
    ] {
        let result = run_calibrator(&script, &Rig::standard(8), &opt, feed, 8);
        for role in [Role::LeftFoot, Role::RightFoot] {
            let foot = optional_status(&result.status, role);
            assert!(foot.max_tilt_degrees > 15.0, "{foot:?}");
            assert!(
                !gates(foot).contains(&MotionGate::SuspectedSwap),
                "swap {}: {foot:?}",
                feed.swap_feet
            );
        }
        assert!(!swap_warned(&result.status));
    }
}

#[test]
fn foot_swap_settings_are_validated() {
    for config in [
        MotionCalibrationConfig {
            foot_swap_ratio: 1.0,
            ..Default::default()
        },
        MotionCalibrationConfig {
            foot_swap_ratio: f32::NAN,
            ..Default::default()
        },
        MotionCalibrationConfig {
            foot_swap_min_secs: 0.0,
            ..Default::default()
        },
        MotionCalibrationConfig {
            foot_swap_thigh_lift_degrees: 95.0,
            ..Default::default()
        },
    ] {
        assert!(config.validate().is_err(), "{config:?}");
    }
    assert!(MotionCalibrationConfig::default().validate().is_ok());
}

// ---------------------------------------------------------------------------------------------
// TrackingCore level (public API, live with a synthetic headset).

const NEUTRAL_AT: f64 = 1.2;

fn sensor_id(role: Role) -> String {
    format!("optional-test-{role:?}")
}

fn core_for(roles: &[Role]) -> TrackingCore {
    let mut core = TrackingCore::new(TrackingConfig::default()).unwrap();
    core.set_assignments(
        roles
            .iter()
            .map(|role| RoleAssignment {
                sensor_id: sensor_id(*role),
                role: *role,
            })
            .collect(),
    )
    .unwrap();
    core
}

fn ten_roles() -> Vec<Role> {
    Role::CORE.into_iter().chain(OPT).collect()
}

struct Feeder<'a> {
    script: &'a Script,
    rig: Rig,
    opt: OptRig,
    roles: Vec<Role>,
    rng: XorShift64,
    opt_rng: XorShift64,
    tick: u64,
    silent: BTreeSet<Role>,
}

impl<'a> Feeder<'a> {
    fn new(script: &'a Script, roles: Vec<Role>, seed: u64) -> Self {
        Self {
            script,
            rig: Rig::standard(seed),
            // Nontrivial yaw offsets, one close to 180°.
            opt: OptRig::new([178.0, -150.0, 179.0, -120.0]),
            roles,
            rng: XorShift64::new(seed),
            opt_rng: XorShift64::new(seed ^ 0x5bd1_e995),
            tick: 0,
            silent: BTreeSet::new(),
        }
    }

    fn now(&self) -> f64 {
        self.tick as f64 / RATE_HZ
    }

    fn anchors(&mut self, truth: &Truth, at: f64) -> Anchors {
        let noise = Vec3::new(
            self.rng.gaussian() as f32,
            self.rng.gaussian() as f32,
            self.rng.gaussian() as f32,
        ) * 0.002;
        Anchors {
            hmd: Some(AnchorPose {
                position: (truth.head_position + noise).to_array(),
                orientation_xyzw: truth.head_rotation.to_array(),
                received_at_secs: at,
                valid: true,
                linear_velocity: None,
                angular_velocity: None,
            }),
            ..Default::default()
        }
    }

    fn ingest(core: &mut TrackingCore, role: Role, q: Quat, at: f64) {
        core.ingest(SensorSample {
            id: sensor_id(role),
            orientation_xyzw: q.to_array(),
            received_at_secs: at,
            acceleration_mps2: None,
            provenance: SensorProvenance::Measured,
        })
        .unwrap();
    }

    /// Advances to `until`; `each` sees every frame with its truth.
    fn run(
        &mut self,
        core: &mut TrackingCore,
        until: f64,
        mut each: impl FnMut(&mut TrackingCore, &(Truth, [Quat; 4]), &TrackingFrame),
    ) {
        while self.now() + 1.0e-9 < until {
            self.tick += 1;
            let at = self.now();
            let truth = self.script.truth(at);
            for (i, role) in Role::CORE.iter().enumerate() {
                let q = noisy(self.rig.clean(&truth.0, i), &mut self.rng, 0.2);
                Self::ingest(core, *role, q, at);
            }
            for (j, role) in OPT.iter().enumerate() {
                let q = noisy(self.opt.clean(truth.1[j], j), &mut self.opt_rng, 0.2);
                if self.roles.contains(role) && !self.silent.contains(role) {
                    Self::ingest(core, *role, q, at);
                }
            }
            let anchors = self.anchors(&truth.0, at);
            let frame = core.solve(at, &anchors);
            each(core, &truth, &frame);
        }
    }

    fn skip(&mut self, core: &mut TrackingCore, until: f64) {
        self.run(core, until, |_, _, _| {});
    }

    fn last_frame(&mut self, core: &mut TrackingCore, until: f64) -> (TrackingFrame, [Quat; 4]) {
        let mut last = None;
        self.run(core, until, |_, truth, frame| {
            last = Some((frame.clone(), truth.1));
        });
        last.expect("at least one frame")
    }

    fn neutral(&mut self, core: &mut TrackingCore, at: f64) {
        self.skip(core, at);
        let (truth, _) = self.script.truth(at);
        let anchors = self.anchors(&truth, at);
        core.calibrate_neutral(at, &anchors, false).unwrap();
    }
}

fn target(frame: &TrackingFrame, role: TargetRole) -> Option<&TargetPose> {
    frame.targets.iter().find(|t| t.role == role)
}

fn joint(frame: &TrackingFrame, role: JointRole) -> Vec3 {
    Vec3::from_array(
        frame
            .joints
            .iter()
            .find(|j| j.joint == role)
            .unwrap()
            .position,
    )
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

fn forward_offset(core: &TrackingCore) -> f32 {
    let forward = Vec3::from_array(core.calibration_forward().unwrap());
    (-forward.x).atan2(-forward.z) - HEADING
}

fn assert_finite(frame: &TrackingFrame) {
    for t in &frame.targets {
        assert!(
            t.position
                .iter()
                .chain(&t.orientation_xyzw)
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
}

/// Check pose after calibration: left knee lifted with the foot hanging 45° toes-down, left
/// arm raised 70° forward, right arm 30° forward, right foot flat.
const CHECK_TILTS: [f32; 4] = [45.0, 0.0, -70.0, -30.0];
const CHECK_CORE: [f32; 6] = [0.0, 0.0, -50.0, 0.0, 15.0, 0.0];
/// Movement calibration phases (headset bow for the fused reference, knee lifts with hanging
/// feet, forward arm raises). The returned time is the end of the calibration movement.
fn live_prefix(head_yaw_degrees: f32) -> (Script, f64) {
    let script = Script::new(head_yaw_degrees)
        .then(stand(1.5), Extra::Rest)
        .then(
            Phase {
                movement: Movement::Bow {
                    chest_degrees: 42.0,
                    pelvis_degrees: 22.0,
                    hips_back_m: 0.08,
                    period: 4.0,
                },
                secs: 12.0,
            },
            Extra::Rest,
        )
        .then(march(4), Extra::FeetHang { gain: 2.5 })
        .then(
            stand(8.0),
            Extra::ArmRaise {
                left: 70.0,
                right: 60.0,
                period: 2.0,
            },
        )
        .then(stand(1.0), Extra::Rest);
    (script, 1.5 + 12.0 + 6.4 + 8.0 + 1.0)
}

/// Neutral, movement calibration and finish; returns the core at the end of the movement.
fn calibrate_live(core: &mut TrackingCore, feeder: &mut Feeder, calibration_end: f64) {
    feeder.neutral(core, NEUTRAL_AT);
    core.begin_motion_calibration(NEUTRAL_AT).unwrap();
    feeder.run(core, calibration_end, |_, _, frame| {
        // Nothing optional is certified while the session runs.
        assert!(target(frame, TargetRole::LeftElbow).is_none());
        let foot = target(frame, TargetRole::LeftFoot).unwrap();
        assert_eq!(foot.orientation_source, Evidence::Inferred);
        assert_finite(frame);
    });
    let status = core.motion_calibration_status().unwrap();
    assert!(status.ready, "{:?}", status.blockers);
    core.finish_motion_calibration(feeder.now()).unwrap();
    assert!(core.direction_calibrated());
}

/// Elbow and foot targets in `frame` versus the true check pose, under a published offset.
fn check_optional_targets(
    core: &TrackingCore,
    frame: &TrackingFrame,
    extra: [Quat; 4],
    offset: f32,
) {
    assert_finite(frame);
    let rotate = Quat::from_rotation_y(offset);
    // The calibrated body faces `HEADING + offset` in standing space (offset = the committed
    // reference's error, the same for every segment).
    let body_forward = Quat::from_rotation_y(HEADING + offset) * Vec3::NEG_Z;
    let body_right = Quat::from_rotation_y(HEADING + offset) * Vec3::X;
    let length = core.config().anthropometrics.upper_arm_length_m;
    for (j, elbow_role, shoulder, raise) in [
        (
            LEFT_ARM,
            TargetRole::LeftElbow,
            JointRole::LeftShoulder,
            70.0_f32,
        ),
        (
            RIGHT_ARM,
            TargetRole::RightElbow,
            JointRole::RightShoulder,
            30.0,
        ),
    ] {
        let elbow = target(frame, elbow_role).expect("certified arm publishes an elbow");
        assert!(elbow.valid, "{elbow:?}");
        assert_eq!(elbow.orientation_source, Evidence::MeasuredOrientation);
        let arm = Vec3::from_array(elbow.position) - joint(frame, shoulder);
        let expected = -(rotate * extra[j] * Vec3::Y) * length;
        let error = arm.angle_between(expected).to_degrees();
        let forward = arm.dot(body_forward);
        println!(
            "{elbow_role:?}: {error:.2}° from truth, {forward:.3} m forward, {:.3} m sideways",
            arm.dot(body_right)
        );
        assert!(error < 2.5, "{elbow_role:?} {error}°");
        // Forward of the shoulder (body forward), not backward or sideways.
        assert!(
            forward > 0.9 * length * raise.to_radians().sin(),
            "{forward}"
        );
        assert!(arm.dot(body_right).abs() < 0.1 * length);
        assert!(
            angle_degrees(segment_rotation(frame, OPT[j]), rotate * extra[j]) < 2.5,
            "{:?}",
            OPT[j]
        );
    }
    for (j, role) in [
        (LEFT_FOOT, TargetRole::LeftFoot),
        (RIGHT_FOOT, TargetRole::RightFoot),
    ] {
        let foot = target(frame, role).unwrap();
        assert!(foot.valid);
        assert_eq!(foot.orientation_source, Evidence::MeasuredOrientation);
        let published = Quat::from_array(foot.orientation_xyzw);
        let error = angle_degrees(published, rotate * extra[j]);
        assert!(error < 2.5, "{role:?} {error}°");
        // Plantarflexion is pitch about the body's lateral axis: toes down, not sideways.
        let toe = Quat::from_rotation_y(-(HEADING + offset)) * published * Vec3::NEG_Z;
        let pitch = CHECK_TILTS[j].to_radians();
        assert!((toe.y + pitch.sin()).abs() < 0.05, "{role:?} toe {toe}");
        assert!(toe.x.abs() < 0.05, "{role:?} toe {toe}");
    }
}

#[test]
fn ten_trackers_publish_certified_elbows_and_measured_feet_after_movement_calibration() {
    let (prefix, calibration_end) = live_prefix(20.0);
    let script = prefix
        .then(hold(CHECK_CORE, 3.0), Extra::Hold { tilts: CHECK_TILTS })
        .then(stand(3.0), Extra::Rest);
    let mut core = core_for(&ten_roles());
    let mut feeder = Feeder::new(&script, ten_roles(), 21);
    calibrate_live(&mut core, &mut feeder, calibration_end);
    let offset = forward_offset(&core);
    println!("committed forward offset {:.2}°", offset.to_degrees());
    let profile = core.export_profile();
    for role in OPT {
        assert!(
            profile.direction_calibrated_roles.contains(&role),
            "{role:?}"
        );
    }
    // Optional segments follow the truth through the whole check movement.
    let rotate = Quat::from_rotation_y(offset);
    let mut max_error = 0.0_f32;
    let mut last = None;
    // (Stop inside the held check pose, before the next phase starts.)
    feeder.run(&mut core, calibration_end + 2.9, |_, truth, frame| {
        for (j, role) in OPT.iter().enumerate() {
            max_error = max_error.max(angle_degrees(
                segment_rotation(frame, *role),
                rotate * truth.1[j],
            ));
        }
        last = Some((frame.clone(), truth.1));
    });
    assert!(max_error < 2.5, "{max_error}");
    let (frame, extra) = last.unwrap();
    check_optional_targets(&core, &frame, extra, offset);

    // Six-sensor setup with the same core input: no elbows, inferred feet, same core solve.
    let mut six = core_for(&Role::CORE);
    let mut six_feeder = Feeder::new(&script, Role::CORE.to_vec(), 21);
    calibrate_live(&mut six, &mut six_feeder, calibration_end);
    let (six_frame, _) = six_feeder.last_frame(&mut six, calibration_end + 2.9);
    assert!(target(&six_frame, TargetRole::LeftElbow).is_none());
    assert!(target(&six_frame, TargetRole::RightElbow).is_none());
    for role in [TargetRole::LeftFoot, TargetRole::RightFoot] {
        assert_eq!(
            target(&six_frame, role).unwrap().orientation_source,
            Evidence::Inferred
        );
    }
    assert_eq!(six.calibration_forward(), core.calibration_forward());
    let six_profile = six.export_profile();
    for entry in &six_profile.mounting {
        let ten = profile
            .mounting
            .iter()
            .find(|m| m.role == entry.role)
            .unwrap();
        assert_eq!(
            ten.sensor_to_bone_xyzw, entry.sensor_to_bone_xyzw,
            "{:?}",
            entry.role
        );
    }
    assert_eq!(
        six_profile
            .direction_calibrated_roles
            .iter()
            .copied()
            .collect::<BTreeSet<_>>(),
        Role::CORE.into_iter().collect::<BTreeSet<_>>()
    );
    for role in Role::CORE {
        assert_eq!(
            segment_rotation(&six_frame, role),
            segment_rotation(&frame, role),
            "{role:?}"
        );
    }
}

#[test]
fn stale_optional_sensors_invalidate_their_targets_and_emit_nothing_nonfinite() {
    let (prefix, calibration_end) = live_prefix(0.0);
    let script = prefix
        .then(hold(CHECK_CORE, 3.0), Extra::Hold { tilts: CHECK_TILTS })
        .then(stand(3.0), Extra::Rest);
    let mut core = core_for(&ten_roles());
    let mut feeder = Feeder::new(&script, ten_roles(), 22);
    calibrate_live(&mut core, &mut feeder, calibration_end);
    feeder.skip(&mut core, calibration_end + 3.0);
    feeder.silent = [Role::LeftUpperArm, Role::LeftFoot].into_iter().collect();
    let stale_after = core.config().stale_after_secs;
    let (frame, _) = feeder.last_frame(&mut core, calibration_end + 3.0 + stale_after + 0.2);
    assert_finite(&frame);
    let left_elbow = target(&frame, TargetRole::LeftElbow).expect("still certified");
    assert!(
        !left_elbow.valid && left_elbow.confidence == 0.0,
        "{left_elbow:?}"
    );
    let left_foot = target(&frame, TargetRole::LeftFoot).unwrap();
    assert!(
        !left_foot.valid && left_foot.confidence == 0.0,
        "{left_foot:?}"
    );
    assert!(target(&frame, TargetRole::RightElbow).unwrap().valid);
    assert!(target(&frame, TargetRole::RightFoot).unwrap().valid);
    assert!(target(&frame, TargetRole::LeftKnee).unwrap().valid);
    // Fresh samples make them valid again.
    feeder.silent.clear();
    let (frame, _) = feeder.last_frame(&mut core, feeder.now() + 0.1);
    assert!(target(&frame, TargetRole::LeftElbow).unwrap().valid);
    assert!(target(&frame, TargetRole::LeftFoot).unwrap().valid);
}

/// After a movement calibration certified feet and arms: a new neutral, then a second
/// movement calibration in which feet and arms do not move. Their certification is kept (the
/// physical mount from the first session) and they must stay in the same forward frame as the
/// re-solved core.
#[test]
fn a_recalibration_without_optional_evidence_keeps_them_consistent_with_the_core() {
    let (prefix, calibration_end) = live_prefix(20.0);
    let neutral2 = calibration_end + 2.5;
    let second_end = calibration_end + 3.0 + 1.5 + 12.0 + 6.4 + 1.0;
    let script = prefix
        .then(stand(3.0), Extra::Rest)
        .then(stand(1.5), Extra::Rest)
        .then(
            Phase {
                movement: Movement::Bow {
                    chest_degrees: 42.0,
                    pelvis_degrees: 22.0,
                    hips_back_m: 0.08,
                    period: 4.0,
                },
                secs: 12.0,
            },
            Extra::Rest,
        )
        .then(march(4), Extra::Rest)
        .then(stand(1.0), Extra::Rest)
        .then(hold(CHECK_CORE, 3.0), Extra::Hold { tilts: CHECK_TILTS });
    let mut core = core_for(&ten_roles());
    let mut feeder = Feeder::new(&script, ten_roles(), 23);
    calibrate_live(&mut core, &mut feeder, calibration_end);
    let first_offset = forward_offset(&core);
    feeder.neutral(&mut core, neutral2);
    assert!(
        core.direction_calibrated(),
        "the core mount survives the neutral"
    );
    core.begin_motion_calibration(neutral2).unwrap();
    feeder.skip(&mut core, second_end);
    let status = core.motion_calibration_status().unwrap();
    assert!(status.ready, "{:?}", status.blockers);
    assert!(status.optional_segments.iter().all(|s| !s.ready));
    core.finish_motion_calibration(feeder.now()).unwrap();
    let offset = forward_offset(&core);
    println!(
        "first offset {:.2}°, second {:.2}°",
        first_offset.to_degrees(),
        offset.to_degrees()
    );
    let profile = core.export_profile();
    for role in OPT {
        assert!(
            profile.direction_calibrated_roles.contains(&role),
            "{role:?} keeps its certification"
        );
    }
    let (frame, extra) = feeder.last_frame(&mut core, script.duration());
    let rotate = Quat::from_rotation_y(offset);
    for (i, role) in Role::CORE.iter().enumerate() {
        let (truth, _) = script.truth(feeder.now());
        let error = angle_degrees(segment_rotation(&frame, *role), rotate * truth.bones[i]);
        assert!(error < 2.5, "{role:?} {error}°");
    }
    check_optional_targets(&core, &frame, extra, offset);
}

/// A second neutral plus the held skiing pose (core-only solve) after a movement calibration
/// that certified feet and arms: they keep their physical mount and are re-headed by the new
/// neutral, which is also the skiing pose's reference, so they stay consistent with the core.
#[test]
fn a_skiing_pose_recalibration_keeps_movement_certified_optional_roles() {
    let (prefix, calibration_end) = live_prefix(20.0);
    let neutral2 = calibration_end + 2.5;
    let script = prefix
        .then(stand(3.0), Extra::Rest)
        .then(hold(SKI_TILTS, 3.0), Extra::Rest)
        .then(hold(CHECK_CORE, 3.0), Extra::Hold { tilts: CHECK_TILTS });
    let mut core = core_for(&ten_roles());
    let mut feeder = Feeder::new(&script, ten_roles(), 24);
    calibrate_live(&mut core, &mut feeder, calibration_end);
    feeder.neutral(&mut core, neutral2);
    feeder.skip(&mut core, calibration_end + 5.9);
    core.calibrate_forward(feeder.now()).unwrap();
    let offset = forward_offset(&core);
    // The skiing pose uses the neutral headset yaw, 20° off the torso here.
    assert!(
        (offset.to_degrees() - 20.0).abs() < 1.0,
        "{}",
        offset.to_degrees()
    );
    let profile = core.export_profile();
    for role in OPT {
        assert!(
            profile.direction_calibrated_roles.contains(&role),
            "{role:?}"
        );
    }
    let (frame, extra) = feeder.last_frame(&mut core, script.duration());
    check_optional_targets(&core, &frame, extra, offset);
}
