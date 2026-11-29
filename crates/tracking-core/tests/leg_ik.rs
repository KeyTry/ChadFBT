//! Synthetic regressions for contact-consistent leg IK. They check that the
//! implementation follows the model in docs/research/stance-anchored-estimator.md
//! section 4; they are not accuracy results on a worn body.

use glam::{Quat, Vec3};
use tracking_core::leg_ik::{LegIkConfig, LegIkInput, LegIkOutput, LegIkSolver, LegIkStatus};

/// Robust rotation angle between two quaternions (no acos domain issues).
trait AngleTo {
    fn angle_to(self, other: Quat) -> f32;
}

impl AngleTo for Quat {
    fn angle_to(self, other: Quat) -> f32 {
        let d = (self * other.inverse()).normalize();
        2.0 * glam::Vec3::new(d.x, d.y, d.z).length().atan2(d.w.abs())
    }
}
const NECK_TO_CHEST: f32 = 0.25;
const CHEST_TO_HIP: f32 = 0.30;
const HIP_WIDTH: f32 = 0.26;
const THIGH: f32 = 0.45;
const CALF: f32 = 0.43;
const ANKLE_TO_SOLE: f32 = 0.08;
const DT: f64 = 0.01;
/// Largest knee offset from the hip-ankle line that still counts as a straight
/// leg. Not zero: the offset is `sqrt(thigh² − along²)`, so f32 rounding of a
/// reach near full extension can show up as tens of micrometres.
const STRAIGHT_KNEE_TOLERANCE_M: f32 = 1.0e-4;

#[derive(Clone, Copy)]
struct Pose {
    hip: Vec3,
    hip_rotation: Quat,
    thighs: [Quat; 2],
    calves: [Quat; 2],
}

impl Pose {
    /// Slightly bent standing pose; thigh `Rx(+a)` puts the knee forward (-Z),
    /// calf `Rx(-a)` puts the ankle back under it.
    fn standing(bend: f32) -> Self {
        Self {
            // Feet on the floor: planted anchors near the floor rest on it.
            hip: Vec3::new(0.1, ANKLE_TO_SOLE + (THIGH + CALF) * bend.cos(), -0.3),
            hip_rotation: Quat::IDENTITY,
            thighs: [Quat::from_rotation_x(bend); 2],
            calves: [Quat::from_rotation_x(-bend); 2],
        }
    }

    fn input(&self, at_secs: f64, planted: [bool; 2]) -> LegIkInput {
        let chest = self.hip + self.hip_rotation * Vec3::Y * CHEST_TO_HIP;
        let neck = chest + self.hip_rotation * Vec3::Y * NECK_TO_CHEST;
        let side = [-1.0_f32, 1.0];
        let hip_joints =
            [0, 1].map(|s| self.hip + self.hip_rotation * Vec3::X * (side[s] * HIP_WIDTH * 0.5));
        let knees = [0, 1].map(|s| hip_joints[s] - self.thighs[s] * Vec3::Y * THIGH);
        let ankles = [0, 1].map(|s| knees[s] - self.calves[s] * Vec3::Y * CALF);
        LegIkInput {
            at_secs,
            neck,
            chest,
            hip: self.hip,
            hip_joints,
            knees,
            ankles,
            chest_rotation: self.hip_rotation,
            spine_rotation: self.hip_rotation,
            hip_rotation: self.hip_rotation,
            thigh_rotations: self.thighs,
            calf_rotations: self.calves,
            measured_foot_rotations: [None; 2],
            planted,
            pinned: planted,
            neck_to_chest_m: NECK_TO_CHEST,
            chest_to_hip_m: CHEST_TO_HIP,
            hip_width_m: HIP_WIDTH,
            thigh_m: THIGH,
            calf_m: CALF,
            ankle_to_sole_m: ANKLE_TO_SOLE,
            enabled: true,
        }
    }
}

/// Rigidly translate the whole FK skeleton (simulated upstream model error).
fn shifted(mut input: LegIkInput, delta: Vec3) -> LegIkInput {
    input.neck += delta;
    input.chest += delta;
    input.hip += delta;
    for s in 0..2 {
        input.hip_joints[s] += delta;
        input.knees[s] += delta;
        input.ankles[s] += delta;
    }
    input
}

fn assert_bone_lengths(out: &LegIkOutput, s: usize) {
    let thigh = (out.knees[s] - out.hip_joints[s]).length();
    let calf = (out.ankles[s] - out.knees[s]).length();
    assert!((thigh - THIGH).abs() < 2.0e-5, "thigh {thigh}");
    assert!((calf - CALF).abs() < 2.0e-5, "calf {calf}");
}

fn assert_finite(out: &LegIkOutput) {
    for p in [out.chest, out.hip]
        .into_iter()
        .chain(out.hip_joints)
        .chain(out.knees)
        .chain(out.ankles)
    {
        assert!(p.is_finite());
    }
    for q in out.foot_rotations {
        assert!(q.is_finite() && (q.length() - 1.0).abs() < 1.0e-4);
    }
    assert!(out.root_correction.iter().all(|v| v.is_finite()));
    assert!(out.lock_error_m.iter().all(|v| v.is_finite()));
}

fn perpendicular(v: Vec3, along: Vec3) -> Vec3 {
    let unit = along.normalize();
    v - unit * v.dot(unit)
}

fn bits(out: &LegIkOutput) -> Vec<u32> {
    [out.chest, out.hip]
        .into_iter()
        .chain(out.hip_joints)
        .chain(out.knees)
        .chain(out.ankles)
        .flat_map(|p| p.to_array().map(f32::to_bits))
        .collect()
}

fn input_bits(input: &LegIkInput) -> Vec<u32> {
    [input.chest, input.hip]
        .into_iter()
        .chain(input.hip_joints)
        .chain(input.knees)
        .chain(input.ankles)
        .flat_map(|p| p.to_array().map(f32::to_bits))
        .collect()
}

#[test]
fn planted_feet_stay_put_while_fk_wobbles_two_centimeters() {
    let pose = Pose::standing(0.15);
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    let first = solver.solve(&pose.input(0.0, [true; 2]));
    let anchors = first.ankles;
    let mut max_slip = 0.0_f32;
    let mut max_root = 0.0_f32;
    for k in 1..=300 {
        let t = k as f64 * DT;
        let wobble = Vec3::new(
            0.02 * (std::f32::consts::TAU * 2.0 * t as f32).sin(),
            0.0,
            0.0,
        );
        let input = shifted(pose.input(t, [true; 2]), wobble);
        let out = solver.solve(&input);
        assert_eq!(out.status, LegIkStatus::Active);
        for s in 0..2 {
            assert!(out.foot_locked[s]);
            assert!(!out.release_requests[s]);
            max_slip = max_slip.max((out.ankles[s] - anchors[s]).length());
            assert_bone_lengths(&out, s);
        }
        let root = Vec3::from_array(out.root_correction);
        max_root = max_root.max(root.length());
        assert!((out.hip - (input.hip + root)).length() < 1.0e-6);
        // Neck does not move; the chest takes the proportional share.
        let chest_share = NECK_TO_CHEST / (NECK_TO_CHEST + CHEST_TO_HIP);
        assert!((out.chest - (input.chest + root * chest_share)).length() < 1.0e-6);
    }
    assert!(
        max_slip < 1.0e-3,
        "published planted ankle moved {max_slip} m"
    );
    assert!(
        max_root > 0.005,
        "pelvis took part of the residual: {max_root}"
    );
}

/// Translate everything below the neck (chest, pelvis, hip joints, knees,
/// ankles) by `delta` with unchanged rotations: a torso-chain error, which the
/// measured legs do not see.
fn below_neck_shifted(mut input: LegIkInput, delta: Vec3) -> LegIkInput {
    let neck = input.neck;
    input = shifted(input, delta);
    input.neck = neck;
    input
}

#[test]
fn a_torso_chain_oscillation_under_planted_feet_leaves_pelvis_and_legs_in_place() {
    // Both feet planted on a standing pose, then the FK input below the neck
    // oscillates rigidly by 3 cm at 3 Hz (x) and 2 cm at 5 Hz (z) with the leg
    // rotations unchanged. The legs' own geometry says nothing moved: the
    // published pelvis, hip joints, knees and ankles must stay where they were
    // planted on every frame, including the first frame of the disturbance.
    // The creep deadzone is widened so that this isolates the root correction:
    // creep of an anchor toward FK beyond the deadzone is a separate,
    // intended mechanism (tested elsewhere) that would move the anchors.
    let pose = Pose::standing(0.15);
    let mut solver = LegIkSolver::new(LegIkConfig {
        anchor_deadzone_m: 0.05,
        ..Default::default()
    });
    let first = solver.solve(&pose.input(0.0, [true; 2]));
    let mut worst = 0.0_f32;
    let mut largest_root = 0.0_f32;
    for k in 1..=200 {
        let t = (k - 1) as f32 * DT as f32;
        let delta = Vec3::new(
            0.03 * (std::f32::consts::TAU * 3.0 * t + 0.4).sin(),
            0.0,
            0.02 * (std::f32::consts::TAU * 5.0 * t + 1.1).sin(),
        );
        let input = below_neck_shifted(pose.input(k as f64 * DT, [true; 2]), delta);
        let out = solver.solve(&input);
        assert_eq!(out.status, LegIkStatus::Active);
        assert_finite(&out);
        assert!(!out.root_limited);
        let pairs = [(out.hip, first.hip)]
            .into_iter()
            .chain((0..2).flat_map(|s| {
                [
                    (out.hip_joints[s], first.hip_joints[s]),
                    (out.knees[s], first.knees[s]),
                    (out.ankles[s], first.ankles[s]),
                ]
            }));
        for (now, planted) in pairs {
            let moved = (now - planted).length();
            worst = worst.max(moved);
            assert!(moved < 1.0e-4, "frame {k}: moved {moved} m under {delta:?}");
        }
        for s in 0..2 {
            assert!(out.foot_locked[s] && !out.release_requests[s]);
            assert_bone_lengths(&out, s);
        }
        largest_root = largest_root.max(Vec3::from_array(out.root_correction).length());
    }
    eprintln!("torso-chain oscillation: published joints moved at most {worst} m");
    assert!(
        largest_root > 0.03,
        "the disturbance was real: {largest_root}"
    );
}

#[test]
fn pelvis_takes_a_common_mode_step_in_the_same_frame() {
    let pose = Pose::standing(0.15);
    let step = Vec3::new(0.02, 0.0, -0.01);
    for gain in [LegIkConfig::default().root_gain, 0.5] {
        let mut solver = LegIkSolver::new(LegIkConfig {
            root_gain: gain,
            ..Default::default()
        });
        solver.solve(&pose.input(0.0, [true; 2]));
        for k in 1..=60 {
            let input = shifted(pose.input(k as f64 * DT, [true; 2]), step);
            let out = solver.solve(&input);
            let root = Vec3::from_array(out.root_correction);
            assert!((out.hip - input.hip - root).length() < 1.0e-6);
            if k == 1 {
                // The anchors are the planted FK ankles, crept 30 µm toward FK
                // in this frame (the step is beyond the 1 cm deadzone): no lag,
                // the configured fraction of the step on its first frame.
                assert!(
                    (root + step * gain).length() < 5.0e-5,
                    "gain {gain}: first frame root {root:?}"
                );
            }
            // The root follows the creeping anchors in the same frame: the
            // creep never enters the transition offset.
            let anchor_error =
                (out.ankles[0] - input.ankles[0] + out.ankles[1] - input.ankles[1]) * 0.5;
            assert!(
                (root - anchor_error * gain).length() < 1.0e-5,
                "gain {gain} frame {k}: root {root:?}, anchor error {anchor_error:?}"
            );
        }
    }
}

#[test]
fn root_target_is_clamped_to_the_single_and_double_support_limits() {
    let pose = Pose::standing(0.15);
    let defaults = LegIkConfig::default();
    assert_eq!(defaults.root_max_m, 0.05);
    assert_eq!(defaults.root_max_double_m, 0.10);
    // Ramp the error slowly so that the anchor set never changes.
    let ramp = |planted: [bool; 2], to: f32| {
        let mut solver = LegIkSolver::new(LegIkConfig::default());
        solver.solve(&pose.input(0.0, planted));
        let mut last = None;
        for k in 1..=80 {
            let shift = (k as f32 / 50.0).min(1.0) * to;
            let input = shifted(
                pose.input(k as f64 * DT, planted),
                Vec3::new(shift, 0.0, 0.0),
            );
            let out = solver.solve(&input);
            for s in 0..2 {
                assert_eq!(out.foot_locked[s], planted[s], "{to} m frame {k}");
                assert!(!out.release_requests[s]);
            }
            last = Some(out);
        }
        last.unwrap()
    };
    // Within the limits: the pelvis takes the whole error, except that it lags
    // the creep of the anchors toward FK (1 cm deadzone) by `root_tau_secs`.
    for planted in [[true, false], [true; 2]] {
        let out = ramp(planted, 0.03);
        assert!(!out.root_limited, "{planted:?}");
        assert!(
            out.lock_error_m[0] < 5.0e-4,
            "{planted:?}: {:?}",
            out.lock_error_m
        );
    }
    // One foot: an 8 cm error is clamped to 5 cm; the foot lock takes the rest
    // (less what the anchor crept toward FK beyond its 1 cm deadzone).
    let single = ramp([true, false], 0.08);
    assert_eq!(single.root_max_m, 0.05);
    assert!(single.root_limited);
    let root = Vec3::from_array(single.root_correction);
    assert!((root.length() - 0.05).abs() < 1.0e-5, "{root:?}");
    assert!(
        (0.02..0.03).contains(&single.lock_error_m[0]),
        "{:?}",
        single.lock_error_m
    );
    // Two feet: a 14 cm error is clamped to 10 cm.
    let double = ramp([true; 2], 0.14);
    assert_eq!(double.root_max_m, 0.10);
    assert!(double.root_limited);
    let root = Vec3::from_array(double.root_correction);
    assert!((root.length() - 0.10).abs() < 1.0e-5, "{root:?}");
    for s in 0..2 {
        assert!(
            (0.02..0.04).contains(&double.lock_error_m[s]),
            "{:?}",
            double.lock_error_m
        );
        assert_bone_lengths(&double, s);
    }
    // Beyond limit plus lock radius (10 + 7 cm) the locks break as before. The
    // breaks are decided before the root target, so the breaking anchors do
    // not move this frame's pelvis: no anchor survives, nothing is clamped and
    // the pelvis stays where it was.
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    solver.solve(&pose.input(0.0, [true; 2]));
    let out = solver.solve(&shifted(
        pose.input(DT, [true; 2]),
        Vec3::new(0.20, 0.0, 0.0),
    ));
    assert!(!out.root_limited);
    assert_eq!(out.root_correction, [0.0; 3]);
    assert_eq!(out.release_requests, [true; 2]);
    assert_eq!(out.foot_locked, [false; 2]);
}

/// Rotate a leg about its hip joint by `angle` about +Z (positive: ankle to +X).
fn splayed(mut pose: Pose, s: usize, angle: f32) -> Pose {
    pose.thighs[s] = Quat::from_rotation_z(angle) * pose.thighs[s];
    pose.calves[s] = Quat::from_rotation_z(angle) * pose.calves[s];
    pose
}

#[test]
fn unplanting_or_planting_one_of_two_feet_never_steps_the_pelvis() {
    // Both feet planted, then the legs splay apart by ±0.01 rad: each FK ankle
    // moves about 9 mm sideways (inside the creep deadzone), in opposite
    // directions, so the two anchors disagree and their mean error is zero.
    // Unplanting the right foot changes the target from that mean to the left
    // foot's error: the pelvis must glide there with `root_tau_secs`, not jump.
    let pose = Pose::standing(0.15);
    let apart = splayed(splayed(pose, 0, 0.01), 1, -0.01);
    let tau = LegIkConfig::default().root_tau_secs;
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    let mut previous = solver.solve(&pose.input(0.0, [true; 2])).hip;
    let mut largest_step = 0.0_f32;
    let mut jump = None;
    let mut out = None;
    for k in 1..=120 {
        let planted = [true, k < 40];
        let input = apart.input(k as f64 * DT, planted);
        let o = solver.solve(&input);
        assert_finite(&o);
        assert!(o.foot_locked[0]);
        let step = (o.hip - previous).length();
        previous = o.hip;
        if k == 1 {
            // The splay moves no pelvis sideways (the mean error stays zero);
            // it lifts both ankles by 0.88 m·(1 − cos 0.01) = 44 µm.
            assert!(step < 5.0e-5, "{step}");
        } else {
            largest_step = largest_step.max(step);
        }
        if k == 40 {
            // The anchor set changed this frame: no step at all yet.
            assert!(step < 1.0e-6, "unplant frame step {step}");
            jump = Some((o.ankles[0] - input.ankles[0]).length());
        }
        out = Some((input, o));
    }
    let jump = jump.unwrap();
    assert!((0.008..0.010).contains(&jump), "{jump}");
    // A first-order decay of the jump moves at most this much per frame.
    let decay_step = jump * (1.0 - (-(DT as f32) / tau).exp());
    eprintln!("unplant: {jump} m target change, largest pelvis step {largest_step} m");
    assert!(largest_step < decay_step + 1.0e-5, "{largest_step}");
    // Converged on the remaining (left) foot's target.
    let (input, o) = out.unwrap();
    let root = Vec3::from_array(o.root_correction);
    let left_target = o.ankles[0] - input.ankles[0];
    assert!(
        (root - left_target).length() < 1.0e-5,
        "{root:?} {left_target:?}"
    );

    // Planting: the left foot planted with an error, then the right plants.
    // The new anchor is captured where the right ankle is shown, so the target
    // does not change and neither does the pelvis.
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    let mut previous = solver.solve(&pose.input(0.0, [true, false])).hip;
    let left_only = splayed(pose, 0, 0.01);
    for k in 1..=60 {
        let o = solver.solve(&left_only.input(k as f64 * DT, [true, k >= 30]));
        let step = (o.hip - previous).length();
        previous = o.hip;
        if k > 1 {
            assert!(step < 1.0e-5, "plant frame {k}: pelvis stepped {step}");
        }
        assert_eq!(o.foot_locked, [true, k >= 30]);
    }
}

#[test]
fn one_sliding_foot_in_double_support_breaks_only_its_own_lock() {
    // Both feet planted; the left FK leg then swings sideways at about 0.5 m/s
    // while still reported planted; the right leg is unchanged. The contact
    // layer is emulated: a foot whose release is requested is unplanted on the
    // next frame. The pair rule must release the left foot alone, when the two
    // anchors disagree by `anchor_pair_break_m`; the pelvis, dragged by half
    // of the left error until then, must glide back without a step, and the
    // stationary right foot must keep its lock throughout.
    let config = LegIkConfig::default();
    let pair = config.anchor_pair_break_m;
    assert_eq!(pair, 0.10);
    let pose = Pose::standing(0.2);
    let mut solver = LegIkSolver::new(config);
    let mut planted = [true; 2];
    let first = solver.solve(&pose.input(0.0, planted));
    let (mut previous, mut anchors) = (first.hip, first.ankles);
    let (mut largest_step, mut largest_drag) = (0.0_f32, 0.0_f32);
    let mut broke = None;
    let mut requests_left = 0;
    let mut last = None;
    for k in 1..=200 {
        let t = k as f64 * DT;
        let swing = ((t.clamp(0.1, 0.6) - 0.1) as f32) * 0.5 / 0.87;
        let input = splayed(pose, 0, swing).input(t, planted);
        let out = solver.solve(&input);
        assert_finite(&out);
        assert!(
            out.foot_locked[1],
            "frame {k}: the stationary foot lost its lock"
        );
        assert!(!out.release_requests[1], "frame {k}");
        let step = (out.hip - previous).length();
        previous = out.hip;
        largest_step = largest_step.max(step);
        let root = Vec3::from_array(out.root_correction).length();
        if broke.is_none() {
            largest_drag = largest_drag.max(root);
        }
        if out.release_requests[0] {
            requests_left += 1;
            if broke.is_none() {
                // Disagreement of the anchors (last frame's published locked
                // ankles, up to one frame of creep) against this frame's FK.
                let e = [0, 1].map(|s| anchors[s] - input.ankles[s]);
                broke = Some(((e[0] - e[1]).length(), root));
            }
            planted[0] = false;
        } else if broke.is_none() {
            anchors = out.ankles;
        }
        last = Some((input, out));
    }
    let (disagreement, at_break) = broke.expect("the sliding foot never broke");
    // The request is raised once: the next frame `planted` is false.
    assert_eq!(requests_left, 1);
    // The FK ankle moves 5 mm per frame: the break falls within a frame of the
    // radius.
    assert!(
        (pair..pair + 0.006).contains(&disagreement),
        "broke at a disagreement of {disagreement} m"
    );
    // Before the break the pelvis took half of the left error.
    assert!(largest_drag < 0.5 * (pair + 0.006), "{largest_drag}");
    assert!(at_break > 0.045, "{at_break}");
    // No step: at most the transition decay plus half the FK slide per frame.
    let bound = at_break * (1.0 - (-(DT as f32) / config.root_tau_secs).exp()) + 0.0026;
    eprintln!(
        "pair break at {disagreement} m disagreement, pelvis dragged {largest_drag} m, largest pelvis step {largest_step} m (bound {bound})"
    );
    assert!(largest_step < bound, "{largest_step} vs {bound}");
    // Converged on the right foot's own target, which is zero: it never moved.
    let (input, out) = last.unwrap();
    let root = Vec3::from_array(out.root_correction);
    assert!(
        (root - (out.ankles[1] - input.ankles[1])).length() < 1.0e-5,
        "{root:?}"
    );
    assert!(root.length() < 1.0e-4, "{root:?}");
}

/// Ankles snapped to a 1/1024 m grid, so that adding a dyadic offset is exact.
fn on_grid(mut input: LegIkInput) -> LegIkInput {
    input.ankles = input.ankles.map(|a| (a * 1024.0).round() / 1024.0);
    input
}

#[test]
fn a_pure_common_mode_error_never_triggers_the_pair_break() {
    // Both anchors see the same error (a torso-chain error): the pair rule
    // never fires, whatever its size below the root limit (10 cm in double
    // support), and the per-foot rule is not reached either.
    let pose = Pose::standing(0.15);
    for direction in [Vec3::X, Vec3::NEG_Z, Vec3::new(0.6, -0.3, 0.74)] {
        let mut solver = LegIkSolver::new(LegIkConfig::default());
        solver.solve(&pose.input(0.0, [true; 2]));
        for k in 1..=150 {
            let size = (k as f32 / 100.0).min(1.0) * 0.095;
            let input = shifted(
                pose.input(k as f64 * DT, [true; 2]),
                direction.normalize() * size,
            );
            let out = solver.solve(&input);
            assert_eq!(out.foot_locked, [true; 2], "{direction:?} frame {k}");
            assert_eq!(out.release_requests, [false; 2], "{direction:?} frame {k}");
        }
    }
    // A single-frame common-mode step of 9.5 cm too.
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    solver.solve(&pose.input(0.0, [true; 2]));
    let out = solver.solve(&shifted(
        pose.input(DT, [true; 2]),
        Vec3::new(0.0, 0.0, 0.095),
    ));
    assert_eq!(out.foot_locked, [true; 2]);
}

#[test]
fn an_exact_tie_in_the_pair_break_releases_both_feet() {
    // The two ankles move 6.25 cm in opposite directions (exactly, on a dyadic
    // grid): equal errors, a disagreement of 12.5 cm beyond the 10 cm radius,
    // and only 6.25 cm left for each foot after root correction (inside the
    // 7 cm lock radius). Which foot is wrong cannot be told, so both go,
    // independently of index order.
    let pose = Pose::standing(0.15);
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    solver.solve(&on_grid(pose.input(0.0, [true; 2])));
    let mut input = on_grid(pose.input(DT, [true; 2]));
    input.ankles[0].x += 0.0625;
    input.ankles[1].x -= 0.0625;
    let out = solver.solve(&input);
    assert_eq!(out.release_requests, [true; 2]);
    assert_eq!(out.foot_locked, [false; 2]);
    assert_finite(&out);
    // One foot slightly farther from the chain: only that one goes.
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    solver.solve(&on_grid(pose.input(0.0, [true; 2])));
    let mut input = on_grid(pose.input(DT, [true; 2]));
    input.ankles[0].x += 0.0625;
    input.ankles[1].x -= 0.0615;
    let out = solver.solve(&input);
    assert_eq!(out.release_requests, [true, false]);
    assert_eq!(out.foot_locked, [false, true]);
}

#[test]
fn sliding_foot_breaks_lock_requests_release_and_returns_to_fk_smoothly() {
    let pose = Pose::standing(0.2);
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    let mut planted = [true, false];
    let mut previous = solver.solve(&pose.input(0.0, planted)).ankles[0];
    let mut released_at = None;
    let mut max_step = 0.0_f32;
    let mut last = None;
    for k in 1..=250 {
        let t = k as f64 * DT;
        // Upstream error: the left FK leg swings sideways, moving the FK ankle
        // at ~0.5 m/s between t = 0.1 s and t = 0.6 s, while the foot is planted.
        let swing = ((t.clamp(0.1, 0.6) - 0.1) as f32) * 0.5 / 0.87;
        let mut swung = pose;
        swung.thighs[0] = Quat::from_rotation_z(swing) * pose.thighs[0];
        swung.calves[0] = Quat::from_rotation_z(swing) * pose.calves[0];
        let input = swung.input(t, planted);
        let out = solver.solve(&input);
        assert_finite(&out);
        assert_bone_lengths(&out, 0);
        let step = (out.ankles[0] - previous).length();
        max_step = max_step.max(step);
        previous = out.ankles[0];
        if out.release_requests[0] && released_at.is_none() {
            released_at = Some(t);
            assert!(out.lock_error_m[0] > 0.07);
            assert!(!out.foot_locked[0]);
            // No jump on the release frame itself. The release offset aims the
            // ankle at its last published position, but the soft full
            // extension maps the hip-target distance to a reach that is not
            // the identity, so the ankle lands a fraction of the frame's change
            // in leg reach away from it. With the root target clamped (5 cm)
            // the whole 5 mm/frame FK slide changes the reach: ~0.12 mm here
            // (it vanishes with a 1 µm softening length; the former 60 % gain
            // left only 40 % of the slide in the leg, under 0.1 mm).
            assert!(step < 5.0e-4, "release frame step {step}");
            // The contact layer honours the request.
            planted[0] = false;
        }
        last = Some((input, out));
    }
    assert!(released_at.is_some(), "lock never broke");
    eprintln!("lock released at {released_at:?} s; largest ankle step {max_step} m/frame");
    // Bound: 0.5 m/s FK slide + decay of the 5 cm transition offset left by the
    // break (tau 60 ms) + 7 cm release-offset decay (tau 100 ms) can add up to
    // ~19 mm in one 10 ms frame.
    assert!(max_step < 0.020, "largest per-frame ankle step {max_step}");
    let (input, out) = last.unwrap();
    assert_eq!(out.ankles, input.ankles);
    assert_eq!(out.root_correction, [0.0; 3]);
}

#[test]
fn knee_recomputation_keeps_bone_lengths_for_varied_poses() {
    let mut seed = 0x1234_5678_u32;
    let mut rand = move || {
        seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (seed >> 8) as f32 / (1 << 24) as f32 * 2.0 - 1.0
    };
    for _ in 0..40 {
        let flex = 0.2 + 0.8 * rand().abs();
        let base = Pose {
            hip: Vec3::new(rand(), 0.95 + 0.05 * rand(), rand()),
            hip_rotation: Quat::from_rotation_y(rand() * 3.0),
            thighs: [0, 1].map(|_| Quat::from_rotation_y(rand()) * Quat::from_rotation_x(flex)),
            calves: [0, 1].map(|_| Quat::from_rotation_x(-flex * 0.8)),
        };
        let mut solver = LegIkSolver::new(LegIkConfig {
            floor_clamp_enabled: false,
            ..Default::default()
        });
        solver.solve(&base.input(0.0, [true; 2]));
        for k in 1..=20 {
            let mut pose = base;
            let wobble = 0.05 * k as f32 / 20.0;
            pose.thighs[0] = Quat::from_rotation_z(wobble * rand()) * pose.thighs[0];
            pose.calves[1] = Quat::from_rotation_x(wobble * rand()) * pose.calves[1];
            let input = pose.input(k as f64 * DT, [true; 2]);
            let out = solver.solve(&input);
            assert_finite(&out);
            for s in 0..2 {
                assert_bone_lengths(&out, s);
                // Hip joints only move with the pelvis.
                let root = Vec3::from_array(out.root_correction);
                assert!((out.hip_joints[s] - input.hip_joints[s] - root).length() < 1.0e-6);
            }
        }
    }
}

#[test]
fn knee_stays_on_measured_bend_side() {
    for bend in [0.5_f32, 0.15] {
        for i in 0..8 {
            let angle = i as f32 * std::f32::consts::TAU / 8.0;
            let pose = Pose::standing(bend);
            let mut solver = LegIkSolver::new(LegIkConfig::default());
            let start = pose.input(0.0, [true; 2]);
            solver.solve(&start);
            let delta = Vec3::new(angle.cos(), 0.3 * angle.sin(), angle.sin()) * 0.05;
            let mut input = start;
            let mut out = None;
            for k in 1..=10 {
                input = shifted(pose.input(k as f64 * DT, [true; 2]), delta);
                out = Some(solver.solve(&input));
            }
            let out = out.unwrap();
            for s in 0..2 {
                assert!(out.foot_locked[s]);
                let fk_bend = perpendicular(
                    input.knees[s] - input.hip_joints[s],
                    input.ankles[s] - input.hip_joints[s],
                );
                let ik_bend = perpendicular(
                    out.knees[s] - out.hip_joints[s],
                    out.ankles[s] - out.hip_joints[s],
                );
                assert!(
                    ik_bend.normalize().dot(fk_bend.normalize()) > 0.9,
                    "bend {bend} dir {i}: {ik_bend:?} vs {fk_bend:?}"
                );
            }
        }
    }
}

#[test]
fn straight_fk_leg_bends_forward_never_backward() {
    let pose = Pose::standing(0.0);
    // (rigid FK shift, whether the locked legs must bend). A shift that moves
    // the hip joint away from or across the anchor only stretches a leg that is
    // already straight; one with a downward part shortens the hip-anchor
    // distance (3 cm down against at most 0.04²/(2·0.88) = 0.9 mm of sideways
    // lengthening) and has to bend the knee, whatever its horizontal direction.
    for (delta, bends) in [
        (Vec3::new(0.0, 0.0, -0.04), false),
        (Vec3::new(0.0, 0.0, 0.04), false),
        (Vec3::new(0.04, 0.0, 0.0), false),
        (Vec3::new(-0.04, 0.0, 0.0), false),
        (Vec3::new(0.0, 0.03, 0.0), false),
        (Vec3::new(0.0, -0.03, 0.0), true),
        (Vec3::new(0.0, -0.03, 0.04), true),
        (Vec3::new(0.0, -0.03, -0.04), true),
        (Vec3::new(0.04, -0.03, 0.0), true),
        (Vec3::new(-0.04, -0.03, 0.0), true),
    ] {
        // With the default root correction the pelvis takes the whole rigid
        // shift in the same frame, so no leg is shortened and none bends. (A
        // downward shift also sinks the anchors toward FK, and the pelvis lags
        // that sink slightly: the legs are asked to stretch, never to shorten.)
        // Without root correction the legs keep the whole shift.
        for root in [true, false] {
            let bends = bends && !root;
            let mut solver = LegIkSolver::new(LegIkConfig {
                root_correction_enabled: root,
                ..Default::default()
            });
            solver.solve(&pose.input(0.0, [true; 2]));
            for k in 1..=10 {
                let out = solver.solve(&shifted(pose.input(k as f64 * DT, [true; 2]), delta));
                for s in 0..2 {
                    assert!(out.foot_locked[s], "{delta:?} frame {k}");
                    assert_bone_lengths(&out, s);
                    let bend = perpendicular(
                        out.knees[s] - out.hip_joints[s],
                        out.ankles[s] - out.hip_joints[s],
                    );
                    straight_or_forward(bends, bend, delta, k);
                }
            }
        }
    }
}

/// A locked leg that must bend bends forward (-Z); otherwise it stays straight.
fn straight_or_forward(bends: bool, bend: Vec3, delta: Vec3, k: usize) {
    if bends {
        // Without root correction the anchor has sunk 3 % of the
        // way after the first frame: about 2.9 cm of shortening is
        // left, a knee offset of sqrt(0.44·0.029) ≈ 11 cm; after 10
        // frames the anchors have sunk 28 % (≈ 2.2 cm left, 10 cm).
        // 3 cm is a loose lower bound for both.
        assert!(
            bend.length() > 0.03,
            "{delta:?} frame {k}: expected a bent knee, got {bend:?}"
        );
        assert!(
            bend.normalize().z < -0.9,
            "knee bent backward for {delta:?}: {bend:?}"
        );
    } else {
        // At full extension there is no bend direction to test,
        // so the leg must really be straight.
        assert!(
            bend.length() < STRAIGHT_KNEE_TOLERANCE_M,
            "{delta:?} frame {k}: a stretched leg bent by {bend:?}"
        );
    }
}

/// Reach a straight leg gives up when asked to shorten by `d`: the solver's
/// soft full extension, a cubic deadband `d³/(d² + s²)` with s = 5 mm.
fn soft_extension(d: f32) -> f32 {
    d * d * d / (d * d + 0.005 * 0.005)
}

#[test]
fn sub_millimetre_vertical_noise_on_a_locked_straight_standing_leg_barely_moves_the_knee() {
    // Standing upright the flexion guard is off (the floor prior owns the
    // leg), so only the soft full extension keeps the knee still. A straight
    // leg asked to shorten by δ shortens by e = δ³/(δ² + s²) (s = 5 mm), and a
    // leg shortened by e has its knee sqrt(L·e) off the line with
    // L = 2·thigh·calf/(thigh + calf) = 0.44 m. The knee offset is therefore
    // sqrt(L·δ³/(δ² + s²)) ≈ δ^1.5·sqrt(L)/s: 0.52 mm for ±0.25 mm of noise,
    // where the bare square root would give sqrt(0.44 m·0.25 mm) = 10 mm.
    // Along the leg the knee rides with the pelvis, at most 2δ from one frame
    // to the next.
    let noise = 0.00025_f32;
    let offset = (2.0 * THIGH * CALF / (THIGH + CALF) * soft_extension(noise)).sqrt();
    assert!((0.00045..0.00058).contains(&offset), "{offset}");
    let bound = offset.hypot(2.0 * noise) + STRAIGHT_KNEE_TOLERANCE_M;
    let pose = Pose::standing(0.0);
    for root in [false, true] {
        let mut solver = LegIkSolver::new(LegIkConfig {
            root_correction_enabled: root,
            ..Default::default()
        });
        let mut previous = solver.solve(&pose.input(0.0, [true; 2])).knees;
        let (mut largest, mut largest_offset) = (0.0_f32, 0.0_f32);
        for k in 1..=200 {
            let sign = if k % 2 == 0 { 1.0 } else { -1.0 };
            let input = shifted(
                pose.input(k as f64 * DT, [true; 2]),
                Vec3::Y * (sign * noise),
            );
            let out = solver.solve(&input);
            for s in 0..2 {
                assert!(out.foot_locked[s]);
                assert_bone_lengths(&out, s);
                let step = (out.knees[s] - previous[s]).length();
                largest = largest.max(step);
                assert!(
                    step < bound,
                    "root {root} frame {k}: 0.25 mm of noise moved the knee {step} m"
                );
                // The part that shows: the knee leaving the leg line.
                let bend = perpendicular(
                    out.knees[s] - out.hip_joints[s],
                    out.ankles[s] - out.hip_joints[s],
                )
                .length();
                largest_offset = largest_offset.max(bend);
                assert!(
                    bend < offset + STRAIGHT_KNEE_TOLERANCE_M,
                    "root {root} frame {k}: knee {bend} m off the leg line"
                );
            }
            previous = out.knees;
        }
        eprintln!(
            "standing leg, root {root}: largest knee step {largest:.6} m (bound {bound:.6}), largest offset {largest_offset:.6} m (model {offset:.6})"
        );
    }
}

#[test]
fn near_full_extension_a_locked_ankle_slides_by_at_most_half_the_soft_extension_length() {
    // The price of the deadband: a straight locked leg whose hip comes d closer
    // to the anchor shortens by d³/(d² + s²) only, so the ankle passes its
    // anchor by d·s²/(d² + s²). That is nearly all of a sub-millimetre d, at
    // most s/2 = 2.5 mm (at d = s = 5 mm), and fades for a real bend.
    let pose = Pose::standing(0.0);
    let config = LegIkConfig {
        root_correction_enabled: false,
        // Keep the anchor where it was planted: below the floor height its
        // height would follow FK by 3 % per frame.
        anchor_vertical_tau_secs: 1.0e6,
        ..Default::default()
    };
    let mut worst = 0.0_f32;
    for millimetres in [0.25_f32, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0] {
        let d = millimetres * 0.001;
        let mut solver = LegIkSolver::new(config);
        let anchors = solver.solve(&pose.input(0.0, [true; 2])).ankles;
        let out = solver.solve(&shifted(pose.input(DT, [true; 2]), Vec3::NEG_Y * d));
        let expected = d - soft_extension(d);
        for s in 0..2 {
            assert!(out.foot_locked[s]);
            assert_bone_lengths(&out, s);
            let slide = anchors[s] - out.ankles[s];
            // Straight down the leg line, never sideways.
            assert!(
                slide.x.abs() < 1.0e-5 && slide.z.abs() < 1.0e-5,
                "{slide:?}"
            );
            assert!(
                (slide.y - expected).abs() < 5.0e-5,
                "{millimetres} mm closer: ankle {} m below its anchor, model {expected}",
                slide.y
            );
            assert!(slide.y < 0.0025 + 5.0e-5, "{millimetres} mm: {}", slide.y);
            worst = worst.max(slide.y);
        }
    }
    assert!(worst > 0.0024, "the sweep includes the worst case: {worst}");
}

#[test]
fn flat_foot_weight_reaches_one_upright_and_stays_zero_kneeling() {
    let mut pose = Pose::standing(0.1);
    let heading = 0.7_f32;
    pose.calves = [Quat::from_rotation_y(heading) * Quat::from_rotation_x(-0.2); 2];
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    let mut weights = Vec::new();
    let mut out = None;
    for k in 0..=12 {
        let o = solver.solve(&pose.input(k as f64 * DT, [true; 2]));
        weights.push(o.flat_weight[0]);
        out = Some(o);
    }
    // Ramp: 0 on the plant frame, ~0.5 after 40 ms, 1 from 80 ms.
    assert_eq!(weights[0], 0.0);
    assert!((weights[4] - 0.5).abs() < 0.01, "{weights:?}");
    assert!(weights[8] > 0.999, "{weights:?}");
    assert_eq!(weights[9], 1.0);
    let out = out.unwrap();
    assert_eq!(out.flat_weight, [1.0, 1.0]);
    let flat = Quat::from_rotation_y(heading);
    assert!(out.foot_rotations[0].angle_to(flat) < 1.0e-3);

    // Kneeling: calf horizontal (90 degrees from vertical).
    let mut kneel = Pose::standing(0.0);
    kneel.hip.y = 0.6;
    kneel.thighs = [Quat::IDENTITY; 2];
    kneel.calves = [Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2); 2];
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    for k in 0..=30 {
        let input = kneel.input(k as f64 * DT, [true; 2]);
        let out = solver.solve(&input);
        assert_eq!(out.flat_weight, [0.0, 0.0]);
        for s in 0..2 {
            assert!(out.foot_rotations[s].angle_to(input.calf_rotations[s]) < 1.0e-5);
        }
    }

    // Halfway through the tilt band (50 degrees) the smoothstep gives 0.5.
    let mut half = Pose::standing(0.0);
    half.calves = [Quat::from_rotation_x(-50.0_f32.to_radians()); 2];
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    let mut out = None;
    for k in 0..=12 {
        out = Some(solver.solve(&half.input(k as f64 * DT, [true; 2])));
    }
    assert!((out.unwrap().flat_weight[0] - 0.5).abs() < 1.0e-3);
}

#[test]
fn measured_foot_rotation_always_wins() {
    let pose = Pose::standing(0.1);
    let measured = Quat::from_rotation_y(-0.4) * Quat::from_rotation_x(0.3);
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    for k in 0..=20 {
        let mut input = pose.input(k as f64 * DT, [true; 2]);
        input.measured_foot_rotations = [
            Some(measured),
            Some(Quat::from_xyzw(f32::NAN, 0.0, 0.0, 1.0)),
        ];
        let out = solver.solve(&input);
        assert!(out.foot_rotations[0].angle_to(measured) < 1.0e-5);
        assert_eq!(out.flat_weight[0], 0.0);
        // An invalid measured rotation is ignored, not trusted.
        assert!(out.foot_rotations[1].is_finite());
    }
}

#[test]
fn the_solver_never_bends_a_knee_for_the_floor() {
    // The floor is handled upstream by `SupportFloor`, which raises the whole
    // lower body (tests/support_floor.rs). The ankle-only clamp that used to bend
    // the knees instead of moving the body is gone: below-floor FK input with
    // nothing planted passes through unchanged.
    let mut pose = Pose::standing(0.3);
    pose.hip.y = 0.88; // FK ankles end up below ankle_to_sole - 1 cm.
    let input = pose.input(0.0, [false; 2]);
    assert!(input.ankles[0].y < ANKLE_TO_SOLE - 0.01);
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    let out = solver.solve(&input);
    assert_eq!(bits(&out), input_bits(&input));
    for s in 0..2 {
        assert_bone_lengths(&out, s);
    }
}

#[test]
fn a_flexed_torso_widens_the_lock_break_and_root_limits() {
    // 2 cm of FK wobble always locks; a 20 cm shift of both feet' errors breaks
    // the locks with an upright torso (10 cm double-support limit plus a 7 cm
    // radius) but not with a 70 degree bow, whose torso slack 0.3·(0.25·sin 70°
    // + 0.30·sin 70°) ≈ 15.5 cm widens both.
    let run = |torso_pitch: f32| {
        let pose = Pose::standing(0.2);
        let mut solver = LegIkSolver::new(LegIkConfig::default());
        let bow = Quat::from_rotation_x(-torso_pitch);
        let mut outs = Vec::new();
        for k in 0..=40 {
            let mut input = pose.input(k as f64 * DT, [true; 2]);
            input.chest_rotation = bow;
            input.spine_rotation = bow;
            let shift = if k == 0 {
                Vec3::ZERO
            } else {
                Vec3::new(0.0, 0.0, 0.20)
            };
            outs.push(solver.solve(&shifted(input, shift)));
        }
        // The first shifted frame and the last.
        (outs[1], outs[40])
    };
    let (first, upright) = run(0.0);
    assert!((first.lock_break_m - 0.07).abs() < 1.0e-6);
    // Both locks break on the first shifted frame, before the root target is
    // computed: no anchor survives, so the pelvis does not take the 10 cm
    // the clamped double-support target would have given it.
    assert_eq!(first.release_requests, [true; 2]);
    assert_eq!(first.root_correction, [0.0; 3]);
    assert!(!first.root_limited);
    assert!(!upright.foot_locked[0] && upright.release_requests[0]);
    // No anchor is left, so the single-foot limit is reported.
    assert!((upright.root_max_m - 0.05).abs() < 1.0e-6);
    let (_, bowed) = run(70.0_f32.to_radians());
    let slack = 0.3 * (NECK_TO_CHEST + CHEST_TO_HIP) * 70.0_f32.to_radians().sin();
    assert!((bowed.lock_break_m - (0.07 + slack)).abs() < 1.0e-5);
    assert!((bowed.root_max_m - (0.10 + slack)).abs() < 1.0e-5);
    assert!(!bowed.root_limited);
    assert!(bowed.foot_locked[0] && bowed.foot_locked[1]);
    assert!(!bowed.release_requests[0]);
    // The root took more than the upright 10 cm limit.
    assert!(Vec3::from_array(bowed.root_correction).length() > 0.15);
    for s in 0..2 {
        assert_bone_lengths(&bowed, s);
    }
    // Zero gain restores the fixed limits.
    let pose = Pose::standing(0.2);
    let mut solver = LegIkSolver::new(LegIkConfig {
        torso_slack_gain: 0.0,
        ..Default::default()
    });
    let mut input = pose.input(0.0, [true; 2]);
    input.chest_rotation = Quat::from_rotation_x(-1.2);
    input.spine_rotation = Quat::from_rotation_x(-1.2);
    let out = solver.solve(&input);
    assert_eq!(out.lock_break_m, 0.07);
    assert_eq!(out.root_max_m, 0.10);
}

#[test]
fn disabled_and_settled_unplanted_solver_pass_fk_through_bit_for_bit() {
    let pose = Pose::standing(0.25);
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    for k in 0..30 {
        let mut input = shifted(
            pose.input(k as f64 * DT, [true; 2]),
            Vec3::new(0.0, 0.0, -0.0),
        );
        input.enabled = false;
        input.ankles[0].x = -0.0;
        let out = solver.solve(&input);
        assert_eq!(out.status, LegIkStatus::Disabled);
        assert_eq!(bits(&out), input_bits(&input));
        for s in 0..2 {
            assert!(out.foot_rotations[s].angle_to(input.calf_rotations[s]) < 1.0e-5);
        }
    }

    // Never planted: passthrough from the first frame.
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    let input = pose.input(0.0, [false; 2]);
    assert_eq!(bits(&solver.solve(&input)), input_bits(&input));

    // Plant, accumulate correction and offsets, release: returns to exact FK.
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    let mut t = 0.0;
    for k in 0..50 {
        t = k as f64 * DT;
        let wobble = Vec3::new(0.03 * (k as f32 * 0.2).sin(), 0.0, 0.01);
        solver.solve(&shifted(pose.input(t, [true; 2]), wobble));
    }
    let mut exact_from = None;
    for k in 1..=200 {
        let input = pose.input(t + k as f64 * DT, [false; 2]);
        let out = solver.solve(&input);
        if bits(&out) == input_bits(&input) {
            exact_from.get_or_insert(k);
        } else {
            assert!(
                exact_from.is_none(),
                "passthrough must persist once reached"
            );
        }
    }
    let exact_from = exact_from.expect("never returned to exact FK passthrough");
    assert!(exact_from < 150, "took {exact_from} frames");
}

#[test]
fn invalid_input_holds_output_and_does_not_poison_state() {
    let pose = Pose::standing(0.2);
    let mut clean = LegIkSolver::new(LegIkConfig::default());
    let mut dirty = LegIkSolver::new(LegIkConfig::default());
    let fresh = LegIkSolver::new(LegIkConfig::default()).solve(&{
        let mut i = pose.input(0.0, [true; 2]);
        i.hip.x = f32::NAN;
        i
    });
    assert_eq!(fresh.status, LegIkStatus::Unavailable);
    assert_finite(&fresh);

    for k in 0..80 {
        let t = k as f64 * DT;
        let wobble = Vec3::new(0.02 * (k as f32 * 0.3).sin(), 0.0, 0.0);
        let input = shifted(pose.input(t, [k > 5; 2]), wobble);
        let expected = clean.solve(&input);
        if k % 7 == 3 {
            let mut corrupted = [input; 6];
            corrupted[0].ankles[1].y = f32::NAN;
            corrupted[1].thigh_rotations[0] = Quat::from_xyzw(0.0, f32::INFINITY, 0.0, 1.0);
            corrupted[2].thigh_m = 0.0;
            corrupted[3].at_secs = f64::NAN;
            corrupted[4].calf_rotations[1] = Quat::from_xyzw(0.0, 0.0, 0.0, 0.0);
            corrupted[5].knees[0] = Vec3::splat(f32::NEG_INFINITY);
            for bad in corrupted {
                let held = dirty.solve(&bad);
                assert_eq!(held.status, LegIkStatus::HeldLastOutput);
                assert_finite(&held);
            }
        }
        let out = dirty.solve(&input);
        assert_eq!(bits(&out), bits(&expected), "frame {k}");
        assert_eq!(out.root_correction, expected.root_correction);
    }
}

#[test]
fn time_going_backwards_or_stalling_is_finite_and_does_not_advance_filters() {
    let pose = Pose::standing(0.2);
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    solver.solve(&pose.input(1.0, [true; 2]));
    let shift = Vec3::new(0.03, 0.0, 0.0);
    let a = solver.solve(&shifted(pose.input(1.0, [true; 2]), shift));
    let b = solver.solve(&shifted(pose.input(0.5, [true; 2]), shift));
    // With an unchanged anchor set the correction is the target, which needs
    // no time step; nothing crept (creep needs dt > 0) and nothing decayed.
    for out in [a, b] {
        assert_finite(&out);
        assert!((Vec3::from_array(out.root_correction) + shift).length() < 1.0e-6);
    }
    assert_eq!(a.root_correction, b.root_correction);
    // Unplanting both feet with stalled or backward time leaves the whole
    // correction in the transition offset, which must not decay yet.
    for at in [0.5, 0.5, 0.4] {
        let out = solver.solve(&shifted(pose.input(at, [false; 2]), shift));
        assert_finite(&out);
        assert_eq!(out.root_correction, a.root_correction, "at {at}");
    }
    // Time moves on: one 10 ms step of the 60 ms decay.
    let c = solver.solve(&shifted(pose.input(0.41, [false; 2]), shift));
    let keep = (-0.01_f32 / LegIkConfig::default().root_tau_secs).exp();
    let root = Vec3::from_array(c.root_correction);
    let held = Vec3::from_array(a.root_correction);
    assert!((root - held * keep).length() < 1.0e-6, "{root:?}");
}

#[test]
fn switches_disable_individual_components() {
    let pose = Pose::standing(0.2);
    let delta = Vec3::new(0.03, 0.0, 0.0);
    let run = |config: LegIkConfig| {
        let mut solver = LegIkSolver::new(config);
        solver.solve(&pose.input(0.0, [true; 2]));
        let mut out = None;
        for k in 1..=40 {
            out = Some(solver.solve(&shifted(pose.input(k as f64 * DT, [true; 2]), delta)));
        }
        out.unwrap()
    };
    let no_root = run(LegIkConfig {
        root_correction_enabled: false,
        ..Default::default()
    });
    assert_eq!(no_root.root_correction, [0.0; 3]);
    assert!(no_root.foot_locked[0]);
    let no_lock = run(LegIkConfig {
        foot_lock_enabled: false,
        ..Default::default()
    });
    assert!(!no_lock.foot_locked[0]);
    let root = Vec3::from_array(no_lock.root_correction);
    assert!(root.x < -0.015, "root correction still active: {root:?}");
    assert_bone_lengths(&no_lock, 0);
    let no_flat = run(LegIkConfig {
        flat_foot_enabled: false,
        ..Default::default()
    });
    assert_eq!(no_flat.flat_weight, [0.0; 2]);
}

#[test]
fn diagnostics_serialize() {
    let pose = Pose::standing(0.2);
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    let out = solver.solve(&pose.input(0.0, [true, false]));
    let json = serde_json::to_string(&out.diagnostics()).unwrap();
    assert!(json.contains("\"status\":\"active\""));
    let config: LegIkConfig = serde_json::from_str("{\"root_gain\":0.4}").unwrap();
    assert_eq!(config.root_gain, 0.4);
    assert!(config.foot_lock_enabled);
    // Profiles and recordings from before the double-support limit get its default.
    let config: LegIkConfig = serde_json::from_str("{\"root_max_m\":0.04}").unwrap();
    assert_eq!(config.root_max_m, 0.04);
    assert_eq!(config.root_max_double_m, 0.10);
    // Recorded diagnostics from before `root_limited` still parse.
    let mut value = serde_json::to_value(out.diagnostics()).unwrap();
    assert_eq!(value["root_limited"], serde_json::json!(false));
    value.as_object_mut().unwrap().remove("root_limited");
    let old: tracking_core::leg_ik::LegIkDiagnostics = serde_json::from_value(value).unwrap();
    assert_eq!(old, out.diagnostics());
    let config: LegIkConfig = serde_json::from_str("{\"lock_break_m\":0.06}").unwrap();
    assert_eq!(config.anchor_pair_break_m, 0.10);
    let round_trip: LegIkConfig =
        serde_json::from_str(&serde_json::to_string(&LegIkConfig::default()).unwrap()).unwrap();
    assert_eq!(round_trip, LegIkConfig::default());
    for bad in [f32::NAN, -0.01, f32::INFINITY] {
        let repaired = LegIkConfig {
            anchor_pair_break_m: bad,
            ..Default::default()
        }
        .sanitized();
        assert_eq!(repaired.anchor_pair_break_m, 0.10, "{bad}");
    }
    // The new limit is sanitised like the single-foot one.
    for bad in [f32::NAN, -0.01, f32::INFINITY] {
        let repaired = LegIkConfig {
            root_max_double_m: bad,
            ..Default::default()
        }
        .sanitized();
        assert_eq!(repaired.root_max_double_m, 0.10, "{bad}");
    }
}

#[test]
fn switching_root_correction_off_and_on_while_planted_glides_the_pelvis() {
    // A configuration switch changes the target like an anchor-set change and
    // is absorbed the same way: no pelvis step in either direction.
    let pose = Pose::standing(0.15);
    let shift = Vec3::new(0.03, 0.0, 0.0);
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    solver.solve(&pose.input(0.0, [true; 2]));
    let mut previous = solver.solve(&shifted(pose.input(DT, [true; 2]), shift)).hip;
    let keep = (-(DT as f32) / LegIkConfig::default().root_tau_secs).exp();
    let bound = shift.length() * (1.0 - keep) + 1.0e-4;
    let mut largest = 0.0_f32;
    for k in 2..=100 {
        let enabled = !(20..60).contains(&k);
        if k == 20 || k == 60 {
            solver.set_config(LegIkConfig {
                root_correction_enabled: enabled,
                ..Default::default()
            });
        }
        let input = shifted(pose.input(k as f64 * DT, [true; 2]), shift);
        let out = solver.solve(&input);
        let step = (out.hip - previous).length();
        previous = out.hip;
        largest = largest.max(step);
        assert!(
            step < bound,
            "frame {k}: pelvis stepped {step} (bound {bound})"
        );
        if k == 59 {
            // Off: the correction has decayed away.
            assert!(Vec3::from_array(out.root_correction).length() < 1.0e-4);
        }
        if k == 100 {
            // On again: back on the target, the anchors' mean error (they crept
            // toward FK while the pelvis was not following), up to the lag of
            // that creep.
            let root = Vec3::from_array(out.root_correction);
            let anchor_error =
                (out.ankles[0] - input.ankles[0] + out.ankles[1] - input.ankles[1]) * 0.5;
            assert!(
                (root - anchor_error).length() < 3.0e-4,
                "{root:?} {anchor_error:?}"
            );
            assert!(root.length() > 0.02, "{root:?}");
        }
    }
    assert!(largest > 0.5 * shift.length() * (1.0 - keep), "{largest}");
}

/// Move one leg's FK knee and ankle by `delta` (a one-leg sensor or model error).
fn leg_moved(mut input: LegIkInput, s: usize, delta: Vec3) -> LegIkInput {
    input.knees[s] += delta;
    input.ankles[s] += delta;
    input
}

#[test]
fn a_one_frame_jump_of_one_foot_in_double_support_releases_only_that_foot() {
    // Both feet planted, upright; on one frame the left FK ankle jumps 18 cm
    // sideways (beyond twice the 7 cm lock radius) and then returns. The
    // contact layer is emulated: a requested release unplants the foot on the
    // next frame. Only the left foot may go; the right foot keeps its lock on
    // every frame, and the pelvis must not take half of the jump in that frame.
    let pose = Pose::standing(0.15);
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    let mut planted = [true; 2];
    let mut previous = solver.solve(&pose.input(0.0, planted)).hip;
    let mut largest_step = 0.0_f32;
    for k in 1..=60 {
        let mut input = pose.input(k as f64 * DT, planted);
        if k == 20 {
            input = leg_moved(input, 0, Vec3::new(0.18, 0.0, 0.0));
        }
        let out = solver.solve(&input);
        assert_finite(&out);
        assert!(
            out.foot_locked[1],
            "frame {k}: the stationary foot lost its lock"
        );
        assert!(!out.release_requests[1], "frame {k}");
        if k == 20 {
            assert!(out.release_requests[0] && !out.foot_locked[0]);
        }
        let step = (out.hip - previous).length();
        previous = out.hip;
        largest_step = largest_step.max(step);
        if out.release_requests[0] {
            planted[0] = false;
        }
    }
    eprintln!("one-frame jump: largest pelvis step {largest_step} m");
    assert!(largest_step < 1.0e-4, "the pelvis stepped {largest_step} m");
}

#[test]
fn a_one_frame_jump_of_the_only_planted_foot_breaks_without_moving_the_pelvis() {
    // Single support; the planted FK ankle jumps ~20 cm in one frame, beyond the
    // 5 cm limit plus the 7 cm lock radius. The lock breaks, and the breaking
    // anchor does not set this frame's pelvis (it used to move it by the 5 cm
    // limit).
    let pose = Pose::standing(0.15);
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    let planted = [true, false];
    let before = solver.solve(&pose.input(0.0, planted));
    // The leg swings 0.235 rad sideways about its hip joint: the ankle moves
    // about 20 cm.
    let input = splayed(pose, 0, 0.235).input(DT, planted);
    let moved = (input.ankles[0] - pose.input(0.0, planted).ankles[0]).length();
    assert!(moved > 0.19, "{moved}");
    let out = solver.solve(&input);
    assert!(out.release_requests[0] && !out.foot_locked[0]);
    assert!(
        (out.hip - before.hip).length() < 1.0e-6,
        "{:?}",
        out.hip - before.hip
    );
    assert_eq!(out.root_correction, [0.0; 3]);
    assert!(!out.root_limited);
    // The released foot does not pop: it starts from where it was shown.
    let pop = (out.ankles[0] - before.ankles[0]).length();
    assert!(pop < 5.0e-4, "{pop}");
}

#[test]
fn a_one_frame_common_mode_jump_within_the_double_limit_is_taken_in_that_frame() {
    // Zero lag is not weakened by deciding breaks first: a 9 cm torso-chain
    // jump (both feet, same error, inside the 10 cm double-support limit) is
    // taken by the pelvis in the frame it happens.
    let pose = Pose::standing(0.15);
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    let first = solver.solve(&pose.input(0.0, [true; 2]));
    let jump = Vec3::new(0.0, 0.0, -0.09);
    let input = shifted(pose.input(DT, [true; 2]), jump);
    let out = solver.solve(&input);
    assert_eq!(out.foot_locked, [true; 2]);
    assert_eq!(out.release_requests, [false; 2]);
    assert!(!out.root_limited);
    let root = Vec3::from_array(out.root_correction);
    // The anchors crept 0.2 mm toward FK in that frame (beyond the 1 cm
    // deadzone); the pelvis follows them.
    let anchor_error = (out.ankles[0] - input.ankles[0] + out.ankles[1] - input.ankles[1]) * 0.5;
    assert!(
        (root - anchor_error).length() < 1.0e-5,
        "{root:?} {anchor_error:?}"
    );
    assert!((root + jump).length() < 3.0e-4, "{root:?}");
    assert!((out.hip - first.hip).length() < 3.0e-4);
}

#[test]
fn a_foot_lifting_off_fast_in_double_support_leaves_the_pelvis_to_the_other_foot() {
    // Both feet planted; the right FK ankle starts moving 3 cm per frame while
    // still reported planted for two frames (frames 10 and 11) (the contact layer lags), then
    // `planted` goes false while it keeps moving. While anchored it is half
    // of the target; in the frame it leaves, its motion of that frame must not
    // move the pelvis, which then glides onto the left foot's own target.
    let pose = Pose::standing(0.15);
    let config = LegIkConfig::default();
    let mut solver = LegIkSolver::new(config);
    let mut previous = solver.solve(&pose.input(0.0, [true; 2])).hip;
    let mut largest_after = 0.0_f32;
    let mut held = Vec3::ZERO;
    let mut last = None;
    for k in 1..=80 {
        let moving = k.max(9) - 9;
        let planted = [true, k < 12];
        let input = leg_moved(
            pose.input(k as f64 * DT, planted),
            1,
            Vec3::new(0.03 * moving as f32, 0.0, 0.0),
        );
        let out = solver.solve(&input);
        assert_finite(&out);
        assert!(out.foot_locked[0], "frame {k}");
        assert_eq!(out.release_requests, [false; 2], "frame {k}");
        let step = (out.hip - previous).length();
        previous = out.hip;
        if k == 11 {
            // Anchored: the right foot's 6 cm is half of the target.
            held = Vec3::from_array(out.root_correction);
            assert!((held.x + 0.03).abs() < 1.0e-4, "{held:?}");
        }
        if k == 12 {
            // The frame `planted` goes false: the right ankle moved another
            // 3 cm, the left one not at all, and neither does the pelvis.
            assert!(step < 1.0e-5, "lift-off frame step {step}");
        }
        if k > 12 {
            largest_after = largest_after.max(step);
        }
        last = Some((input, out));
    }
    // Afterwards it glides from the held 3 cm onto the left foot's target.
    let decay = held.length() * (1.0 - (-(DT as f32) / config.root_tau_secs).exp());
    assert!(largest_after < decay + 1.0e-5, "{largest_after} vs {decay}");
    let (input, out) = last.unwrap();
    let root = Vec3::from_array(out.root_correction);
    assert!(
        (root - (out.ankles[0] - input.ankles[0])).length() < 1.0e-5,
        "{root:?}"
    );
}

#[test]
fn changing_the_torso_slack_gain_while_the_target_is_clamped_glides_the_pelvis() {
    // A 70° bow widens the double-support limit to 10 + 15.5 cm. A 26 cm
    // common-mode error is clamped to it; lowering `torso_slack_gain` from 0.3
    // to 0.2 shrinks the limit to about 20.3 cm. The pelvis must glide there,
    // not step by 5 cm.
    let pose = Pose::standing(0.2);
    let bow = Quat::from_rotation_x(-70.0_f32.to_radians());
    let bowed = |k: usize| {
        let mut input = pose.input(k as f64 * DT, [true; 2]);
        input.chest_rotation = bow;
        input.spine_rotation = bow;
        input
    };
    let config = LegIkConfig::default();
    let mut solver = LegIkSolver::new(config);
    solver.solve(&bowed(0));
    let error = Vec3::new(0.0, 0.0, 0.26);
    let mut previous = solver.solve(&shifted(bowed(1), error)).hip;
    let tuned = LegIkConfig {
        torso_slack_gain: 0.2,
        ..config
    };
    let mut largest = 0.0_f32;
    let mut limits = Vec::new();
    for k in 2..=60 {
        if k == 20 {
            solver.set_config(tuned);
        }
        let out = solver.solve(&shifted(bowed(k), error));
        assert_eq!(out.foot_locked, [true; 2], "frame {k}");
        assert!(out.root_limited, "frame {k}");
        let step = (out.hip - previous).length();
        previous = out.hip;
        largest = largest.max(step);
        limits.push(out.root_max_m);
        if k == 20 {
            assert!(step < 1.0e-3, "config change frame step {step}");
        }
    }
    let (before, after) = (limits[0], *limits.last().unwrap());
    assert!(before - after > 0.04, "{before} -> {after}");
    // At most the decay of the 5 cm change per frame, plus anchor creep.
    let decay = (before - after) * (1.0 - (-(DT as f32) / config.root_tau_secs).exp());
    assert!(largest < decay + 1.0e-3, "{largest} vs {decay}");
}

#[test]
fn both_feet_unplanting_during_a_common_mode_jump_keep_the_pelvis_continuous() {
    // Both feet planted; in the frame the contact layer un-plants both, the FK
    // below the neck jumps 5 cm (a headset hiccup, say). The feet's last frame
    // is the only evidence of where the pelvis is: it must not take the jump
    // in that frame, then glide onto FK and end in bit-exact passthrough.
    let pose = Pose::standing(0.15);
    let config = LegIkConfig::default();
    let mut solver = LegIkSolver::new(config);
    let mut previous = solver.solve(&pose.input(0.0, [true; 2])).hip;
    let jump = Vec3::new(0.04, 0.0, -0.03);
    let decay = jump.length() * (1.0 - (-(DT as f32) / config.root_tau_secs).exp());
    let mut exact_from = None;
    for k in 1..=150 {
        let planted = [k < 20; 2];
        let input = if k < 20 {
            pose.input(k as f64 * DT, planted)
        } else {
            below_neck_shifted(pose.input(k as f64 * DT, planted), jump)
        };
        let out = solver.solve(&input);
        assert_finite(&out);
        let step = (out.hip - previous).length();
        previous = out.hip;
        if k == 20 {
            assert!(step < 1.0e-5, "un-plant frame step {step}");
        } else {
            assert!(
                step < decay + 1.0e-5,
                "frame {k}: step {step} (decay {decay})"
            );
        }
        if k <= 20 {
            continue;
        }
        if bits(&out) == input_bits(&input) {
            exact_from.get_or_insert(k);
        } else {
            assert!(
                exact_from.is_none(),
                "passthrough must persist once reached"
            );
        }
    }
    let exact_from = exact_from.expect("never returned to exact FK passthrough");
    assert!(exact_from < 150, "{exact_from}");
}

#[test]
fn the_only_planted_foot_unplanting_while_the_fk_moves_does_not_step_the_pelvis() {
    // Single support; the whole FK drifts steadily 3 mm per frame (a
    // torso-chain error the planted foot absorbs), and the contact layer then
    // un-plants the foot while it keeps drifting.
    let pose = Pose::standing(0.15);
    let config = LegIkConfig::default();
    let mut solver = LegIkSolver::new(config);
    let mut previous = solver.solve(&pose.input(0.0, [true, false])).hip;
    for k in 1..=60 {
        let planted = [k < 15, false];
        let drift = Vec3::new(0.003 * k.min(25) as f32, 0.0, 0.0);
        let out = solver.solve(&shifted(pose.input(k as f64 * DT, planted), drift));
        let step = (out.hip - previous).length();
        previous = out.hip;
        if k < 15 {
            // Locked: the pelvis stays over the foot, apart from following the
            // anchor's creep toward FK once the drift passes the 1 cm deadzone
            // (0.25 % of the excess per frame).
            assert!(step < 1.5e-4, "frame {k}: step {step}");
        }
        if k == 15 {
            // The un-plant frame: continuous through this frame's 3 mm drift.
            assert!(step < 1.0e-5, "un-plant frame step {step}");
        }
        if k < 15 {
            assert!(out.foot_locked[0]);
        }
    }
}

#[test]
fn foot_lock_tolerance_scaling_releases_a_sliding_foot_later_when_larger() {
    // The app's "Foot lock tolerance" scales `lock_break_m` and
    // `anchor_pair_break_m` from their defaults. A foot sliding in double
    // support is released at a disagreement of about the scaled pair radius.
    let defaults = LegIkConfig::default();
    let release = |k: f32| {
        let config = LegIkConfig {
            lock_break_m: defaults.lock_break_m * k,
            anchor_pair_break_m: defaults.anchor_pair_break_m * k,
            ..defaults
        };
        let pose = Pose::standing(0.2);
        let mut solver = LegIkSolver::new(config);
        let first = solver.solve(&pose.input(0.0, [true; 2]));
        let mut anchors = first.ankles;
        for frame in 1..=200 {
            let t = frame as f64 * DT;
            let swing = ((t - 0.1).max(0.0) as f32) * 0.2 / 0.87;
            let input = splayed(pose, 0, swing).input(t, [true; 2]);
            let out = solver.solve(&input);
            assert!(!out.release_requests[1], "{k}: the still foot was released");
            if out.release_requests[0] {
                let e = [0, 1].map(|s| anchors[s] - input.ankles[s]);
                return (e[0] - e[1]).length();
            }
            anchors = out.ankles;
        }
        panic!("{k}: never released");
    };
    let (low, mid, high) = (release(0.5), release(1.0), release(2.0));
    eprintln!("released at {low} / {mid} / {high} m for 0.5× / 1× / 2×");
    for (k, at) in [(0.5, low), (1.0, mid), (2.0, high)] {
        let radius = defaults.anchor_pair_break_m * k;
        assert!((radius..radius + 0.003).contains(&at), "{k}: {at}");
    }
}

// ---------------------------------------------------------------------------
// Anchored (pelvis follows the foot) versus pinned (ankle steered to its
// anchor), 2026-11-17.

fn unpinned(mut input: LegIkInput) -> LegIkInput {
    input.pinned = [false; 2];
    input
}

#[test]
fn anchored_unpinned_feet_keep_pelvis_and_legs_in_place_under_a_torso_chain_oscillation() {
    // As the zero-lag test, but neither foot is pinned: the pelvis still
    // follows the anchored feet through the legs, and the ankles, following the
    // leg model, stay put because the disturbance has no differential between
    // the feet. Without anchors everything follows the head-down chain.
    let pose = Pose::standing(0.15);
    for anchored in [true, false] {
        let mut solver = LegIkSolver::new(LegIkConfig {
            anchor_deadzone_m: 0.05,
            ..Default::default()
        });
        let first = solver.solve(&unpinned(pose.input(0.0, [anchored; 2])));
        let (mut worst, mut largest_hip) = (0.0_f32, 0.0_f32);
        for k in 1..=100 {
            let t = (k - 1) as f32 * DT as f32;
            let delta = Vec3::new(
                0.03 * (std::f32::consts::TAU * 3.0 * t + 0.4).sin(),
                0.0,
                0.02 * (std::f32::consts::TAU * 5.0 * t + 1.1).sin(),
            );
            let input =
                below_neck_shifted(unpinned(pose.input(k as f64 * DT, [anchored; 2])), delta);
            let out = solver.solve(&input);
            assert_finite(&out);
            assert_eq!(out.anchored, [anchored; 2]);
            assert_eq!(out.foot_locked, [false; 2]);
            largest_hip = largest_hip.max((out.hip - first.hip).length());
            let pairs = [(out.hip, first.hip)]
                .into_iter()
                .chain((0..2).flat_map(|s| {
                    [
                        (out.hip_joints[s], first.hip_joints[s]),
                        (out.knees[s], first.knees[s]),
                        (out.ankles[s], first.ankles[s]),
                    ]
                }));
            for (now, then) in pairs {
                worst = worst.max((now - then).length());
            }
        }
        if anchored {
            assert!(worst < 1.0e-4, "anchored, unpinned: moved {worst} m");
        } else {
            assert!(
                largest_hip > 0.03,
                "not anchored: the pelvis follows FK ({largest_hip})"
            );
        }
    }
}

#[test]
fn toggling_the_pin_of_an_anchored_foot_ramps_the_ankle_both_ways() {
    // Both feet anchored, the legs splayed by 0.03 rad each way so each ankle
    // is about 2.6 cm from its anchor after root correction. Un-pinning the
    // left foot and pinning it again moves its published ankle by at most the
    // ramp step per frame; `foot_locked` follows the pin weight and `anchored`
    // stays.
    let pose = Pose::standing(0.15);
    let apart = splayed(splayed(pose, 0, 0.03), 1, -0.03);
    let config = LegIkConfig::default();
    let mut solver = LegIkSolver::new(config);
    solver.solve(&pose.input(0.0, [true; 2]));
    let mut previous: Option<Vec3> = None;
    let mut gap = 0.0_f32;
    let mut largest = 0.0_f32;
    for k in 1..=100 {
        let mut input = apart.input(k as f64 * DT, [true; 2]);
        let pinned_left = !(30..60).contains(&k);
        input.pinned = [pinned_left, true];
        let out = solver.solve(&input);
        assert_finite(&out);
        assert_eq!(out.anchored, [true; 2], "frame {k}");
        assert!(out.foot_locked[1]);
        if k == 29 {
            gap = out.lock_error_m[0];
            assert!(gap > 0.02, "{gap}");
            assert!(out.foot_locked[0]);
        }
        // Off: the weight ramps out over 80 ms (8 frames), then the ankle
        // follows the leg model; on again: it ramps back in.
        if (38..60).contains(&k) {
            assert!(!out.foot_locked[0], "frame {k}");
            let rigid = input.ankles[0] + Vec3::from_array(out.root_correction);
            assert!((out.ankles[0] - rigid).length() < 1.0e-5, "frame {k}");
        }
        if k >= 60 {
            assert!(out.foot_locked[0], "frame {k}");
        }
        if let Some(p) = previous.filter(|_| k >= 30) {
            largest = largest.max((out.ankles[0] - p).length());
        }
        previous = Some(out.ankles[0]);
    }
    let ramp_step = gap * (DT as f32 / config.plant_ramp_secs);
    eprintln!(
        "pin toggle: {gap} m from the anchor, largest ankle step {largest} m (ramp step {ramp_step})"
    );
    assert!(
        largest < ramp_step * 1.1 + 1.0e-4,
        "{largest} vs {ramp_step}"
    );
}

#[test]
fn an_anchored_unpinned_foot_still_breaks_and_requests_its_release() {
    // Single support at solver level (the core never anchors a lone unpinned
    // foot, but the break rules do not depend on the pin): a 20 cm jump beyond
    // limit plus radius breaks the anchor and requests the release.
    let pose = Pose::standing(0.15);
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    let planted = [true, false];
    let before = solver.solve(&unpinned(pose.input(0.0, planted)));
    assert_eq!(before.anchored, [true, false]);
    let input = unpinned(splayed(pose, 0, 0.235).input(DT, planted));
    let out = solver.solve(&input);
    assert!(out.release_requests[0]);
    assert_eq!(out.anchored, [false; 2]);
    assert_eq!(out.root_correction, [0.0; 3]);
    let again = solver.solve(&unpinned(splayed(pose, 0, 0.235).input(2.0 * DT, planted)));
    assert!(
        again.release_requests[0],
        "repeated until planted goes false"
    );
}

#[test]
fn a_step_starting_from_double_support_moves_the_lifting_foot_at_once() {
    // Both feet anchored and pinned; the left FK ankle then accelerates away.
    // The lock gate releases the pin at once while the stance gate keeps the
    // foot anchored for 15 more frames; then it is un-planted. The lifting
    // foot shows about half its motion while anchored (the pelvis is dragged
    // by the other half), and the pelvis glides back onto the stationary foot.
    let pose = Pose::standing(0.15);
    let config = LegIkConfig::default();
    let mut solver = LegIkSolver::new(config);
    let start = solver.solve(&pose.input(0.0, [true; 2]));
    let mut previous_hip = start.hip;
    let (mut largest_drag, mut at_unplant) = (0.0_f32, 0.0_f32);
    let mut largest_after = 0.0_f32;
    let mut last = None;
    for k in 1..=120_i32 {
        let moving = k >= 10;
        let travel = if moving {
            (0.0004 * ((k - 9) * (k - 9)) as f32).min(0.06)
        } else {
            0.0
        };
        let planted = [k < 25, true];
        let mut input = pose.input(k as f64 * DT, planted);
        input.knees[0].z -= travel;
        input.ankles[0].z -= travel;
        input.pinned = [!moving && planted[0], true];
        let out = solver.solve(&input);
        assert_finite(&out);
        assert!(out.foot_locked[1] && !out.release_requests[1], "frame {k}");
        let root = Vec3::from_array(out.root_correction);
        let step = (out.hip - previous_hip).length();
        previous_hip = out.hip;
        if (18..25).contains(&k) {
            // Pin ramped out, still anchored: the foot sits halfway between
            // its anchor and its FK ankle, the pelvis took the other half.
            assert!(out.anchored[0] && !out.foot_locked[0], "frame {k}");
            let shown = (out.ankles[0] - start.ankles[0]).length();
            assert!(
                (shown - travel * 0.5).abs() < 2.0e-3,
                "frame {k}: {shown} vs {travel}"
            );
            largest_drag = largest_drag.max(root.length());
            assert!(root.length() < 0.5 * travel + 1.0e-3, "frame {k}");
        }
        if k == 25 {
            at_unplant = root.length();
            assert!(step < 1.0e-5, "un-plant frame step {step}");
        }
        if k > 25 {
            largest_after = largest_after.max(step);
        }
        last = Some((input, out));
    }
    let decay = at_unplant * (1.0 - (-(DT as f32) / config.root_tau_secs).exp());
    eprintln!(
        "step start: pelvis dragged {largest_drag} m, {at_unplant} m at un-plant, largest step after {largest_after} m"
    );
    assert!(largest_after < decay + 1.0e-5, "{largest_after} vs {decay}");
    let (input, out) = last.unwrap();
    let root = Vec3::from_array(out.root_correction);
    assert!((root - (out.ankles[1] - input.ankles[1])).length() < 1.0e-5);
    assert!(root.length() < 1.0e-4);
}

// ---------------------------------------------------------------------------
// Capture and pin continuity with a release offset (2026-11-17, review).

/// Emulates the reviewer's sequence: both feet planted and pinned; the left
/// FK ankle jumps 12 cm and stays (pair break at 10 cm); the contact layer drops the
/// left foot in both gates for 3 frames; the stance gate then re-plants it
/// (anchored, not pinned) for 16 frames before the lock gate pins it. The
/// right foot stays planted and pinned throughout. Returns the largest
/// per-frame step of the published left ankle, its final distance from the
/// FK ankle moved by the published correction, and the jump.
fn re_anchor_after_a_break(unpinned_frames: usize) -> (f32, f32, f32) {
    let pose = Pose::standing(0.15);
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    let jump = Vec3::new(0.12, 0.0, 0.0);
    let mut previous = solver.solve(&pose.input(0.0, [true; 2])).ankles[0];
    let (mut largest, mut last_gap) = (0.0_f32, 0.0_f32);
    for k in 1..=80 {
        let mut input = pose.input(k as f64 * DT, [true; 2]);
        if k >= 20 {
            input.knees[0] += jump;
            input.ankles[0] += jump;
        }
        let (planted, pinned) = match k {
            0..=20 => (true, true),
            21..=23 => (false, false),
            _ if k < 24 + unpinned_frames => (true, false),
            _ => (true, true),
        };
        input.planted[0] = planted;
        input.pinned[0] = pinned;
        let out = solver.solve(&input);
        assert_finite(&out);
        if k == 20 {
            assert!(out.release_requests[0] && !out.release_requests[1]);
        }
        assert!(out.foot_locked[1], "frame {k}");
        largest = largest.max((out.ankles[0] - previous).length());
        previous = out.ankles[0];
        let rigid = input.ankles[0] + Vec3::from_array(out.root_correction);
        last_gap = (out.ankles[0] - rigid).length();
    }
    (largest, last_gap, jump.length())
}

#[test]
fn re_anchoring_unpinned_after_a_break_never_steps_the_ankle() {
    // Through the break, the release offset's decay, the unpinned re-anchor,
    // the pin ramp-up and settling: the published ankle moves by at most the
    // release decay or the pin ramp per frame (10 % and 12.5 % of the 12 cm
    // offset), never by the remaining offset at once (about 8 cm when the
    // stance gate re-plants it, below the pair radius, so no new pair break
    // hides it), and it ends on the new
    // anchor, where the model has the foot, without the stale offset.
    for unpinned_frames in [16, 3] {
        let (largest, gap, jump) = re_anchor_after_a_break(unpinned_frames);
        eprintln!(
            "re-anchor ({unpinned_frames} unpinned frames): largest ankle step {largest} m, final gap {gap} m"
        );
        assert!(largest < 0.15 * jump, "{unpinned_frames}: step {largest}");
        assert!(
            gap < 1.0e-3,
            "{unpinned_frames}: ends {gap} m off the leg model"
        );
    }
}

#[test]
fn captures_without_an_offset_or_while_pinned_are_unchanged() {
    // (b) Unpinned capture with no release offset: the ankle stays exactly on
    // the leg model. (c) Pinned capture with an offset: it starts fully pinned
    // where the ankle was shown, with no step.
    let pose = Pose::standing(0.15);
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    let input = unpinned(pose.input(0.0, [true; 2]));
    let out = solver.solve(&input);
    assert_eq!(out.anchored, [true; 2]);
    assert_eq!(out.ankles, input.ankles);

    // A released foot with a fresh offset re-plants pinned on the next frame.
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    solver.solve(&pose.input(0.0, [true; 2]));
    let moved = Vec3::new(0.04, 0.0, 0.0);
    let mut input = pose.input(DT, [false, true]);
    input.knees[0] += moved;
    input.ankles[0] += moved;
    let released = solver.solve(&input);
    assert!(!released.anchored[0]);
    let mut input = pose.input(2.0 * DT, [true; 2]);
    input.knees[0] += moved;
    input.ankles[0] += moved;
    let captured = solver.solve(&input);
    assert!(captured.anchored[0] && captured.foot_locked[0]);
    // At most this frame's decay of the release offset, as before.
    let offset = (released.ankles[0] - input.ankles[0]).length();
    let decay = offset * (1.0 - (-(DT as f32) / LegIkConfig::default().release_tau_secs).exp());
    let step = (captured.ankles[0] - released.ankles[0]).length();
    assert!(
        step < decay + 1.0e-4,
        "pinned capture step {step} (decay {decay})"
    );
}

#[test]
fn losing_double_support_after_a_break_drops_the_other_unpinned_anchor_without_a_pelvis_step() {
    // Both feet anchored only through the double-support rule (neither
    // pinned). A pair break releases the left foot; the contact layer then
    // reports neither foot in double support, so the right foot, not pinned,
    // is no longer anchored either. The pelvis stays continuous and glides
    // onto FK.
    let pose = Pose::standing(0.15);
    let config = LegIkConfig::default();
    let mut solver = LegIkSolver::new(config);
    let mut previous = solver.solve(&unpinned(pose.input(0.0, [true; 2]))).hip;
    let mut held = 0.0_f32;
    let mut largest_after = 0.0_f32;
    for k in 1..=60 {
        let planted = if k <= 20 { [true; 2] } else { [false; 2] };
        let mut input = unpinned(pose.input(k as f64 * DT, planted));
        if k >= 20 {
            input.knees[0].x += 0.18;
            input.ankles[0].x += 0.18;
        }
        let out = solver.solve(&input);
        assert_finite(&out);
        let step = (out.hip - previous).length();
        previous = out.hip;
        if k == 20 {
            assert_eq!(out.release_requests, [true, false]);
            assert_eq!(out.anchored, [false, true]);
            assert!(step < 1.0e-5, "break frame step {step}");
        }
        if k == 21 {
            assert_eq!(out.anchored, [false; 2]);
            assert!(step < 1.0e-5, "anchor-loss frame step {step}");
            held = Vec3::from_array(out.root_correction).length();
        }
        if k > 21 {
            largest_after = largest_after.max(step);
        }
    }
    let decay = held * (1.0 - (-(DT as f32) / config.root_tau_secs).exp());
    assert!(largest_after < decay + 1.0e-5, "{largest_after} vs {decay}");
}
