//! Synthetic regression tests for audited correctness fixes, accuracy/drift-prevention
//! upgrades, and edge-case guards in `tracking-core`.
//!
//! All fixtures are purely synthetic; passing shows the implementation follows its
//! mathematical/engineering invariants, not physical accuracy on a worn body.

use glam::{Quat, Vec3};
use tracking_core::chain::{ChainDimensions, ChainPose, lateral_heading, solve_chain};
use tracking_core::contact::{ContactConfig, ContactPhase, ContactTracker};
use tracking_core::heading_shadow::{
    HeadingPairSample, HeadingSegmentSample, HeadingShadowConfig, HeadingShadowStatus,
    RelativeHeadingEstimator,
};
use tracking_core::leg_ik::{LegIkConfig, LegIkInput, LegIkSolver, LegIkStatus};
use tracking_core::motion_calibration::MotionCalibrationConfig;
use tracking_core::optional_heading::OptionalHeadingConfig;
use tracking_core::stance_heading::{StanceHeadingConfig, StanceHeadingFilter, StanceHeadingInput};
use tracking_core::synthetic::{HarnessOptions, Motion, Scenario, run_closed_loop, scenarios};
use tracking_core::*;

const HZ: f64 = 100.0;

fn id(role: Role) -> String {
    format!("audit-{role:?}")
}

fn sample(role: Role, at: f64, q: Quat, accel: Option<[f32; 3]>) -> SensorSample {
    SensorSample {
        id: id(role),
        orientation_xyzw: q.normalize().to_array(),
        received_at_secs: at,
        acceleration_mps2: accel,
        provenance: SensorProvenance::Measured,
    }
}

fn hmd(at: f64, pos: Vec3, rot: Quat) -> AnchorPose {
    AnchorPose {
        position: pos.to_array(),
        orientation_xyzw: rot.normalize().to_array(),
        received_at_secs: at,
        valid: true,
        linear_velocity: None,
        angular_velocity: None,
    }
}

fn anchors_hmd(at: f64, pos: Vec3, rot: Quat) -> Anchors {
    Anchors {
        hmd: Some(hmd(at, pos, rot)),
        ..Default::default()
    }
}

fn calibrated_core(config: TrackingConfig, roles: &[Role]) -> TrackingCore {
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
    let head = Vec3::new(0.0, 1.65, 0.0);
    for tick in 0..=100 {
        let at = tick as f64 / HZ;
        for role in roles {
            core.ingest(sample(*role, at, Quat::IDENTITY, None))
                .unwrap();
        }
        core.solve(at, &anchors_hmd(at, head, Quat::IDENTITY));
    }
    core.calibrate_neutral(1.0, &anchors_hmd(1.0, head, Quat::IDENTITY), false)
        .unwrap();
    for role in roles {
        core.confirm_manual_mount(*role).unwrap();
    }
    assert!(core.direction_calibrated());
    core
}

// -----------------------------------------------------------------------------
// 1. Optional-role re-calibration must not panic or corrupt exported profiles.

#[test]
fn optional_recalibration_drops_missing_optional_from_functional_roles_without_panicking() {
    let roles: Vec<Role> = Role::CORE
        .into_iter()
        .chain([Role::LeftFoot, Role::RightFoot])
        .collect();
    let mut core = calibrated_core(TrackingConfig::default(), &roles);
    assert!(core.has_assignments());
    assert_eq!(core.assignments().len(), roles.len());
    assert_eq!(
        core.assignments().get(&Role::LeftFoot).map(String::as_str),
        Some("audit-LeftFoot")
    );

    // Move LeftFoot rapidly so it fails stability during the second neutral capture,
    // while all 6 core roles and RightFoot stay still.
    let head = Vec3::new(0.0, 1.65, 0.0);
    for tick in 101..=200 {
        let at = tick as f64 / HZ;
        for &role in &roles {
            let q = if role == Role::LeftFoot {
                Quat::from_rotation_x(((tick - 100) as f32 * 0.05).sin() * 0.5)
            } else {
                Quat::IDENTITY
            };
            core.ingest(sample(role, at, q, None)).unwrap();
        }
        core.solve(at, &anchors_hmd(at, head, Quat::IDENTITY));
    }

    // Re-calibrating neutral must succeed without panicking and drop LeftFoot
    // from functional_roles so export -> restore remains valid.
    core.calibrate_neutral(2.0, &anchors_hmd(2.0, head, Quat::IDENTITY), false)
        .unwrap();
    let profile = core.export_profile();
    assert!(!profile.direction_calibrated_roles.contains(&Role::LeftFoot));
    assert!(
        profile
            .direction_calibrated_roles
            .contains(&Role::RightFoot)
    );
    let mut restored = TrackingCore::new(TrackingConfig::default()).unwrap();
    restored
        .restore_profile(profile)
        .expect("exported profile must always restore cleanly");

    // A third neutral capture with LeftFoot still again must also not panic.
    for tick in 201..=300 {
        let at = tick as f64 / HZ;
        for &role in &roles {
            core.ingest(sample(role, at, Quat::IDENTITY, None)).unwrap();
        }
        core.solve(at, &anchors_hmd(at, head, Quat::IDENTITY));
    }
    core.calibrate_neutral(3.0, &anchors_hmd(3.0, head, Quat::IDENTITY), false)
        .unwrap();
}

// -----------------------------------------------------------------------------
// 2. Stuck angular_speed must zero on unusable/held segments and frame gaps.

#[test]
fn stance_filter_zeros_angular_speed_when_segment_becomes_unusable_or_on_gap() {
    let dims = ChainDimensions::default();
    let mut filter = StanceHeadingFilter::new(StanceHeadingConfig::default());
    let head = Vec3::new(0.0, 1.65, 0.0);
    // Spin left calf rapidly (20 rad/s) for 0.2 s so filter's internal angular_speed is high.
    for tick in 0..=20 {
        let at = tick as f64 / HZ;
        let mut rots = [Quat::IDENTITY; 6];
        rots[4] = Quat::from_rotation_x(20.0 * at as f32);
        let chain = solve_chain(
            &dims,
            &ChainPose {
                head_position: head,
                head_rotation: Quat::IDENTITY,
                rotations: rots,
            },
        );
        filter.step(&StanceHeadingInput {
            at_secs: at,
            head_position: head,
            head_rotation: Quat::IDENTITY,
            chain: &chain,
            rotations: rots,
            usable: [true; 6],
            planted: [false; 2],
            angular_speed: [0.0; 6],
        });
    }
    let sigma_before_hold = filter.sigma()[4];

    // Now mark left calf unusable (as during firmware hold) for 20 seconds:
    // internal angular_speed must be zeroed so variance only grows at base process noise,
    // NOT at (kappa * 20 rad/s)^2 (~1800x inflation).
    let rots = [Quat::IDENTITY; 6];
    let chain = solve_chain(
        &dims,
        &ChainPose {
            head_position: head,
            head_rotation: Quat::IDENTITY,
            rotations: rots,
        },
    );
    for tick in 21..=2020 {
        let at = tick as f64 / HZ;
        let mut usable = [true; 6];
        usable[4] = false;
        filter.step(&StanceHeadingInput {
            at_secs: at,
            head_position: head,
            head_rotation: Quat::IDENTITY,
            chain: &chain,
            rotations: rots,
            usable,
            planted: [false; 2],
            angular_speed: [0.0; 6],
        });
    }
    let sigma_after_hold = filter.sigma()[4];
    let growth_deg = sigma_after_hold.to_degrees() - sigma_before_hold.to_degrees();
    // Base process noise over 20 s: (0.1 deg)^2 * 20 = 0.2 deg^2 -> tiny sigma growth.
    // Stuck 20 rad/s would have added (0.015 * 20)^2 * 20 = 1.8 rad^2 (~5900 deg^2, hitting cap 45°!).
    assert!(
        growth_deg < 0.5,
        "angular_speed stayed stuck during hold: before={:.2}° -> after={:.2}° (growth={growth_deg:.2}°)",
        sigma_before_hold.to_degrees(),
        sigma_after_hold.to_degrees()
    );

    // Also verify a frame gap zeros internal angular_speed.
    let mut gap_filter = StanceHeadingFilter::new(StanceHeadingConfig::default());
    for tick in 0..=20 {
        let at = tick as f64 / HZ;
        let mut rots = [Quat::IDENTITY; 6];
        rots[4] = Quat::from_rotation_x(20.0 * at as f32);
        let chain = solve_chain(
            &dims,
            &ChainPose {
                head_position: head,
                head_rotation: Quat::IDENTITY,
                rotations: rots,
            },
        );
        gap_filter.step(&StanceHeadingInput {
            at_secs: at,
            head_position: head,
            head_rotation: Quat::IDENTITY,
            chain: &chain,
            rotations: rots,
            usable: [true; 6],
            planted: [false; 2],
            angular_speed: [0.0; 6],
        });
    }
    // 0.5 s gap (> max_frame_gap_secs = 0.1 s) -> discontinuity resets angular_speed.
    let out = gap_filter.step(&StanceHeadingInput {
        at_secs: 0.70,
        head_position: head,
        head_rotation: Quat::IDENTITY,
        chain: &chain,
        rotations: rots,
        usable: [true; 6],
        planted: [false; 2],
        angular_speed: [0.0; 6],
    });
    assert_eq!(
        out.status,
        tracking_core::stance_heading::StanceHeadingStatus::Discontinuity
    );
    let sigma_post_gap = gap_filter.sigma()[4];
    // Next step 0.05 s later with zero motion: variance grows only by base noise.
    gap_filter.step(&StanceHeadingInput {
        at_secs: 0.75,
        head_position: head,
        head_rotation: Quat::IDENTITY,
        chain: &chain,
        rotations: rots,
        usable: [true; 6],
        planted: [false; 2],
        angular_speed: [0.0; 6],
    });
    let growth = gap_filter.sigma()[4].to_degrees() - sigma_post_gap.to_degrees();
    assert!(growth < 0.05, "post-gap sigma growth too large: {growth}°");
}

// -----------------------------------------------------------------------------
// 3. Clamp covariance preservation & recovery headroom + undo round-trip.

#[test]
fn stance_clamp_preserves_diagonal_covariance_on_saturated_state() {
    let config = StanceHeadingConfig {
        max_leg_correction_degrees: 5.0,
        initial_sigma_degrees: 10.0,
        enable_displacement: false,
        enable_knee_prior: false,
        enable_pelvis_prior: false,
        enable_chest_prior: false,
        enable_ankle_prior: true,
        ..StanceHeadingConfig::default()
    };
    let mut filter = StanceHeadingFilter::new(config);
    // Start right at the +5° ceiling.
    filter.set_corrections([0.0, 0.0, 0.0, 0.0, 5.0_f32.to_radians(), 0.0]);
    let sigma_before = filter.sigma()[4];
    let dims = ChainDimensions::default();
    let head = Vec3::new(0.0, 1.65, 0.0);
    // Feed a foot anchor 15° further positive so the ankle prior pushes past the +5° clamp.
    let mut rots = [Quat::IDENTITY; 6];
    rots[4] = Quat::from_rotation_y(5.0_f32.to_radians());
    let chain = solve_chain(
        &dims,
        &ChainPose {
            head_position: head,
            head_rotation: Quat::IDENTITY,
            rotations: rots,
        },
    );
    filter.set_foot_anchor([Some(20.0_f32.to_radians()), None]);
    let out = filter.step(&StanceHeadingInput {
        at_secs: 0.01,
        head_position: head,
        head_rotation: Quat::IDENTITY,
        chain: &chain,
        rotations: rots,
        usable: [true; 6],
        planted: [true, true],
        angular_speed: [0.0; 6],
    });
    assert!(out.correction_limited[4]);
    assert!(
        out.sigma[4] >= sigma_before - 1.0e-5,
        "clamped state collapsed covariance: before {:.4}° -> after {:.4}°",
        sigma_before.to_degrees(),
        out.sigma[4].to_degrees()
    );
    // Covariance stays symmetric and PSD (positive diagonal).
    let cov = filter.covariance();
    for i in 0..6 {
        assert!(cov[i][i] >= 0.0);
        for j in 0..6 {
            assert!((cov[i][j] - cov[j][i]).abs() < 1.0e-12);
        }
    }
}

#[test]
fn recovery_folds_saturated_stance_corrections_for_fresh_headroom_and_undoes_exactly() {
    let mut cfg = TrackingConfig::default();
    cfg.estimator.enable_stance_heading = true;
    cfg.estimator.stance.max_leg_correction_degrees = 10.0;
    let mut core = calibrated_core(cfg, &Role::CORE);

    // Walk with 12° common-mode leg drift so stance hits/approaches its 10° clamp.
    let mut script = scenarios::walk_laps(2);
    script.push(Motion::stand(5.0));
    let generator = Scenario::new("clamp-recovery", script).generator();
    let start = 2.0;
    let mut t = 0.0;
    let mut last_before = None;
    let mut recovered_frame = None;
    let mut requested = false;
    while t <= generator.duration() {
        let at = start + t;
        let truth = generator.frame(t);
        for (i, role) in Role::CORE.into_iter().enumerate() {
            let err = if i >= 2 { 12.0_f32.to_radians() } else { 0.0 };
            core.ingest(sample(
                role,
                at,
                Quat::from_rotation_y(-err) * truth.rotations[i],
                None,
            ))
            .unwrap();
        }
        if !requested && t >= generator.duration() - 3.5 {
            core.request_recovery(at);
            requested = true;
        }
        let frame = core.solve(at, &anchors_hmd(at, truth.head_position, truth.head_rotation));
        if matches!(frame.recovery, RecoveryState::Applied { .. }) && recovered_frame.is_none() {
            recovered_frame = Some((at, truth, frame));
            break;
        }
        last_before = Some(frame);
        t += 1.0 / HZ;
    }
    let before = last_before.expect("frame before recovery");
    let (rec_at, rec_truth, after) = recovered_frame.expect("recovery applied");
    let pre_stance = before.estimator.stance.corrections;
    assert!(
        pre_stance[2..6]
            .iter()
            .any(|c| c.abs().to_degrees() > 6.0),
        "stance should have accrued substantial correction: {pre_stance:?}"
    );
    // After recovery, stance corrections are folded into yaw and reset to 0 (full headroom).
    assert_eq!(after.estimator.stance.corrections, [0.0; 6]);
    assert!(
        after
            .estimator
            .stance
            .correction_limited
            .iter()
            .all(|l| !l)
    );
    // Target velocities were reset on recovery (no 1-frame snap velocity spike).
    for target in &after.targets {
        assert_eq!(target.linear_velocity, [0.0; 3]);
    }
    // Undo restores stance corrections and published segment orientations exactly.
    assert!(core.undo_recovery());
    let next_at = rec_at + 1.0 / HZ;
    for (i, role) in Role::CORE.into_iter().enumerate() {
        let err = if i >= 2 { 12.0_f32.to_radians() } else { 0.0 };
        core.ingest(sample(
            role,
            next_at,
            Quat::from_rotation_y(-err) * rec_truth.rotations[i],
            None,
        ))
        .unwrap();
    }
    let undone = core.solve(
        next_at,
        &anchors_hmd(next_at, rec_truth.head_position, rec_truth.head_rotation),
    );
    assert_eq!(undone.estimator.stance.corrections, pre_stance);
    for role in Role::CORE {
        let q_before = Quat::from_array(
            before
                .segments
                .iter()
                .find(|s| s.role == role)
                .unwrap()
                .orientation_xyzw,
        );
        let q_undone = Quat::from_array(
            undone
                .segments
                .iter()
                .find(|s| s.role == role)
                .unwrap()
                .orientation_xyzw,
        );
        let err = 2.0 * q_before.dot(q_undone).abs().clamp(0.0, 1.0).acos();
        assert!(err < 1.0e-3, "{role:?} undo mismatch: {err} rad");
    }
}

// -----------------------------------------------------------------------------
// 4. Config validation & edge-case guards.

#[test]
fn config_validation_and_edge_case_guards_reject_invalid_inputs() {
    // (a) ankle_prior validation
    for mutate in [
        Box::new(|c: &mut TrackingConfig| c.estimator.stance.ankle_prior.deadband_degrees = -1.0)
            as Box<dyn Fn(&mut TrackingConfig)>,
        Box::new(|c| c.estimator.stance.ankle_prior.sigma_degrees = 0.0),
        Box::new(|c| c.estimator.stance.ankle_prior.sigma_degrees = f32::NAN),
        Box::new(|c| c.estimator.stance.ankle_prior.rate_hz = -2.0),
        Box::new(|c| c.estimator.contact.foot_release_acceleration_mps2 = -1.0),
        Box::new(|c| c.estimator.contact.foot_release_acceleration_mps2 = f32::NAN),
    ] {
        let mut cfg = TrackingConfig::default();
        mutate(&mut cfg);
        assert!(cfg.validate().is_err());
    }

    // (b) ContactConfig::with_stickiness guards non-positive / NaN / Inf
    let base = ContactConfig::foot_lock();
    for bad in [0.0_f32, -1.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert_eq!(base.with_stickiness(bad), base, "stickiness={bad}");
    }

    // (c) LegIkInput rejects nonfinite chest_rotation / spine_rotation
    let mut solver = LegIkSolver::new(LegIkConfig::default());
    let mut input = LegIkInput {
        at_secs: 0.0,
        neck: Vec3::new(0.0, 1.5, 0.0),
        chest: Vec3::new(0.0, 1.3, 0.0),
        hip: Vec3::new(0.0, 0.92, 0.0),
        hip_joints: [Vec3::new(-0.15, 0.92, 0.0), Vec3::new(0.15, 0.92, 0.0)],
        knees: [Vec3::new(-0.15, 0.50, 0.0), Vec3::new(0.15, 0.50, 0.0)],
        ankles: [Vec3::new(-0.15, 0.08, 0.0), Vec3::new(0.15, 0.08, 0.0)],
        chest_rotation: Quat::from_xyzw(f32::NAN, 0.0, 0.0, 1.0),
        spine_rotation: Quat::IDENTITY,
        hip_rotation: Quat::IDENTITY,
        thigh_rotations: [Quat::IDENTITY; 2],
        calf_rotations: [Quat::IDENTITY; 2],
        measured_foot_rotations: [None; 2],
        planted: [false; 2],
        pinned: [false; 2],
        neck_to_chest_m: 0.20,
        chest_to_hip_m: 0.38,
        hip_width_m: 0.30,
        thigh_m: 0.42,
        calf_m: 0.42,
        ankle_to_sole_m: 0.08,
        enabled: true,
    };
    assert_eq!(solver.solve(&input).status, LegIkStatus::Unavailable);
    input.chest_rotation = Quat::IDENTITY;
    input.spine_rotation = Quat::from_xyzw(0.0, 0.0, 0.0, 0.0);
    assert_eq!(solver.solve(&input).status, LegIkStatus::Unavailable);

    // (d) HeadingShadow::observe(NaN, ...) rejects without mutating epoch
    let mut shadow =
        RelativeHeadingEstimator::new(Role::LeftThigh, Role::LeftCalf, HeadingShadowConfig::default())
            .unwrap();
    let seg = |role: Role, t: f64| HeadingSegmentSample {
        role,
        orientation_xyzw: Quat::IDENTITY.to_array(),
        measured_at_secs: t,
        confidence: 0.9,
        valid: true,
        provenance: SensorProvenance::Measured,
    };
    let good = shadow.observe(
        1.0,
        HeadingPairSample {
            calibration_epoch: 1,
            continuity_epoch: 1,
            parent: seg(Role::LeftThigh, 1.0),
            child: seg(Role::LeftCalf, 1.0),
            independent_witness: None,
        },
    );
    assert_eq!(good.status, HeadingShadowStatus::Collecting);
    let resets_before = good.window_resets;
    let bad_nan = shadow.observe(
        f64::NAN,
        HeadingPairSample {
            calibration_epoch: 99,
            continuity_epoch: 99,
            parent: seg(Role::LeftThigh, 1.01),
            child: seg(Role::LeftCalf, 1.01),
            independent_witness: None,
        },
    );
    assert_eq!(bad_nan.status, HeadingShadowStatus::RejectedInput);
    // Epoch must NOT have been mutated to 99, so continuing on epoch 1 must not trigger an epoch-change reset.
    let next = shadow.observe(
        1.02,
        HeadingPairSample {
            calibration_epoch: 1,
            continuity_epoch: 1,
            parent: seg(Role::LeftThigh, 1.02),
            child: seg(Role::LeftCalf, 1.02),
            independent_witness: None,
        },
    );
    assert_eq!(next.status, HeadingShadowStatus::Collecting);
    assert_eq!(
        next.window_resets,
        resets_before + 1,
        "only the rejected NaN call should have reset, not an epoch change"
    );

    // (e) MotionCalibrationConfig rejects stability_window_secs beyond history ring capacity
    let mcfg = MotionCalibrationConfig {
        stability_window_secs: 10.0,
        ..Default::default()
    };
    assert!(mcfg.validate().is_err());
    let mcfg = MotionCalibrationConfig {
        stability_window_secs: 3.0,
        ..Default::default()
    };
    assert!(mcfg.validate().is_ok());
}

// -----------------------------------------------------------------------------
// 5. ContactTracker double_support has zero 1-frame liftoff lag and release clears turned.

#[test]
fn double_support_revokes_torso_allowance_on_same_liftoff_frame_and_release_clears_turned() {
    let mut tracker = ContactTracker::new(ContactConfig::default());
    let left = Vec3::new(-0.12, 0.08, 0.0);
    let right = Vec3::new(0.12, 0.08, 0.0);
    let mut ankles = [left, right];
    let mut calves = [Quat::IDENTITY; 2];
    let mut at = 0.0;
    // Plant both feet.
    for _ in 0..25 {
        at += 0.01;
        tracker.update(at, ankles, calves, [true, true]);
    }
    assert!(tracker.contacts().iter().all(|c| c.planted()));
    // Accumulate some planted yaw turn on left foot (< 15° budget).
    for _ in 0..10 {
        at += 0.01;
        calves[0] = Quat::from_rotation_y(0.5_f32.to_radians()) * calves[0];
        tracker.update(at, ankles, calves, [true, true]);
    }
    assert!(tracker.contacts()[0].planted_yaw_degrees.abs() > 3.0);

    // Grant torso motion while both feet are still -> double_support is true.
    tracker.set_torso_motion(1.5, 0.58);
    at += 0.01;
    tracker.update(at, ankles, calves, [true, true]);
    assert!(tracker.double_support());
    assert!(tracker.granted_torso_allowance() > 0.2);

    // Now on a SINGLE liftoff frame, left foot jumps rapidly upward (1.5 m/s) so
    // smoothed relative speed immediately exceeds 0.30 m/s: double_support and
    // granted_torso_allowance MUST drop to false / 0.0 on THIS VERY FRAME.
    at += 0.01;
    ankles[0].y += 0.025; // 2.5 m/s raw -> ~0.55 m/s smoothed > 0.30 m/s relative
    let contacts = tracker.update(at, ankles, calves, [true, true]);
    assert!(
        !tracker.double_support(),
        "double_support lagged by 1 frame on liftoff"
    );
    assert_eq!(
        tracker.granted_torso_allowance(),
        0.0,
        "stale torso allowance was granted on liftoff frame"
    );
    assert_eq!(contacts[0].phase, ContactPhase::Swing);
    assert_eq!(
        contacts[0].planted_yaw_degrees, 0.0,
        "turned yaw was not cleared on release"
    );
}

// -----------------------------------------------------------------------------
// 6. Firmware-held calf or foot preserves an existing planted foot_hold/anchor.

#[test]
fn firmware_held_calf_and_foot_preserve_existing_planted_foot_anchor() {
    let roles: Vec<Role> = Role::CORE
        .into_iter()
        .chain([Role::LeftFoot, Role::RightFoot])
        .collect();
    let mut cfg = TrackingConfig::default();
    cfg.estimator.enable_stance_heading = true;
    cfg.estimator.optional_heading = OptionalHeadingConfig {
        enable_foot: true,
        enable_foot_anchor: true,
        ..OptionalHeadingConfig::default()
    };
    let mut core = calibrated_core(cfg, &roles);
    let head = Vec3::new(0.0, 1.65, 0.0);

    // Stand still with fresh measured samples until LeftFoot is planted and anchored.
    let mut at = 1.0;
    let mut anchored = false;
    for _ in 0..80 {
        at += 1.0 / HZ;
        for &role in &roles {
            core.ingest(sample(role, at, Quat::IDENTITY, None)).unwrap();
        }
        let frame = core.solve(at, &anchors_hmd(at, head, Quat::IDENTITY));
        if frame
            .estimator
            .optional_heading
            .iter()
            .any(|d| d.role == Role::LeftFoot && d.anchored)
        {
            anchored = true;
        }
    }
    assert!(anchored, "left foot should anchor while standing still");
    let hold_start = at;

    // Phase 1: LeftCalf enters FirmwareHeld while LeftFoot remains freshly measured
    // with slow yaw drift (0.5 deg/s). LeftFoot must keep its hold and cancel drift!
    for k in 1..=50 {
        at += 1.0 / HZ;
        let drift = (0.5 * k as f32 / HZ as f32).to_radians();
        for &role in &roles {
            if role == Role::LeftCalf {
                core.ingest(SensorSample {
                    id: id(role),
                    orientation_xyzw: Quat::IDENTITY.to_array(),
                    received_at_secs: hold_start,
                    acceleration_mps2: None,
                    provenance: SensorProvenance::FirmwareHeld {
                        firmware: "0.7.2".into(),
                        observed_at_secs: at,
                        last_transport_at_secs: at,
                        continuity_since_secs: hold_start,
                        sensor_status_healthy: true,
                        sequence_contiguous: true,
                    },
                })
                .unwrap();
            } else if role == Role::LeftFoot {
                core.ingest(sample(role, at, Quat::from_rotation_y(drift), None))
                    .unwrap();
            } else {
                core.ingest(sample(role, at, Quat::IDENTITY, None)).unwrap();
            }
        }
        let frame = core.solve(at, &anchors_hmd(at, head, Quat::IDENTITY));
        let d = frame
            .estimator
            .optional_heading
            .iter()
            .find(|d| d.role == Role::LeftFoot)
            .unwrap();
        assert!(
            d.anchored,
            "calf firmware hold must not drop LeftFoot anchor (status={})",
            d.status
        );
    }

    // Phase 2: LeftFoot itself enters FirmwareHeld (stationary packet suppression).
    // Its existing planted anchor must stay preserved past stale_after_secs (0.25 s).
    let foot_measured_at = at;
    let last_foot_q = Quat::from_rotation_y((0.5 * 50.0 / HZ as f32).to_radians());
    for _ in 0..40 {
        at += 1.0 / HZ;
        for &role in &roles {
            if role == Role::LeftFoot {
                core.ingest(SensorSample {
                    id: id(role),
                    orientation_xyzw: last_foot_q.normalize().to_array(),
                    received_at_secs: foot_measured_at,
                    acceleration_mps2: None,
                    provenance: SensorProvenance::FirmwareHeld {
                        firmware: "0.7.2".into(),
                        observed_at_secs: at,
                        last_transport_at_secs: at,
                        continuity_since_secs: foot_measured_at,
                        sensor_status_healthy: true,
                        sequence_contiguous: true,
                    },
                })
                .unwrap();
            } else {
                core.ingest(sample(role, at, Quat::IDENTITY, None)).unwrap();
            }
        }
        let frame = core.solve(at, &anchors_hmd(at, head, Quat::IDENTITY));
        let d = frame
            .estimator
            .optional_heading
            .iter()
            .find(|d| d.role == Role::LeftFoot)
            .unwrap();
        assert!(
            d.anchored,
            "foot firmware hold must preserve settled planted anchor (status={})",
            d.status
        );
    }
}

// -----------------------------------------------------------------------------
// 7. Inter-ankle double-support closure & flexed-spine nullspace.

#[test]
fn inter_ankle_closure_observes_double_support_drift_without_flexed_spine_bias() {
    // Pure flexed-spine bows must produce near-zero false correction even with
    // inter-ankle closure enabled.
    let bows = run_closed_loop(&scenarios::flexed_spine_bows(20), &HarnessOptions::default());
    assert!(
        bows.max_abs_correction_degrees(&[0, 1, 2, 3, 4, 5]) < 1.0,
        "flexed-spine bows produced false correction: {:.2}°",
        bows.max_abs_correction_degrees(&[0, 1, 2, 3, 4, 5])
    );

    // Squats with one calf drifting 15°: inter-ankle closure improves convergence
    // over disabling it (cancelling torso flexion that otherwise triggers torso_skipped).
    let with_inter = run_closed_loop(
        &scenarios::squats_calf_drift(15.0),
        &HarnessOptions::default(),
    );
    let mut no_inter_opts = HarnessOptions::default();
    no_inter_opts.filter.enable_inter_ankle_closure = false;
    let without_inter = run_closed_loop(&scenarios::squats_calf_drift(15.0), &no_inter_opts);
    assert!(
        with_inter.final_errors_degrees()[4].abs()
            <= without_inter.final_errors_degrees()[4].abs() + 0.2,
        "inter-ankle closure regressed squats: with {:.2}° vs without {:.2}°",
        with_inter.final_errors_degrees()[4].abs(),
        without_inter.final_errors_degrees()[4].abs()
    );
}

// -----------------------------------------------------------------------------
// 8. Upper-arm large-residual re-acquisition vs desk-parked controller.

#[test]
fn upper_arm_reacquires_from_large_residual_when_moving_but_ignores_parked_controller() {
    let mut cfg = TrackingConfig::default();
    cfg.estimator.optional_heading.enable_arm = true;
    cfg.estimator.optional_heading.arm_reacquire_rate_degrees_per_sec = 4.0;
    let mut core = calibrated_core(cfg.clone(), &Role::ALL);
    let mut parked_core = calibrated_core(cfg, &Role::ALL);

    let head = Vec3::new(0.0, 1.65, 0.0);
    let arm_true = Quat::from_rotation_x(60.0_f32.to_radians());
    let drift = 85.0_f32.to_radians(); // Large drift producing > 25 cm elbow-wrist residual.
    let body = core.config().anthropometrics.clone();
    let neck = head + Vec3::new(0.0, -body.head_to_neck_m, body.eye_forward_m);
    let left_shoulder = neck + Vec3::new(-body.shoulder_width_m * 0.5, -0.035, 0.0);
    let left_elbow_true = left_shoulder - arm_true * Vec3::Y * body.upper_arm_length_m;
    let base_forearm = Vec3::new(0.85, 0.25, -0.45).normalize();

    let mut saw_reacquire = false;
    let mut initial_res = None;
    let mut final_res = 0.0_f32;
    let mut parked_total = 0.0_f32;

    for tick in 1..=2500 {
        let t = tick as f64 / HZ;
        let at = 1.2 + t;
        for &role in &Role::ALL {
            let q = if role == Role::LeftUpperArm {
                Quat::from_rotation_y(drift) * arm_true
            } else {
                Quat::IDENTITY
            };
            core.ingest(sample(role, at, q, None)).unwrap();
            parked_core.ingest(sample(role, at, q, None)).unwrap();
        }
        let phase = (t * 1.5) as f32;
        let wobble = (base_forearm + 0.12 * Vec3::new(phase.sin(), phase.cos(), 0.0)).normalize();
        let moving_wrist = left_elbow_true + wobble * body.forearm_length_m;
        let parked_wrist = left_elbow_true + base_forearm * body.forearm_length_m;

        let frame = core.solve(
            at,
            &Anchors {
                hmd: Some(hmd(at, head, Quat::IDENTITY)),
                left_hand: Some(hmd(at, moving_wrist, Quat::IDENTITY)),
                right_hand: None,
            },
        );
        let d = frame
            .estimator
            .optional_heading
            .iter()
            .find(|d| d.role == Role::LeftUpperArm)
            .unwrap();
        if d.status == "reacquiring_large_residual" {
            saw_reacquire = true;
            initial_res.get_or_insert(d.residual.abs());
        }
        final_res = d.residual.abs();

        let pframe = parked_core.solve(
            at,
            &Anchors {
                hmd: Some(hmd(at, head, Quat::IDENTITY)),
                left_hand: Some(hmd(at, parked_wrist, Quat::IDENTITY)),
                right_hand: None,
            },
        );
        let pd = pframe
            .estimator
            .optional_heading
            .iter()
            .find(|d| d.role == Role::LeftUpperArm)
            .unwrap();
        parked_total = pd.total_degrees;
    }

    let start_cm = initial_res.expect("should enter large-residual re-acquisition");
    assert!(saw_reacquire);
    assert!(start_cm > 25.0, "expected > 25 cm initial residual, got {start_cm}");
    assert!(
        final_res < 8.0,
        "large-residual arm should recover into deadband: {start_cm:.1} cm -> {final_res:.1} cm"
    );
    assert_eq!(
        parked_total, 0.0,
        "desk-parked controller must never steer the upper arm"
    );
}

// -----------------------------------------------------------------------------
// 9. Foot IMU acceleration contact release (zero kinematic finite-difference lag).

#[test]
fn foot_imu_high_acceleration_releases_both_contact_gates_immediately() {
    let roles: Vec<Role> = Role::CORE
        .into_iter()
        .chain([Role::LeftFoot, Role::RightFoot])
        .collect();
    let mut cfg = TrackingConfig::default();
    cfg.estimator.enable_stance_heading = true;
    cfg.estimator.enable_leg_ik = true;
    let mut core = calibrated_core(cfg, &roles);
    let head = Vec3::new(0.0, 1.65, 0.0);

    // Stand still until both contact gates plant both feet.
    let mut at = 1.0;
    let mut steady = None;
    for _ in 0..40 {
        at += 1.0 / HZ;
        for &role in &roles {
            core.ingest(sample(role, at, Quat::IDENTITY, Some([0.0, 0.0, 0.0])))
                .unwrap();
        }
        steady = Some(core.solve(at, &anchors_hmd(at, head, Quat::IDENTITY)));
    }
    let steady = steady.unwrap();
    assert!(steady.estimator.contacts[0].planted());
    assert!(steady.estimator.lock_contacts[0].planted());

    // Inject a sharp 9.0 m/s² kick acceleration on LeftFoot ONLY, with zero
    // kinematic position change yet: both gates must release LeftFoot on THIS frame,
    // while RightFoot stays planted.
    at += 1.0 / HZ;
    for &role in &roles {
        let accel = if role == Role::LeftFoot {
            Some([0.0, 9.0, 0.0])
        } else {
            Some([0.0, 0.0, 0.0])
        };
        core.ingest(sample(role, at, Quat::IDENTITY, accel)).unwrap();
    }
    let kicked = core.solve(at, &anchors_hmd(at, head, Quat::IDENTITY));
    assert_eq!(kicked.estimator.contacts[0].phase, ContactPhase::Swing);
    assert_eq!(kicked.estimator.lock_contacts[0].phase, ContactPhase::Swing);
    assert!(kicked.estimator.contacts[1].planted());
    assert!(kicked.estimator.lock_contacts[1].planted());
}

// -----------------------------------------------------------------------------
// 10. Experimental ZARU stationary yaw-drift hold + slow-turn counterexample.

#[test]
fn stationary_yaw_hold_cancels_drift_breaks_on_motion_and_exposes_slow_turn_counterexample() {
    let cfg = TrackingConfig {
        enable_stationary_yaw_hold: true,
        ..TrackingConfig::default()
    };
    let mut core = calibrated_core(cfg, &Role::CORE);
    let initial_mounts = core.export_profile().mounting;

    let head = Vec3::new(0.0, 1.65, 0.0);
    let mut at = 1.0;

    // 1. Stationary HMD + core sensors drifting at +0.5 deg/s for 20 s (10° total):
    //    ZARU must cancel drift after the 1 s settle period, leaving mounting untouched.
    let mut final_yaw_deg = 0.0_f32;
    for k in 1..=2000 {
        at += 1.0 / HZ;
        let drift = (0.5 * k as f32 / HZ as f32).to_radians();
        for role in Role::CORE {
            core.ingest(sample(
                role,
                at,
                Quat::from_rotation_y(drift),
                Some([0.0, 0.0, 0.0]),
            ))
            .unwrap();
        }
        let frame = core.solve(at, &anchors_hmd(at, head, Quat::IDENTITY));
        let hip_q = Quat::from_array(
            frame
                .segments
                .iter()
                .find(|s| s.role == Role::Hip)
                .unwrap()
                .orientation_xyzw,
        );
        final_yaw_deg = lateral_heading(hip_q).unwrap().to_degrees();
    }
    assert!(
        final_yaw_deg.abs() < 1.0,
        "ZARU should hold pure-yaw drift near 0° (got {final_yaw_deg:.2}° vs 10° injected)"
    );
    // Mounting calibration must remain completely untouched.
    let mounts_after = core.export_profile().mounting;
    for (a, b) in initial_mounts.iter().zip(&mounts_after) {
        assert_eq!(a.role, b.role);
        assert_eq!(a.sensor_to_bone_xyzw, b.sensor_to_bone_xyzw);
    }

    // 2. Fast real turn (4.0 deg/s > 1.5 deg/s sensor gate) must break the hold
    //    and be followed instead of cancelled.
    let base_drift = 10.0_f32;
    let mut heading_after_turn = final_yaw_deg;
    for k in 1..=300 {
        at += 1.0 / HZ;
        let turn = (base_drift + 4.0 * k as f32 / HZ as f32).to_radians();
        for role in Role::CORE {
            core.ingest(sample(
                role,
                at,
                Quat::from_rotation_y(turn),
                Some([0.0, 0.0, 0.0]),
            ))
            .unwrap();
        }
        let frame = core.solve(at, &anchors_hmd(at, head, Quat::IDENTITY));
        let hip_q = Quat::from_array(
            frame
                .segments
                .iter()
                .find(|s| s.role == Role::Hip)
                .unwrap()
                .orientation_xyzw,
        );
        heading_after_turn = lateral_heading(hip_q).unwrap().to_degrees();
    }
    assert!(
        (heading_after_turn - final_yaw_deg) > 10.0,
        "4°/s real turn should break ZARU hold and advance ~12° (got {:.2}°)",
        heading_after_turn - final_yaw_deg
    );

    // 3. HMD motion (> 0.025 m/s) breaks the hold even when sensors drift slowly.
    let mut hmd_core = calibrated_core(
        TrackingConfig {
            enable_stationary_yaw_hold: true,
            ..TrackingConfig::default()
        },
        &Role::CORE,
    );
    let mut t_hmd = 1.0;
    let mut moving_heading = 0.0_f32;
    for k in 1..=400 {
        t_hmd += 1.0 / HZ;
        let drift = (0.5 * k as f32 / HZ as f32).to_radians();
        let moving_head = head + Vec3::new(0.10 * (k as f32 / HZ as f32), 0.0, 0.0);
        for role in Role::CORE {
            hmd_core
                .ingest(sample(
                    role,
                    t_hmd,
                    Quat::from_rotation_y(drift),
                    Some([0.0, 0.0, 0.0]),
                ))
                .unwrap();
        }
        let frame = hmd_core.solve(t_hmd, &anchors_hmd(t_hmd, moving_head, Quat::IDENTITY));
        let hip_q = Quat::from_array(
            frame
                .segments
                .iter()
                .find(|s| s.role == Role::Hip)
                .unwrap()
                .orientation_xyzw,
        );
        moving_heading = lateral_heading(hip_q).unwrap().to_degrees();
    }
    assert!(
        (moving_heading - 2.0).abs() < 0.2,
        "moving HMD must disable ZARU (expected ~2.0°, got {moving_heading:.2}°)"
    );
}
