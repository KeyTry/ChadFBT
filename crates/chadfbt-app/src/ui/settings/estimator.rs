//! Experimental estimator settings. Keep sliders beside their prerequisites
//! and commit one complete settings value only after an edit is finished.
use super::*;
use crate::model::{EstimatorSettings, role_id};
use crate::ui::diagnostics::optional_heading_diagnostics;

impl ChadApp {
    pub(super) fn estimator_controls(&mut self, ui: &mut Ui, s: &Snapshot) {
        small(
            ui,
            "Experimental · Checked with synthetic motion. Compare settings on your own equipment before drawing conclusions about accuracy.",
        );
        let enabled = ui.is_enabled() && !calibration_active(s);
        let mut next = s.estimator_settings;
        let (mut left, mut right) = split(ui, 0.5);
        scroller(&mut left, "estimator_motion", |ui| {
            panel(ui, |ui| self.estimator_edit.legs(ui, &mut next));
            ui.add_space(4.);
            panel(ui, |ui| self.estimator_edit.prediction(ui, &mut next));
            ui.add_space(4.);
            panel(ui, |ui| {
                heading(ui, "Estimator activity");
                small(ui, &estimator_summary(s));
            });
        });
        scroller(&mut right, "estimator_heading", |ui| {
            panel(ui, |ui| {
                heading(ui, "Heading");
                switch(
                    ui,
                    &mut next.stance_heading,
                    "Stance heading filter",
                    "Compares headset travel with leg motion over a planted foot. Needs live headset movement. Foot slip or a mounting error can look like drift.",
                );
                divider(ui);
                switch(
                    ui,
                    &mut next.stationary_yaw_hold,
                    "Stationary yaw-drift hold",
                    "Holds core tracker headings when the headset and tracker are still. A slow pivot can be mistaken for drift.",
                );
                if next.stationary_yaw_hold && !live_headset(s) {
                    small(ui, "Waiting for a live headset.");
                }
                divider(ui);
                switch(
                    ui,
                    &mut next.auto_rebase,
                    "Preserve calibration on recenter",
                    "Carries calibration across headset tracking jumps. A fast movement mistaken for a recenter can rotate the body.",
                );
            });
            ui.add_space(4.);
            panel(ui, |ui| {
                optional_heading_controls(ui, s, &mut next);
                optional_heading_diagnostics(ui, s);
            });
            ui.add_space(4.);
            panel(ui, |ui| {
                heading(ui, "Legacy correction");
                let mut correction = s.experimental_correction;
                if ui
                    .checkbox(&mut correction, "Experimental drift correction")
                    .changed()
                    && enabled
                {
                    self.handle.send(Command::SetCorrection(correction));
                }
                small(
                    ui,
                    "Estimates thigh drift from knee hinge motion. The stance heading filter takes priority when both are on.",
                );
                if !s.correction.is_empty() {
                    small(ui, &s.correction);
                }
            });
        });
        if !enabled {
            self.estimator_edit = Default::default();
        } else if next != s.estimator_settings {
            self.handle.send(Command::SetEstimator(next));
        }
    }
}

fn switch(ui: &mut Ui, value: &mut bool, title: &str, description: &str) -> egui::Response {
    let response = ui.checkbox(value, RichText::new(title).font(medium(16.)));
    small(ui, description);
    response
}

impl EstimatorEdit {
    fn legs(&mut self, ui: &mut Ui, next: &mut EstimatorSettings) {
        heading(ui, "Foot contact");
        switch(ui, &mut next.leg_ik, "Contact-aware legs",
            "Adjusts hips and legs to keep planted feet in place. Contact is inferred, so a moving foot can briefly stick.")
            .on_hover_text("The hips follow planted feet horizontally. Upright legs near the floor follow floor height. Without a foot tracker, a near-upright shin gives a flat planted foot. Seated or lying legs keep the measured knee angle. A bowed squat counts as standing. These positions are inferred and sensor rotations stay unchanged.");
        divider(ui);
        tuning(
            ui,
            &mut self.foot_lock_tolerance,
            &mut next.foot_lock_tolerance,
            next.leg_ik,
            Tuning::LockTolerance,
        );
        small(
            ui,
            "Higher values tolerate more disagreement between the leg and a planted foot before releasing it.",
        );
        divider(ui);
        tuning(
            ui,
            &mut self.foot_plant_stickiness,
            &mut next.foot_plant_stickiness,
            next.leg_ik,
            Tuning::Planting,
        );
        small(
            ui,
            "Higher values plant feet sooner and keep them planted longer. Both sliders default to 1.0×. The stance filter has a separate contact test.",
        );
    }

    fn prediction(&mut self, ui: &mut Ui, next: &mut EstimatorSettings) {
        heading(ui, "Prediction");
        switch(
            ui,
            &mut next.prediction,
            "Motion prediction",
            "Projects recent tracker rotation to solve time. A silent tracker stops predicting. Sudden stops can cause overshoot.",
        );
        tuning(
            ui,
            &mut self.prediction_lead_ms,
            &mut next.prediction_lead_ms,
            next.prediction,
            Tuning::Lead,
        );
        divider(ui);
        switch(
            ui,
            &mut next.angular_velocity_output,
            "Send angular velocity to SteamVR",
            "Lets SteamVR predict rotation between updates. The reference frame is unverified and a mismatch can cause spin or wobble. Leave the lead at 0 ms when using this.",
        );
        if next.angular_velocity_output && next.prediction && next.prediction_lead_ms > 0. {
            hint(
                ui,
                "Both systems are predicting rotation. Set Prediction lead to 0 ms or turn off angular velocity.",
                AMBER,
            );
        }
        divider(ui);
        switch(
            ui,
            &mut next.hmd_extrapolation,
            "Headset extrapolation",
            "Advances headset and controller positions by up to 30 ms using reported velocity. A tracking glitch can shift the body. Orientation stays unchanged.",
        );
    }
}

enum Tuning {
    Lead,
    LockTolerance,
    Planting,
}

fn tuning(ui: &mut Ui, draft: &mut Option<f32>, value: &mut f32, enabled: bool, kind: Tuning) {
    let (label, range, help) = match kind {
        Tuning::Lead => ("Prediction lead", 0.0..=30.0, "Advances tracker rotations beyond solve time. Joint positions stay at their current time. Start at 0 ms. Larger leads can overshoot when you stop.".to_owned()),
        Tuning::LockTolerance => ("Foot lock tolerance", EstimatorSettings::FOOT_LOCK_TOLERANCE_RANGE, foot_lock_tolerance_help()),
        Tuning::Planting => ("Foot planting", EstimatorSettings::FOOT_PLANT_STICKINESS_RANGE, FOOT_PLANTING_HELP.to_owned()),
    };
    let (step, digits, suffix, disabled) = match kind {
        Tuning::Lead => (1., 0, " ms", "Turn on motion prediction to use a lead."),
        _ => (
            0.1,
            1,
            "×",
            "Turn on Contact-aware legs to use this slider.",
        ),
    };
    let mut local = draft.unwrap_or(*value);
    let response = ui
        .add_enabled(
            enabled,
            egui::Slider::new(&mut local, range.clone())
                .step_by(step)
                .fixed_decimals(digits)
                .suffix(suffix)
                .text(label),
        )
        .on_hover_text(help)
        .on_disabled_hover_text(disabled);
    if !enabled || !ui.is_enabled() || !local.is_finite() {
        *draft = None;
        return;
    }
    if response.changed() {
        *draft = Some(local.clamp(*range.start(), *range.end()));
    }
    // Never send a partly edited value when another setting is changed.
    if (response.drag_stopped()
        || response.lost_focus()
        || (!response.dragged() && !response.has_focus()))
        && let Some(accepted) = draft.take()
    {
        *value = accepted;
    }
}

const FOOT_PLANTING_HELP: &str = "Lower values make it easier to lift a foot but can cause jitter during upper-body movement. Higher values make a foot plant sooner and tolerate more movement. 1.4× is about how it behaved before 2026-11-17. When both feet support the body, the heading filter’s separate contact test still anchors the hips to both feet. This preference has no validated accuracy benefit.";

fn foot_lock_tolerance_help() -> String {
    let defaults = tracking_core::leg_ik::LegIkConfig::default();
    format!(
        "Lower values release the feet sooner and allow more slide. Higher values keep a wrongly planted foot pinned longer. At 1.0× the limit is about {:.0} cm for one foot, {:.0} cm between two. This preference has no validated accuracy benefit.",
        defaults.lock_break_m * 100.0,
        defaults.anchor_pair_break_m * 100.0
    )
}

fn live_headset(s: &Snapshot) -> bool {
    s.hmd_connected && !s.desktop_session && !s.calibration_preview
}

/// Availability is distinct from activation. A user can configure a bound
/// sensor before connecting its headset or controller.
struct OptionalSwitchLine {
    label: &'static str,
    sentence: &'static str,
    help: &'static str,
    enabled: bool,
    note: Option<&'static str>,
}

const FOOT_HEADING_HELP: &str = "Uses the shin’s sideways axis as an ankle hinge and allows some toe-out. A large disagreement or implausible bend switches to an inferred foot until the tracker agrees again. This can realign a restarted tracker but gradually draws an intentionally turned foot back toward the shin.";
const FOOT_ANCHOR_HELP: &str = "After a planted foot settles, its heading helps steady the shin and, through the stance filter, the knee, pelvis and chest. A fast turn vetoes contact. A slow pivot can look like drift, and a wrong contact estimate can briefly freeze heading. This does not eliminate drift.";
const ARM_HEADING_HELP: &str = "Uses a fresh hand position that moved recently to keep the elbow one forearm length from the wrist. An unreachable or resting hand is ignored. A large disagreement lowers elbow confidence. Incorrect arm lengths bias heading.";

fn optional_heading_switch_lines(
    s: &Snapshot,
    next: &EstimatorSettings,
) -> [OptionalSwitchLine; 3] {
    let (feet, arms) = optional_assigned(s);
    let hands = [Role::LeftUpperArm, Role::RightUpperArm]
        .into_iter()
        .enumerate()
        .any(|(side, role)| {
            let id = role_id(role);
            s.hands_connected[side]
                && (s.assignments.contains_key(id)
                    || s.trackers.iter().any(|t| t.role.as_deref() == Some(id)))
        });
    [
        OptionalSwitchLine {
            label: "Foot heading from the ankle",
            sentence: "Slowly turns a foot tracker toward the shin’s hinge axis. Falls back to an inferred foot if the mismatch is too large.",
            help: FOOT_HEADING_HELP,
            enabled: feet,
            note: (!feet).then_some("No foot tracker assigned."),
        },
        OptionalSwitchLine {
            label: "Planted foot anchors the shin",
            sentence: "Holds a planted foot’s heading and uses it to steady the shin.",
            help: FOOT_ANCHOR_HELP,
            enabled: feet && next.foot_heading,
            note: if !feet {
                Some("No foot tracker assigned.")
            } else if !next.foot_heading {
                Some("Needs Foot heading from the ankle.")
            } else if !next.stance_heading {
                Some(
                    "Only the hold and contact veto can act. Anchoring the shin needs the stance heading filter.",
                )
            } else if !live_headset(s) {
                Some(
                    "Only the hold and contact veto can act. Anchoring the shin needs a live headset.",
                )
            } else {
                None
            },
        },
        OptionalSwitchLine {
            label: "Upper-arm heading from the hand",
            sentence: "Slowly turns each upper arm to keep its elbow one forearm length from the tracked hand.",
            help: ARM_HEADING_HELP,
            enabled: arms,
            note: if !arms {
                Some("No upper-arm tracker assigned.")
            } else if !hands {
                Some("No hand or controller tracked on the assigned side.")
            } else if s.desktop_session {
                Some("Hand tracking is unavailable in desktop preview.")
            } else {
                None
            },
        },
    ]
}

fn optional_heading_controls(ui: &mut Ui, s: &Snapshot, next: &mut EstimatorSettings) {
    heading(ui, "Optional tracker heading");
    let lines = optional_heading_switch_lines(s, next);
    let values = [
        &mut next.foot_heading,
        &mut next.foot_anchor,
        &mut next.arm_heading,
    ];
    for (i, (line, value)) in lines.into_iter().zip(values).enumerate() {
        if i > 0 {
            divider(ui);
        }
        ui.add_enabled(
            line.enabled,
            egui::Checkbox::new(value, RichText::new(line.label).font(medium(16.))),
        )
        .on_hover_text(line.help)
        .on_disabled_hover_text(line.note.unwrap_or(line.help));
        if line.enabled {
            small(ui, line.sentence);
        }
        if let Some(note) = line.note {
            ui.label(
                RichText::new(note)
                    .small()
                    .color(if line.enabled { AMBER } else { MUTED }),
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tracker(id: &str, role: &str, fresh: bool) -> TrackerView {
        TrackerView {
            id: id.into(),
            role: Some(role.into()),
            eligible_for_calibration: fresh,
            ..Default::default()
        }
    }

    #[test]
    fn foot_planting_help_quotes_the_former_gate_ratio() {
        use tracking_core::contact::ContactConfig;
        // "1.4×" ≈ how much stickier the stance gate (the lock's gate before
        // 2026-11-17) is than the foot-lock gate, on every scaled threshold.
        let (old, lock) = (ContactConfig::default(), ContactConfig::foot_lock());
        let ratios = [
            old.enter_speed_mps / lock.enter_speed_mps,
            old.enter_height_m / lock.enter_height_m,
            old.enter_yaw_rate_dps / lock.enter_yaw_rate_dps,
            lock.settle_secs / old.settle_secs,
            old.exit_speed_mps / lock.exit_speed_mps,
            old.exit_height_m / lock.exit_height_m,
            old.exit_yaw_rate_dps / lock.exit_yaw_rate_dps,
            old.exit_vertical_speed_mps / lock.exit_vertical_speed_mps,
            old.max_planted_yaw_degrees / lock.max_planted_yaw_degrees,
        ];
        // Each ratio is 1.33–1.5; their geometric mean is about 1.4.
        let mut log_sum = 0.0_f32;
        for ratio in ratios {
            assert!((1.3..1.51).contains(&ratio), "{ratio}");
            log_sum += ratio.ln();
        }
        let mean = (log_sum / ratios.len() as f32).exp();
        assert!((1.35..1.45).contains(&mean), "{mean}");
        assert!(FOOT_PLANTING_HELP.contains("1.4× is about how it behaved before 2026-11-17"));
        assert!(FOOT_PLANTING_HELP.contains("no validated accuracy benefit"));
        let range = EstimatorSettings::FOOT_PLANT_STICKINESS_RANGE;
        assert_eq!((*range.start(), *range.end()), (0.5, 2.0));
    }

    #[test]
    fn foot_lock_tolerance_help_quotes_the_default_radii() {
        // The 1.0× figures come from the leg IK defaults; this fails if those
        // defaults change without the wording being checked.
        let help = foot_lock_tolerance_help();
        assert!(
            help.contains("about 7 cm for one foot, 10 cm between two"),
            "{help}"
        );
        assert!(help.contains("no validated accuracy benefit"));
        let range = EstimatorSettings::FOOT_LOCK_TOLERANCE_RANGE;
        assert_eq!((*range.start(), *range.end()), (0.5, 2.0));
    }

    #[test]
    fn optional_heading_switches_say_when_they_cannot_act() {
        let mut s = Snapshot::default();
        let settings = EstimatorSettings::default();
        let lines = optional_heading_switch_lines(&s, &settings);
        assert!(
            lines
                .iter()
                .all(|l| l.note.is_some_and(|n| n.starts_with("No ")))
        );
        s.trackers = vec![
            tracker("b", "left_foot", true),
            tracker("c", "left_upper_arm", true),
        ];
        // Desktop / no headset: the foot anchor works only partly; no hands.
        let lines = optional_heading_switch_lines(&s, &settings);
        assert_eq!(lines[0].note, None);
        assert!(lines[1].note.unwrap().contains("live headset"));
        assert!(lines[2].note.unwrap().contains("No hand"));
        s.hmd_connected = true;
        s.hands_connected = [false, true];
        assert!(
            optional_heading_switch_lines(&s, &settings)[2]
                .note
                .is_some()
        );
        s.hands_connected = [true, false];
        let lines = optional_heading_switch_lines(&s, &settings);
        assert!(lines.iter().all(|l| l.note.is_none()));
        let no_stance = EstimatorSettings {
            stance_heading: false,
            ..settings
        };
        assert!(
            optional_heading_switch_lines(&s, &no_stance)[1]
                .note
                .unwrap()
                .contains("stance heading filter")
        );
        let no_foot = EstimatorSettings {
            foot_heading: false,
            ..settings
        };
        assert_eq!(
            optional_heading_switch_lines(&s, &no_foot)[1].note,
            Some("Needs Foot heading from the ankle.")
        );
        // Honest wording: nothing claims drift is removed.
        for line in optional_heading_switch_lines(&s, &settings) {
            assert!(!line.sentence.contains("eliminat"), "{}", line.sentence);
        }
        assert!(FOOT_ANCHOR_HELP.contains("does not eliminate drift"));
    }

    #[test]
    fn optional_heading_settings_follow_hardware_and_prerequisites() {
        let mut s = Snapshot::default();
        let mut next = EstimatorSettings::default();
        assert!(
            optional_heading_switch_lines(&s, &next)
                .iter()
                .all(|line| !line.enabled)
        );
        s.assignments.insert("right_foot".into(), "test-b".into());
        let enabled = |next: &EstimatorSettings| {
            optional_heading_switch_lines(&s, next).map(|line| line.enabled)
        };
        assert_eq!(enabled(&next), [true, true, false]);
        next.foot_heading = false;
        assert_eq!(enabled(&next), [true, false, false]);
    }
}
