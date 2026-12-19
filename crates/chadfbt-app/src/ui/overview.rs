//! The everyday path stays in one view. A transport connection, a saved
//! binding and a usable orientation are deliberately separate conditions.
use super::*;
use crate::{audio_cues::AudioMode, model, runtime::NEUTRAL_OPTIONAL_GRACE_SECS};
use tracking_core::motion_calibration::OPTIONAL_ROLES;

#[derive(Default)]
pub(super) struct HeightEdit {
    draft_cm: Option<f32>,
    invalid: bool,
    discard_on_blur: bool,
}

impl HeightEdit {
    fn input(
        &mut self,
        ui: &mut Ui,
        s: &Snapshot,
        title: egui::Id,
        width: f32,
        h: f32,
    ) -> Option<Command> {
        let usable = (0.8..=2.5).contains(&s.height_m);
        let enabled = usable && ui.is_enabled() && !calibration_active(s);
        let mut cm = self
            .draft_cm
            .unwrap_or(if usable { s.height_m * 100. } else { 0. });
        let invalid = std::cell::Cell::new(false);
        // DragValue may finish parsing on the pass after Escape has given up
        // keyboard focus. A cancelled edit must never invalidate calibration.
        let cancel = !enabled || ui.input(|i| i.key_pressed(egui::Key::Escape));
        let discard = cancel || self.discard_on_blur;
        self.discard_on_blur = cancel;
        let input = egui::DragValue::new(&mut cm)
            .range(80.0..=250.0)
            .clamp_existing_to_range(false)
            .speed(0.1)
            .fixed_decimals(1)
            .suffix(" cm")
            .update_while_editing(false)
            .custom_parser(|value| {
                let parsed = value
                    .trim()
                    .trim_end_matches("cm")
                    .trim()
                    .replace(',', ".")
                    .parse::<f64>()
                    .ok()
                    .filter(|v| (80.0..=250.0).contains(v));
                invalid.set(parsed.is_none());
                parsed
            })
            .min_size(vec2(width, h));
        let entry = ui
            .add_enabled(enabled, input)
            .labelled_by(title)
            .on_hover_text("Click to type or drag to adjust (80–250 cm). Use standing eye height. Changing it requires recalibration.");
        if discard {
            self.draft_cm = None;
            self.invalid = false;
            return None;
        }
        if entry.gained_focus() || entry.changed() {
            self.invalid = false;
        }
        if invalid.get() {
            self.invalid = true;
            self.draft_cm = None;
        } else if entry.changed() {
            self.draft_cm = Some(cm);
        }
        if entry.drag_stopped() || entry.lost_focus() || (!entry.dragged() && !entry.has_focus()) {
            self.commit(s)
        } else {
            None
        }
    }

    fn commit(&mut self, s: &Snapshot) -> Option<Command> {
        let cm = self.draft_cm.take()?;
        if !(80.0..=250.0).contains(&cm) || (cm - s.height_m * 100.).abs() < 0.001 {
            return None;
        }
        Some(Command::SetHeight(cm / 100.))
    }
}

pub(super) const REQUIRED: usize = Role::CORE.len();

fn ready(s: &Snapshot) -> usize {
    if !s.receiver_available {
        return 0;
    }
    ROLES[..REQUIRED]
        .iter()
        .filter(|(id, _)| {
            s.trackers
                .iter()
                .any(|t| t.role.as_deref() == Some(*id) && usable_reading(s, t))
        })
        .count()
}

/// (Feet, arms). A saved binding still counts when the device is powered off.
pub(super) fn optional_assigned(s: &Snapshot) -> (bool, bool) {
    optional_groups(|role| {
        let id = model::role_id(role);
        s.assignments.contains_key(id) || s.trackers.iter().any(|t| t.role.as_deref() == Some(id))
    })
}

pub(super) fn optional_groups(included: impl Fn(Role) -> bool) -> (bool, bool) {
    (
        included(Role::LeftFoot) || included(Role::RightFoot),
        included(Role::LeftUpperArm) || included(Role::RightUpperArm),
    )
}

/// A live reading, an accepted neutral and a solved direction are separate.
struct RosterRow<'a> {
    label: &'static str,
    optional: bool,
    usable: bool,
    ready: bool,
    confirmed: bool,
    detail: &'a str,
    skipped_last: Option<&'a str>,
}

fn calibration_roster(s: &Snapshot) -> Vec<RosterRow<'_>> {
    Role::ALL
        .into_iter()
        .filter_map(|role| {
            let id = model::role_id(role);
            let optional = model::optional_role_id(id);
            let tracker = s.trackers.iter().find(|t| t.role.as_deref() == Some(id));
            let assigned = tracker.is_some() || s.assignments.contains_key(id);
            if optional && !assigned {
                return None;
            }
            let usable = tracker.is_some_and(|t| usable_reading(s, t));
            let blocker = s.neutral_optional_blockers.iter().find(|b| b.role == id);
            let detail = match (blocker, tracker) {
                (Some(b), _) => b.reason.as_str(),
                (_, None) if !assigned => "unassigned",
                (_, None) => "offline",
                (_, Some(t)) if !s.receiver_available || !connected(t) => "offline",
                _ if !usable => "no usable reading",
                (_, Some(t)) if t.estimated_held => "ready with a held estimate",
                _ => "ready",
            };
            Some(RosterRow {
                label: model::role_label(role),
                optional,
                usable,
                ready: usable && blocker.is_none(),
                confirmed: s.manual_mounts.iter().any(|m| m.role == id && m.confirmed),
                detail,
                skipped_last: s
                    .neutral_optional_skipped
                    .iter()
                    .find(|b| b.role == id)
                    .map(|b| b.reason.as_str()),
            })
        })
        .collect()
}

fn optional_summary(rows: &[RosterRow<'_>]) -> Option<String> {
    let optional = rows.iter().filter(|r| r.optional);
    let assigned = optional.clone().count();
    if assigned == 0 {
        return None;
    }
    let usable = optional.clone().filter(|r| r.usable).count();
    let confirmed = optional.filter(|r| r.confirmed).count();
    Some(format!(
        "Optional · {assigned}/{} assigned · {usable} usable · {confirmed} confirmed",
        OPTIONAL_ROLES.len(),
    ))
}

fn optional_roster_ui(ui: &mut Ui, s: &Snapshot) {
    let rows = calibration_roster(s);
    let Some(summary) = optional_summary(&rows) else {
        return;
    };
    egui::CollapsingHeader::new(summary)
        .id_salt("calibration_roster")
        .show(ui, |ui| {
            for row in &rows {
                let kind = if !row.optional {
                    ""
                } else if row.confirmed {
                    " · optional · direction confirmed"
                } else {
                    " · optional · direction unconfirmed"
                };
                let detail = row.detail.strip_prefix(row.label).unwrap_or(row.detail).trim_start();
                ui.label(RichText::new(format!("{} · {detail}{kind}", row.label))
                    .small().color(if row.ready { TEAL } else { AMBER }));
                if let Some(reason) = row.skipped_last {
                    small(ui, &format!("Left out at last neutral · {reason}"));
                }
            }
            small(ui, &format!(
                "Neutral waits up to {NEUTRAL_OPTIONAL_GRACE_SECS:.0} s for optional trackers. Any still missing or moving are skipped. Until direction is confirmed, foot orientation follows the shin and the elbow tracker stays off."
            ));
            small(ui, "Optional tracking is experimental and has only been tested with synthetic data.");
        });
    let skipped = rows
        .iter()
        .filter(|r| r.skipped_last.is_some())
        .map(|r| r.label)
        .collect::<Vec<_>>();
    if !skipped.is_empty() {
        ui.label(
            RichText::new(format!(
                "Skipped at last neutral · {}. Recalibrate to include them.",
                skipped.join(", ")
            ))
            .small()
            .color(AMBER),
        );
    }
    let missing = rows
        .iter()
        .filter(|r| r.optional && !r.ready && r.skipped_last.is_none())
        .map(|r| r.label)
        .collect::<Vec<_>>();
    if !missing.is_empty() {
        small(
            ui,
            &format!(
                "Not ready for neutral · {}. Optional trackers can be skipped.",
                missing.join(", ")
            ),
        );
    }
}

fn ready_to_calibrate(s: &Snapshot) -> bool {
    ready(s) == REQUIRED && !calibration_active(s) && (s.desktop_session || s.can_capture_height())
}

fn next_step(s: &Snapshot) -> String {
    if !s.receiver_available {
        return "Waiting for the tracker receiver.".into();
    }
    if !s.trackers.iter().any(connected) {
        return "Power on your Wi-Fi trackers. They connect automatically.".into();
    }
    let missing = ROLES[..REQUIRED]
        .iter()
        .filter(|(id, _)| !s.assignments.contains_key(*id))
        .count();
    if missing == REQUIRED {
        return "Assign the six body locations in Trackers to begin.".into();
    }
    if missing > 0 {
        let list = ROLES[..REQUIRED]
            .iter()
            .filter(|(id, _)| !s.assignments.contains_key(*id))
            .map(|(_, label)| *label)
            .collect::<Vec<_>>()
            .join(", ");
        return format!("Assign the remaining locations in Trackers. Missing {list}.");
    }
    if ready(s) < REQUIRED {
        return "Reconnect offline trackers or gently rotate any awaiting a fresh reading.".into();
    }
    if !s.desktop_session && !s.can_capture_height() {
        return "Put on your headset for live calibration, or choose Desktop only in Settings."
            .into();
    }
    if s.audio_mode == AudioMode::Silent {
        "Stand tall and face forward. When prompted, bow and lift each knee twice.".into()
    } else {
        "Stand tall and face forward. After the tone, bow and lift each knee twice.".into()
    }
}

impl ChadApp {
    pub(super) fn neutral_for_mounting(&self, ui: &mut Ui, s: &Snapshot) {
        let can_start = ready_to_calibrate(s);
        let instruction = if can_start {
            "Stand tall and still, facing forward, for a neutral capture.".to_owned()
        } else {
            next_step(s)
        };
        small(ui, &instruction);
        let (feet, arms) = optional_assigned(s);
        if can_start && (feet || arms) {
            small(ui, calibration::optional_neutral(feet, arms));
        }
        if action(ui, "Capture neutral", can_start, Some(Icon::PersonStanding)).clicked() {
            self.handle.send(Command::Calibrate);
        }
    }

    pub(super) fn overview(&mut self, ui: &mut Ui, s: &Snapshot) {
        if self.expanded {
            self.preview(ui, s);
            return;
        }
        let (mut daily, mut preview) = split(
            ui,
            if compact(ui) {
                0.535
            } else if large(ui) {
                0.47
            } else {
                0.48
            },
        );
        let height = daily.available_height();
        scroller(&mut daily, "daily", |ui| {
            ui.spacing_mut().item_spacing.y = if large(ui) {
                14.
            } else if compact(ui) {
                6.
            } else {
                9.
            };
            panel(ui, |ui| {
                self.eye_height(ui, s);
                ui.add_space(if large(ui) { 12. } else { 2. });
                divider(ui);
                ui.add_space(if large(ui) { 9. } else { 0. });
                self.calibration_actions(ui, s);
            });
            if self.show_result(s) {
                self.result_notice(ui, s, false);
            }
            if let Some(note) = floor_mismatch_text(s.floor_mismatch_m) {
                hint(ui, &note, AMBER);
            }
            if !s.alignment_status.is_empty() {
                hint(ui, &s.alignment_status, AMBER);
            }
            ui.add_space(3.);
            let free = height - (ui.cursor().top() - ui.max_rect().top());
            self.tracker_summary(ui, s, free);
        });
        self.preview(&mut preview, s);
    }

    fn eye_height(&mut self, ui: &mut Ui, s: &Snapshot) {
        let big = large(ui);
        let narrow = ui.available_width() < 385.;
        let can_use = s.can_capture_height() && !calibration_active(s);
        let control_height = if big { 46. } else { 37. };
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = if narrow {
                5.
            } else if big {
                16.
            } else {
                10.
            };
            let title = ui
                .vertical(|ui| {
                    ui.spacing_mut().item_spacing.y = 2.;
                    let title = heading(ui, "Eye height");
                    small(ui, "Floor to eyes");
                    title
                })
                .inner;
            end(ui, |ui| {
                let label = if narrow { "Headset" } else { "Use headset" };
                let button = egui::Button::new((icon(Icon::Glasses, 20., TEXT), label))
                    .gap(7.)
                    .min_size(vec2(if big { 164. } else { 0. }, control_height));
                let help = if s.output_mode.ignores_headset() {
                    "Desktop only ignores the headset. Select Auto in Settings to capture height."
                } else {
                    "Wear the headset and wait for a fresh SteamVR pose to measure eye height."
                };
                let use_hmd = ui
                    .add_enabled(can_use, button)
                    .on_hover_text("Stand upright with your headset on. After 3 seconds, its height replaces your eye height. Check your floor first.")
                    .on_disabled_hover_text(help)
                    .clicked();
                let width = if big {
                    146.
                } else if narrow {
                    84.
                } else {
                    100.
                };
                if let Some(command) = self.height.input(ui, s, title.id, width, control_height) {
                    self.handle.send(command);
                }
                if use_hmd {
                    self.handle.send(Command::UseCurrentHeadsetHeight);
                }
            });
        });
        if self.height.invalid {
            ui.label(RichText::new("Height unchanged. Enter 80 to 250 cm.").color(AMBER));
        }
        if let Some(h) = s.hmd_standing_height_m.filter(|v| v.is_finite()) {
            let diff = h - s.height_m;
            let tolerance = s.calibration_height_tolerance_m;
            let mismatch =
                tolerance > 0. && diff.abs() > tolerance && !s.output_mode.ignores_headset();
            let explanation = if s.output_mode.ignores_headset() {
                "Ignored in Desktop only"
            } else if s.auto_eye_height {
                "Auto-adjust on live capture"
            } else {
                "Manual eye height"
            };
            ui.label(
                RichText::new(format!("Headset {:.1} cm  ·  {diff:+.1} cm  ·  {explanation}", h * 100., diff = diff * 100.))
                    .size(13.)
                    .color(if mismatch { AMBER } else { MUTED }),
            )
            .on_hover_text(format!(
                "Live neutral allows a difference of ±{:.1} cm. Stand upright and look forward. Change automatic height in Settings.",
                tolerance * 100.
            ));
            if mismatch {
                small(
                    ui,
                    &format!(
                        "Outside ±{:.1} cm. Stand upright, check the floor, then use the headset height if needed.",
                        tolerance * 100.
                    ),
                );
            }
        }
    }

    fn calibration_actions(&mut self, ui: &mut Ui, s: &Snapshot) {
        let count = ready(s);
        let can_start = ready_to_calibrate(s);
        let ski = s.calibration_method == CalibrationMethod::SkiPose;
        let (feet, arms) = optional_assigned(s);
        let big = large(ui);
        ui.horizontal(|ui| {
            heading(ui, "Calibration");
            end(ui, |ui| {
                let color = if count == REQUIRED { TEAL } else { MUTED };
                ui.label(RichText::new(format!("{count} of {REQUIRED} ready")).font(medium(if big { 19. } else { 14. })).color(color))
                    .on_hover_text("Chest, hip, both thighs and both calves need a usable reading. Firmware-held readings are estimates.");
                if count == REQUIRED {
                    ui.label(icon(Icon::CircleCheck, 20., color));
                }
            });
        });
        let instructions = if ski && can_start {
            "Stand upright and still for neutral, then hold a forward bend.".into()
        } else {
            next_step(s)
        };
        ui.label(
            RichText::new(&instructions)
                .size(if big { 18. } else { 14. })
                .color(MUTED),
        );
        if can_start && (feet || arms) {
            small(ui, calibration::optional_neutral(feet, arms));
            if ski {
                small(
                    ui,
                    "The bend solves the six required trackers. Use movement or Manual mounting for optional trackers.",
                );
            } else {
                small(ui, &calibration::optional_movement(feet, arms));
            }
        }
        if ski {
            self.ski_actions(ui, s, can_start);
        } else {
            let text = if s.direction_calibrated {
                "Recalibrate by movement"
            } else {
                "Calibrate by movement"
            };
            if action(ui, text, can_start, Some(Icon::PersonStanding))
                .on_disabled_hover_text(&instructions)
                .on_hover_text(if feet || arms {
                    "Experimental · 3-second countdown, then stand still before the bow. Optional trackers have extra time for movement. See Settings for calibration options."
                } else {
                    "Experimental · 3-second countdown, then stand still before the bow. Two slow squats also work instead of knee lifts. See Settings for calibration options."
                })
                .clicked()
            {
                self.handle.send(Command::CalibrateMotion);
            }
            if s.motion_move_available {
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .add_enabled(can_start, egui::Button::new("Retry movement"))
                        .on_hover_text("Keep the recent neutral pose. Stand where you were, facing the same direction. Movement begins in 3 seconds.")
                        .clicked()
                    {
                        self.handle.send(Command::CalibrateMotionMove);
                    }
                    small(ui, "Keeps the recent neutral pose.");
                });
            }
            if s.calibration_request.phase == CalibrationRequestPhase::TimedOut
                && s.calibration_request_kind == CalibrationRequestKind::MotionPose
                && link(ui, "Use the held ski pose instead").clicked()
            {
                self.handle
                    .send(Command::SetCalibrationMethod(CalibrationMethod::SkiPose));
            }
        }
        if feet || arms {
            optional_roster_ui(ui, s);
        }
        if s.calibrated && (s.direction_calibrated || s.can_undo_recovery) && !s.desktop_session {
            self.recovery_controls(ui, s);
        }
        if s.gesture_enabled && !s.gesture_status.is_empty() {
            small(ui, &format!("Last gesture · {}", s.gesture_status));
        }
    }

    fn ski_actions(&mut self, ui: &mut Ui, s: &Snapshot, can_start: bool) {
        if action(ui, "Capture neutral", can_start, Some(Icon::PersonStanding)).clicked() {
            self.handle.send(Command::Calibrate);
        }
        if action(
            ui,
            "Capture forward bend",
            can_start && s.motion_move_available,
            Some(Icon::Timer),
        )
        .on_disabled_hover_text("Capture a fresh neutral with all six locations first.")
        .clicked()
        {
            self.handle.send(Command::CalibrateForward);
        }
        small(
            ui,
            "Keep feet flat and parallel, knees forward, hips back. Lean forward without turning. Hold until the result.",
        );
        ui.collapsing("Ski pose guide", |ui| {
            super::calibration::draw_forward_bend_guide(ui);
            small(
                ui,
                "Keep facing the same direction as neutral. Your pelvis may tilt less than your chest. You have 10 seconds to settle after the countdown.",
            );
        });
        if link(ui, "Switch to movement calibration").clicked() {
            self.handle
                .send(Command::SetCalibrationMethod(CalibrationMethod::Movement));
        }
    }
}

/// Below this the floor offset is within normal standing variation.
const FLOOR_MISMATCH_NOTICE_M: f32 = 0.02;

/// Advice after a live neutral capture whose headset height disagrees with
/// the body model; `None` when absent, small or nonfinite.
pub(super) fn floor_mismatch_text(mismatch_m: Option<f32>) -> Option<String> {
    let mismatch = mismatch_m.filter(|m| m.is_finite() && m.abs() > FLOOR_MISMATCH_NOTICE_M)?;
    let cm = mismatch.abs() * 100.;
    let (relation, effect) = if mismatch > 0. {
        ("shorter", "feet will float above the floor")
    } else {
        ("taller", "feet will sink into the floor")
    };
    Some(format!(
        "Body model is {cm:.1} cm {relation} than your headset height at the last neutral capture, so your {effect}. Adjust eye height above, then calibrate again. If SteamVR's floor level is wrong, fix the floor instead."
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{ManualMountView, OptionalNeutralView};

    fn tracker(role: &str, usable: bool) -> TrackerView {
        TrackerView {
            id: format!("synthetic-{role}"),
            role: Some(role.into()),
            eligible_for_calibration: usable,
            device_packet_age_seconds: Some(0.),
            ..Default::default()
        }
    }

    #[test]
    fn calibration_roster_lists_required_and_assigned_optional_roles() {
        let s = Snapshot {
            receiver_available: true,
            trackers: vec![
                tracker("chest", true),
                tracker("hip", false),
                tracker("left_foot", true),
                tracker("right_upper_arm", true),
            ],
            neutral_optional_blockers: vec![OptionalNeutralView {
                role: "right_upper_arm".into(),
                reason: "Right upper arm is moving".into(),
            }],
            neutral_optional_skipped: vec![OptionalNeutralView {
                role: "left_foot".into(),
                reason: "Left foot data is stale".into(),
            }],
            ..Default::default()
        };
        let rows = calibration_roster(&s);
        assert_eq!(rows.len(), REQUIRED + 2);
        let row = |label: &str| rows.iter().find(|row| row.label == label).unwrap();
        assert!(row("Chest").ready && !row("Chest").optional);
        assert_eq!(row("Hip").detail, "no usable reading");
        assert_eq!(row("Left thigh").detail, "unassigned");
        assert!(!row("Left thigh").ready);
        let foot = row("Left foot");
        assert!(foot.optional && foot.ready);
        assert_eq!(foot.skipped_last, Some("Left foot data is stale"));
        let arm = row("Right upper arm");
        assert!(arm.optional && arm.usable && !arm.ready && arm.skipped_last.is_none());
        assert_eq!(arm.detail, "Right upper arm is moving");
        assert!(rows.iter().all(|row| row.label != "Right foot"));
    }

    #[test]
    fn optional_summary_separates_assignments_usable_readings_and_confirmed_directions() {
        let mut s = Snapshot {
            receiver_available: true,
            trackers: vec![tracker("chest", true)],
            ..Default::default()
        };
        assert_eq!(optional_summary(&calibration_roster(&s)), None);
        assert_eq!(optional_assigned(&s), (false, false));
        s.trackers.push(tracker("left_foot", true));
        s.assignments
            .insert("right_upper_arm".into(), "offline".into());
        s.manual_mounts.push(ManualMountView {
            role: "right_upper_arm".into(),
            confirmed: true,
            ..Default::default()
        });
        assert_eq!(optional_assigned(&s), (true, true));
        let rows = calibration_roster(&s);
        let offline = rows.iter().find(|r| r.label == "Right upper arm").unwrap();
        assert!(offline.confirmed && !offline.usable && !offline.ready);
        assert_eq!(offline.detail, "offline");
        assert_eq!(
            optional_summary(&rows).as_deref(),
            Some("Optional · 2/4 assigned · 1 usable · 1 confirmed")
        );
    }

    #[test]
    fn stale_confirmed_optional_tracker_never_blocks_six_usable_readings() {
        let mut s = Snapshot {
            receiver_available: true,
            desktop_session: true,
            trackers: Role::CORE
                .into_iter()
                .map(|r| tracker(model::role_id(r), true))
                .collect(),
            ..Default::default()
        };
        s.trackers.push(tracker("right_foot", false));
        for tracker in &s.trackers {
            s.assignments
                .insert(tracker.role.clone().unwrap(), tracker.id.clone());
        }
        s.manual_mounts.push(ManualMountView {
            role: "right_foot".into(),
            confirmed: true,
            ..Default::default()
        });
        s.neutral_optional_blockers.push(OptionalNeutralView {
            role: "right_foot".into(),
            reason: "Right foot is stale".into(),
        });
        assert!(ready_to_calibrate(&s));
        assert!(next_step(&s).contains("bow"));
        s.trackers[0].transport_invalidated = true;
        assert!(!ready_to_calibrate(&s));
        assert!(!calibration_roster(&s)[0].ready);
        s.trackers[0].transport_invalidated = false;
        s.trackers[0].device_packet_age_seconds = Some(2.);
        assert!(!ready_to_calibrate(&s));
    }
}
