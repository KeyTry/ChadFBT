//! The everyday path stays in one view. A transport connection, a saved
//! binding and a usable orientation are deliberately separate conditions.
use super::*;
use crate::audio_cues::AudioMode;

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

// A previously confirmed optional tracker also participates in the
// worker's neutral gate. A plain uncalibrated spare does not.
fn unavailable_optional(s: &Snapshot) -> Option<&str> {
    s.manual_mounts.iter().find_map(|mount| {
        let name = mount.role.as_str();
        (mount.required_for_neutral
            && ROLES[REQUIRED..].iter().any(|(key, _)| *key == name)
            && !s
                .trackers
                .iter()
                .any(|t| t.role.as_deref() == Some(name) && usable_reading(s, t)))
        .then_some(name)
    })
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
    if let Some(role) = unavailable_optional(s) {
        return format!(
            "Reconnect {} or unassign it in Trackers before capturing neutral.",
            body_role_label(role)
        );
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
        let can_start = ready_to_calibrate(s) && unavailable_optional(s).is_none();
        let instruction = if can_start {
            "Stand tall and still, facing forward, for a neutral capture.".to_owned()
        } else {
            next_step(s)
        };
        small(ui, &instruction);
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
        let eligible = ready_to_calibrate(s);
        let ski = s.calibration_method == CalibrationMethod::SkiPose;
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
        let can_start = eligible && unavailable_optional(s).is_none();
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
        if ski {
            self.ski_actions(ui, s, eligible, can_start);
        } else {
            let text = if s.direction_calibrated {
                "Recalibrate by movement"
            } else {
                "Calibrate by movement"
            };
            if action(ui, text, can_start, Some(Icon::PersonStanding))
                .on_disabled_hover_text(&instructions)
                .on_hover_text("Experimental · 3-second countdown, then stand still before the bow. Two slow squats also work instead of knee lifts. See Settings for calibration options.")
                .clicked()
            {
                self.handle.send(Command::CalibrateMotion);
            }
            if s.motion_move_available {
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .add_enabled(eligible, egui::Button::new("Retry movement"))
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
        if s.calibrated && (s.direction_calibrated || s.can_undo_recovery) && !s.desktop_session {
            self.recovery_controls(ui, s);
        }
        if s.gesture_enabled && !s.gesture_status.is_empty() {
            small(ui, &format!("Last gesture · {}", s.gesture_status));
        }
    }

    fn ski_actions(&mut self, ui: &mut Ui, s: &Snapshot, eligible: bool, can_start: bool) {
        if action(ui, "Capture neutral", can_start, Some(Icon::PersonStanding)).clicked() {
            self.handle.send(Command::Calibrate);
        }
        if action(
            ui,
            "Capture forward bend",
            eligible && s.motion_move_available,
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
