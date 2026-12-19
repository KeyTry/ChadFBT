//! Calibration, manual recovery confirmation and results belong to the window,
//! even if a gesture starts the request from a different page.
use super::*;
use crate::{
    calibration_request::{MOVE_OPTIONAL_LAST_CALL_SECS, MOVE_WINDOW_OPTIONAL_SECS},
    model::role_label,
    voice_prompts,
};
use CalibrationRequestKind as Kind;
use CalibrationRequestPhase as Phase;

fn dialog(id: &str) -> egui::Modal {
    egui::Modal::new(egui::Id::unique(id))
        .frame(panel_frame(24))
        .backdrop_color(Color32::from_black_alpha(172))
}

fn recovery_allowed(s: &Snapshot) -> bool {
    s.calibrated
        && s.direction_calibrated
        && !s.desktop_session
        && !s.calibration_preview
        && s.can_capture_height()
        && s.receiver_available
        && !calibration_active(s)
        && !s.recovery_pending
}

fn request_name(kind: Kind) -> &'static str {
    match kind {
        Kind::StandingHeight => "Headset height",
        Kind::MotionPose => "Movement calibration",
        Kind::NeutralPose => "Neutral pose",
        Kind::ForwardPose => "Forward bend",
    }
}

pub(super) fn optional_neutral(feet: bool, arms: bool) -> &'static str {
    match (feet, arms) {
        (true, true) => "Keep feet flat and pointing straight ahead, arms relaxed at your sides.",
        (true, false) => "Keep feet flat and pointing straight ahead.",
        (false, true) => "Keep arms relaxed at your sides.",
        (false, false) => "",
    }
}

pub(super) fn optional_movement(feet: bool, arms: bool) -> String {
    let mut steps = Vec::new();
    if feet {
        steps.push("During each knee lift, let your foot hang relaxed with toes pointing down.");
    }
    if arms {
        steps.push(
            "Then stand upright and raise both arms straight forward to shoulder height twice.",
        );
    }
    steps.join(" ")
}

/// A neutral capture can leave out an assigned optional tracker. Only ask
/// for the movements that the current calibration can actually use.
fn movement_instructions(status: Option<&MotionCalibrationStatus>) -> String {
    let (feet, arms) = overview::optional_groups(|role| {
        status.is_some_and(|m| m.optional_segments.iter().any(|seg| seg.role == role))
    });
    let mut instructions = "Bow forward once, then lift each knee twice".to_owned();
    if !feet {
        instructions.push_str(" or do two slow squats");
    }
    instructions.push_str(". Keep your knees pointing forward and avoid twisting.");
    if feet || arms {
        instructions.push(' ');
        instructions.push_str(&optional_movement(feet, arms));
    }
    instructions
}

fn movement_timing(s: &Snapshot) -> String {
    let elapsed = s.motion_elapsed_secs;
    let Some(status) = s
        .motion_calibration
        .as_ref()
        .filter(|m| !m.optional_segments.is_empty())
    else {
        return format!(
            "{elapsed:.1} s of movement. Finishes automatically once all six locations stay ready."
        );
    };
    let progress = format!("{elapsed:.1} of {MOVE_WINDOW_OPTIONAL_SECS:.0} s");
    if status.ready && !status.optional_ready() {
        format!(
            "{progress} · Six required trackers ready. Keep working on the optional movements. If the six stay ready, calibration can finish without the rest in the final {MOVE_OPTIONAL_LAST_CALL_SECS:.0} s."
        )
    } else {
        format!("{progress} · Finishes early once all participating trackers stay ready.")
    }
}

impl ChadApp {
    pub(super) fn dialogs(&mut self, ctx: &egui::Context, s: &Snapshot) {
        if calibration_active(s) {
            let request = &s.calibration_request;
            let cancel = dialog("capture")
                .show(ctx, |ui| {
                    ui.set_width(520.);
                    ui.horizontal(|ui| {
                        heading(ui, request_name(s.calibration_request_kind));
                        end(ui, |ui| {
                            small(ui, "Output paused");
                        });
                    });
                    divider(ui);
                    let (title, color) = match request.phase {
                        Phase::Moving => ("Move now", TEAL),
                        Phase::WaitingStable => ("Checking your pose", AMBER),
                        _ => ("Get ready", LINK),
                    };
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(title).font(bold(29.)).color(color));
                        end(ui, |ui| {
                            ui.label(
                                RichText::new(format!("{:.0} s", request.seconds_remaining.ceil()))
                                    .font(bold(29.))
                                    .color(color),
                            );
                        });
                    });
                    // Do not scroll the clock or Cancel out of reach, even on a
                    // small screen when the worker reports several blockers.
                    egui::ScrollArea::vertical()
                        .id_salt(("capture", request.request_id, request.phase as u8))
                        .max_height((ctx.content_rect().height() - 260.).max(110.))
                        .show(ui, |ui| {
                            ui.set_width(ui.available_width());
                            let silent = s.audio_mode == crate::audio_cues::AudioMode::Silent;
                            let details = if request.phase == Phase::Moving {
                                movement_instructions(s.motion_calibration.as_ref())
                            } else if silent {
                                request
                                    .message
                                    .replace("after the next tone", "when the screen says Move now")
                                    .replace("After the tone", "When the screen says Move now")
                            } else {
                                request.message.clone()
                            };
                            ui.label(RichText::new(details).size(17.));
                            if request.phase == Phase::Moving {
                                small(ui, &movement_timing(s));
                                if !s.neutral_optional_skipped.is_empty() {
                                    let skipped = s
                                        .neutral_optional_skipped
                                        .iter()
                                        .map(|b| body_role_label(&b.role))
                                        .collect::<Vec<_>>()
                                        .join(", ");
                                    small(ui, &format!("Skipped at neutral · {skipped}"));
                                }
                                motion_progress(ui, s);
                            } else if matches!(
                                s.calibration_request_kind,
                                Kind::NeutralPose | Kind::MotionPose
                            ) {
                                let (feet, arms) = overview::optional_assigned(s);
                                if feet || arms {
                                    small(ui, optional_neutral(feet, arms));
                                }
                            } else if s.calibration_request_kind == Kind::ForwardPose {
                                draw_forward_bend_guide(ui);
                            }
                        });
                    divider(ui);
                    ui.button("Cancel capture").clicked()
                })
                .inner;
            if cancel || ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape))
            {
                self.handle.send(Command::CancelCalibration);
            }
        } else if self.confirmation == Some(Confirmation::Recover) {
            let response = dialog("heading").show(ctx, |ui| {
                ui.set_width(410.);
                heading(ui, "Recover heading");
                ui.label("Stand upright and still, with your head and torso facing forward together. Recovery checks your pose and keeps your mounting adjustments.");
                if !recovery_allowed(s) {
                    hint(
                        ui,
                        if s.recovery_pending {
                            "Already checking your pose."
                        } else {
                            "Wear your headset and finish live calibration before recovering heading."
                        },
                        AMBER,
                    );
                }
                if primary(ui, "I'm upright and still · Recover", recovery_allowed(s)).clicked() {
                    self.handle.send(Command::RequestRecovery);
                    return true;
                }
                ui.button("Cancel").clicked()
            });
            if response.inner || response.should_close() {
                self.confirmation = None;
            }
        } else if self.confirmation == Some(Confirmation::ClearCalibration) {
            let response = dialog("clear").show(ctx, |ui| {
                ui.set_width(380.);
                heading(ui, "Clear calibration?");
                ui.label("Live tracking will stop until you calibrate again. Your tracker assignments and eye height will stay.");
                ui.horizontal(|ui| {
                    if ui.button("Cancel").clicked() {
                        return true;
                    }
                    if ui.button(RichText::new("Clear calibration").color(RED)).clicked() {
                        self.handle.send(Command::ClearCalibration);
                        return true;
                    }
                    false
                })
                .inner
            });
            if response.inner || response.should_close() {
                self.confirmation = None;
            }
        }
    }

    pub(super) fn recovery_controls(&mut self, ui: &mut Ui, s: &Snapshot) {
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(recovery_allowed(s), egui::Button::new("Recover heading"))
                .on_disabled_hover_text(
                    "Requires live calibration, a fresh headset pose and no pending request.",
                )
                .clicked()
            {
                self.confirmation = Some(Confirmation::Recover);
            }
            if s.can_undo_recovery
                && ui
                    .add_enabled(
                        !calibration_active(s) && !s.recovery_pending,
                        egui::Button::new("Undo recovery"),
                    )
                    .on_hover_text(
                        "Remove the last recovery adjustment, preserving subsequent corrections.",
                    )
                    .clicked()
            {
                self.handle.send(Command::UndoRecovery);
            }
        });
        if !s.recovery.is_empty() {
            small(ui, &s.recovery);
        }
    }

    pub(super) fn show_result(&self, s: &Snapshot) -> bool {
        matches!(
            s.calibration_request.phase,
            Phase::Captured | Phase::TimedOut | Phase::Cancelled
        ) && self.dismissed_result != Some(s.calibration_request.request_id)
    }

    pub(super) fn result_notice(&mut self, ui: &mut Ui, s: &Snapshot, compact: bool) {
        let r = &s.calibration_request;
        let (state, color) = match r.phase {
            Phase::Captured => ("complete", TEAL),
            Phase::Cancelled => ("cancelled", MUTED),
            _ => ("timed out", AMBER),
        };
        egui::Frame::new()
            .fill(PANEL)
            .inner_margin(12)
            .corner_radius(10)
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!(
                            "{} {state}",
                            request_name(s.calibration_request_kind)
                        ))
                        .font(medium(16.))
                        .color(color),
                    );
                    end(ui, |ui| {
                        if icon_button(ui, Icon::X, "Dismiss result", None).clicked() {
                            self.dismissed_result = Some(r.request_id);
                        }
                        if compact && link(ui, "View on Overview").clicked() {
                            self.navigate(Page::Overview);
                        }
                    });
                });
                if !compact {
                    small(ui, &r.message);
                    if s.motion_calibration.is_some() {
                        ui.collapsing("Movement details", |ui| motion_progress(ui, s));
                    }
                }
            });
    }
}

pub(super) fn limits_detail(preview: bool) -> &'static str {
    if preview {
        "Movement calibration assumes each tracker moves forward and back in one plane. In desktop preview: a sideways lean of the torso or a leg looks exactly like a different tracker direction and cannot be detected. Knees or toes pointing outward during squats bias the leg directions by several degrees, and nothing corrects this afterwards in desktop preview. Turning during the movement is detected; swapped trackers are only suspected. Validated on synthetic data only, not on a worn body."
    } else {
        "Movement calibration assumes each tracker moves forward and back in one plane. A sideways leg movement looks like a different tracker direction; only a sideways torso lean is exposed, by the headset's movement. Knees or toes pointing outward during squats bias the leg directions by several degrees; with the headset, the stance heading filter (if enabled) refines this while you move afterwards. Turning during the movement is detected; swapped trackers are only suspected. Validated on synthetic data only, not on a worn body."
    }
}

fn reference_name(reference: MotionReference) -> &'static str {
    match reference {
        MotionReference::HeadsetYaw => "head direction at neutral",
        MotionReference::Fused => "both combined",
        MotionReference::NeckDisplacement => "neck movement",
    }
}

/// Headset forward diagnostics (live mode only).
fn headset_forward_text(status: &MotionCalibrationStatus) -> Option<String> {
    let headset = status.headset.as_ref()?;
    let used = reference_name(status.selected_reference);
    Some(match headset.difference_from_yaw_radians {
        Some(difference) if headset.available => format!(
            "Headset forward: neck movement points {:+.1}° from the head direction at neutral (±{:.0}°){}; using {used}.",
            difference.to_degrees(),
            headset
                .displacement_sigma_radians
                .unwrap_or(0.)
                .to_degrees(),
            if headset.disagreement_flagged {
                ", too far apart to combine"
            } else {
                ""
            },
        ),
        _ => format!(
            "Headset forward: {}; using {used}.",
            headset
                .reason
                .as_deref()
                .unwrap_or("neck movement not measured yet")
        ),
    })
}

/// Per-segment progress rows, warnings and (live) headset diagnostics.
fn motion_progress(ui: &mut egui::Ui, s: &Snapshot) {
    let Some(status) = &s.motion_calibration else {
        return;
    };
    let bar_width = if ui.available_width() < 410. {
        54.
    } else {
        90.
    };
    egui::Grid::new("motion_calibration_rows")
        .num_columns(3)
        .spacing(egui::vec2(8., 4.))
        .show(ui, |ui| {
            let rows = status
                .segments
                .iter()
                .map(|seg| (seg, false))
                .chain(status.optional_segments.iter().map(|seg| (seg, true)));
            for (segment, optional) in rows {
                ui.label(RichText::new(role_label(segment.role)).small());
                let progress = if segment.progress.is_finite() {
                    segment.progress.clamp(0., 1.)
                } else {
                    0.
                };
                ui.add(
                    egui::ProgressBar::new(progress)
                        .desired_width(bar_width)
                        .desired_height(10.)
                        .fill(if segment.ready {
                            TEAL
                        } else if optional {
                            MUTED
                        } else {
                            AMBER
                        }),
                );
                let detail = segment
                    .blockers
                    .first()
                    .map_or("Ready.", |blocker| blocker.message.as_str());
                let hint = voice_prompts::segment_hint(segment);
                ui.add(
                    egui::Label::new(
                        RichText::new(if optional {
                            format!("optional · {hint}")
                        } else {
                            hint
                        })
                        .small()
                        .color(if segment.ready { TEAL } else { MUTED }),
                    )
                    .wrap(),
                )
                .on_hover_text(detail);
                ui.end_row();
            }
        });
    for blocker in &status.blockers {
        if blocker.gate != MotionGate::NotStarted {
            hint(ui, &blocker.message, AMBER);
        }
    }
    let mut shown = Vec::new();
    for warning in &status.warnings {
        // The headset disagreement is a live-mode diagnostic; body turns are
        // already shown as a calibration-wide blocker.
        let skip = (s.desktop_session && warning.kind == MotionWarningKind::HeadsetDisagreement)
            || (warning.kind == MotionWarningKind::BodyTurn
                && status
                    .blockers
                    .iter()
                    .any(|b| b.gate == MotionGate::BodyTurn));
        if skip || shown.contains(&warning.message) {
            continue;
        }
        let title = match warning.kind {
            MotionWarningKind::BodyTurn => "Turned during the procedure",
            MotionWarningKind::SuspectedThighCalfSwap => "Thigh and calf trackers may be swapped",
            MotionWarningKind::SuspectedLeftRightSwap => "Left and right trackers may be swapped",
            MotionWarningKind::KneeHyperextension => "Knee would bend backward",
            MotionWarningKind::KneeAxisMismatch => "Thigh and calf bend in different directions",
            MotionWarningKind::SignFromKneeRule => "Direction chosen from the knee's bend",
            MotionWarningKind::HeadsetDisagreement => {
                "Head and torso may not have faced the same way"
            }
        };
        hint(ui, &format!("{title}. {}", warning.message), AMBER);
        shown.push(warning.message.clone());
    }
    if !s.desktop_session
        && let Some(text) = headset_forward_text(status)
    {
        small(ui, &text);
    }
}

// A side-view guide only: capture still relies on the user to adopt the pose.
pub(super) fn draw_forward_bend_guide(ui: &mut egui::Ui) {
    let (rect, response) =
        ui.allocate_exact_size(egui::vec2(ui.available_width(), 130.), Sense::hover());
    response.widget_info(|| {
        egui::WidgetInfo::labeled(
            egui::Role::Image,
            ui.is_enabled(),
            "Side view of a shallow forward skiing pose: feet flat, knees forward, hips back, torso leaning forward.",
        )
    });
    let p = ui.painter();
    p.rect_filled(rect, 8, CARD);
    let point = |x: f32, y: f32| rect.left_top() + egui::vec2(x * rect.width(), y * rect.height());
    let head = point(0.52, 0.17);
    let shoulder = point(0.49, 0.30);
    let hip = point(0.39, 0.60);
    let knee = point(0.52, 0.72);
    let ankle = point(0.47, 0.90);
    let toe = point(0.59, 0.90);
    p.line_segment(
        [point(0.23, 0.91), point(0.75, 0.91)],
        Stroke::new(1., MUTED),
    );
    p.circle_stroke(head, 7., Stroke::new(3., TEAL));
    for (a, b) in [(shoulder, hip), (hip, knee), (knee, ankle), (ankle, toe)] {
        p.line_segment([a, b], Stroke::new(4., TEAL));
    }
    p.line_segment([shoulder, point(0.47, 0.55)], Stroke::new(3., MUTED));
    p.arrow(
        point(0.66, 0.27),
        egui::vec2(rect.width() * 0.15, 0.),
        Stroke::new(2., AMBER),
    );
    p.text(
        point(0.65, 0.11),
        egui::Align2::LEFT_TOP,
        "FORWARD",
        FontId::proportional(10.),
        AMBER,
    );
    p.text(
        point(0.05, 0.12),
        egui::Align2::LEFT_TOP,
        "SIDE VIEW",
        FontId::proportional(10.),
        MUTED,
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use tracking_core::motion_calibration::MotionCalibrator;

    fn status_with_roles(roles: &[Role]) -> MotionCalibrationStatus {
        let mut status = MotionCalibrator::new(Default::default()).unwrap().status();
        for role in roles {
            let mut segment = status.segments[0].clone();
            segment.role = *role;
            status.optional_segments.push(segment);
        }
        status
    }

    #[test]
    fn optional_instructions_follow_registered_roles_after_neutral() {
        assert_eq!(role_label(Role::LeftUpperArm), "Left upper arm");
        assert_eq!(role_label(Role::RightFoot), "Right foot");
        assert!(optional_neutral(false, false).is_empty());
        assert!(optional_movement(false, false).is_empty());
        assert!(optional_neutral(true, false).contains("pointing straight ahead"));
        assert!(optional_neutral(false, true).contains("arms relaxed"));

        let instructions = |roles: &[Role]| movement_instructions(Some(&status_with_roles(roles)));
        let core = instructions(&[]);
        assert_eq!(core, movement_instructions(None));
        assert!(core.contains("squats") && !core.contains("toes") && !core.contains("arms"));
        let feet = instructions(&[Role::RightFoot]);
        assert!(feet.contains("toes pointing down"));
        assert!(!feet.contains("arms") && !feet.contains("squats"));
        let arms = instructions(&[Role::LeftUpperArm]);
        assert!(arms.contains("stand upright and raise both arms straight forward"));
        assert!(arms.contains("shoulder height twice") && !arms.contains("toes"));
        let both = instructions(&[Role::LeftFoot, Role::RightUpperArm]);
        assert!(both.contains("toes pointing down") && both.contains("raise both arms"));
    }

    #[test]
    fn movement_timing_only_promises_a_six_tracker_finish_when_the_core_is_ready() {
        let mut s = Snapshot {
            motion_calibration: Some(status_with_roles(&[])),
            ..Default::default()
        };
        assert!(movement_timing(&s).contains("all six"));
        s.motion_calibration = Some(status_with_roles(&[Role::LeftFoot]));
        assert!(movement_timing(&s).contains(&format!("of {MOVE_WINDOW_OPTIONAL_SECS:.0} s")));
        assert!(!movement_timing(&s).contains("without the rest"));
        s.motion_calibration.as_mut().unwrap().ready = true;
        let waiting = movement_timing(&s);
        assert!(waiting.contains("without the rest"));
        assert!(waiting.contains(&format!("final {MOVE_OPTIONAL_LAST_CALL_SECS:.0} s")));
        s.motion_calibration.as_mut().unwrap().optional_segments[0].ready = true;
        assert!(!movement_timing(&s).contains("without the rest"));
    }
}
