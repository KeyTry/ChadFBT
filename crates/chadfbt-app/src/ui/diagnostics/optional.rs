//! Per-role heading feedback shared by the estimator controls and Diagnostics.
use super::*;
use crate::model::role_label;
use crate::ui::overview::optional_assigned;

pub(in crate::ui) fn optional_heading_diagnostics(ui: &mut Ui, s: &Snapshot) {
    let lines = optional_heading_lines(s);
    if lines.is_empty() {
        return;
    }
    ui.label(RichText::new("Optional heading activity").font(medium(16.)))
        .on_hover_text("Residual measures the ankle hinge mismatch in degrees or the elbow’s distance from the expected forearm length in centimetres. Total is the heading change since calibration. These describe model consistency only.");
    for line in lines {
        small(ui, &line.text);
        for text in line.badges {
            ui.label(RichText::new(text).font(medium(14.)).color(
                if text == "Anchoring the shin" {
                    TEAL
                } else {
                    AMBER
                },
            ));
        }
    }
}

/// Plain words for an `OptionalHeadingDiagnostic::status` key; an unknown
/// key is shown as it is.
fn optional_heading_status_text(key: &str) -> &str {
    match key {
        "disabled" => "off",
        "not_calibrated" => "not calibrated by movement yet",
        "stale_or_missing_inputs" => "waiting for fresh data",
        "firmware_held_input_is_not_new_motion_evidence" => {
            "paused · tracker reports a held orientation"
        }
        "invalid_geometry" => "paused · geometry unusable this frame",
        "poor_joint_axis_geometry" => "paused · ankle axis too steep to compare",
        "high_acceleration_constraint_unreliable" => "paused · moving too hard to trust",
        "within_anatomical_deadband" => "agrees with the shin",
        "holding_planted_heading" => "planted · heading held",
        "settling_anchor" => "planted · settling",
        "anchoring_calf" => "planted · anchoring the shin",
        "reacquiring_heading" => "re-aligning to the shin",
        "experimental_hinge_correction" => "slowly turning toward the shin",
        "waiting_for_next_frame" => "waiting for the next frame",
        "no_hand_anchor" => "waiting for a tracked hand",
        "hand_at_rest_not_trusted" => "hand at rest · correction paused",
        "hand_out_of_reach" => "hand out of reach · correction paused",
        "large_residual_hand_or_mounting_ambiguous" => "elbow far from the hand",
        "reacquiring_large_residual" => "re-aligning toward the hand",
        "within_deadband" => "agrees with the hand",
        "poor_geometry" => "arm pose says nothing about heading",
        "experimental_hand_correction" => "slowly turning toward the hand",
        other => other,
    }
}

/// One optional tracker's diagnostics line plus its badges.
#[derive(Debug, PartialEq)]
struct OptionalHeadingLine {
    text: String,
    badges: Vec<&'static str>,
}

fn optional_heading_lines(s: &Snapshot) -> Vec<OptionalHeadingLine> {
    let mut lines = Vec::new();
    for d in &s.estimator.optional_heading {
        let foot = matches!(d.role, Role::LeftFoot | Role::RightFoot);
        let residual = if d.residual == 0.0 || !d.residual.is_finite() {
            "n/a".to_owned()
        } else if foot {
            format!("{:+.1}°", d.residual)
        } else {
            format!("{:+.1} cm", d.residual)
        };
        let total = if d.total_degrees.is_finite() {
            format!("{:+.1}°", d.total_degrees)
        } else {
            "n/a".to_owned()
        };
        let mut badges = Vec::new();
        if d.guarded {
            badges.push(if foot {
                "Using inferred foot"
            } else {
                "Elbow disagrees with hand"
            });
        }
        if d.anchored {
            badges.push("Anchoring the shin");
        }
        lines.push(OptionalHeadingLine {
            text: format!(
                "{} · {} · residual {residual} · total {total}",
                role_label(d.role),
                optional_heading_status_text(&d.status)
            ),
            badges,
        });
    }
    let (feet, _) = optional_assigned(s);
    if feet && s.estimator_settings.foot_anchor && s.estimator_settings.stance_heading {
        let ankle = &s.estimator.stance.priors.ankle;
        let side = |p: &tracking_core::stance_heading::PriorDiagnostic| {
            format!(
                "{}{} updates",
                if p.active { "active · " } else { "" },
                p.updates
            )
        };
        lines.push(OptionalHeadingLine {
            text: format!(
                "Ankle prior (stance filter) · L {} · R {}",
                side(&ankle[0]),
                side(&ankle[1])
            ),
            badges: Vec::new(),
        });
    }
    lines
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::EstimatorSettings;

    fn tracker(id: &str, role: &str, fresh: bool) -> TrackerView {
        TrackerView {
            id: id.into(),
            role: Some(role.into()),
            eligible_for_calibration: fresh,
            ..Default::default()
        }
    }

    #[test]
    fn every_optional_heading_status_key_has_plain_words() {
        // Every snake_case string literal in the core module (excluding serde
        // attribute lines) is a status key.
        let source = include_str!("../../../../tracking-core/src/optional_heading.rs");
        let keys: Vec<&str> = source
            .lines()
            .filter(|line| !line.trim_start().starts_with("#["))
            .flat_map(|line| line.split('"').skip(1).step_by(2))
            .filter(|t| !t.is_empty() && t.chars().all(|c| c.is_ascii_lowercase() || c == '_'))
            .collect();
        assert!(keys.len() >= 15, "{keys:?}");
        for key in keys {
            let text = optional_heading_status_text(key);
            assert_ne!(text, key, "no plain words for {key}");
            assert!(!text.contains('_'), "{text}");
        }
        assert_eq!(optional_heading_status_text("some_new_key"), "some_new_key");
    }

    #[test]
    fn optional_heading_lines_show_units_badges_and_the_ankle_prior() {
        use tracking_core::optional_heading::OptionalHeadingDiagnostic;
        let diagnostic =
            |role, status: &str, residual, guarded, anchored| OptionalHeadingDiagnostic {
                role,
                status: status.into(),
                residual,
                applied_degrees: 0.0,
                total_degrees: 1.5,
                guarded,
                anchored,
            };
        let mut s = Snapshot {
            trackers: vec![tracker("a", "chest", true)],
            ..Default::default()
        };
        assert!(optional_heading_lines(&s).is_empty());
        s.trackers.push(tracker("b", "left_foot", true));
        s.trackers.push(tracker("c", "right_upper_arm", true));
        s.estimator_settings = EstimatorSettings::default();
        s.estimator.optional_heading = vec![
            diagnostic(Role::LeftFoot, "anchoring_calf", 2.0, false, true),
            diagnostic(Role::RightFoot, "reacquiring_heading", -30.0, true, false),
            diagnostic(
                Role::RightUpperArm,
                "large_residual_hand_or_mounting_ambiguous",
                30.0,
                true,
                false,
            ),
            diagnostic(Role::LeftUpperArm, "disabled", 0.0, false, false),
        ];
        s.estimator.stance.priors.ankle[0].updates = 7;
        s.estimator.stance.priors.ankle[0].active = true;
        let lines = optional_heading_lines(&s);
        assert_eq!(lines.len(), 5);
        assert_eq!(
            lines[0].text,
            "Left foot · planted · anchoring the shin · residual +2.0° · total +1.5°"
        );
        assert_eq!(lines[0].badges, vec!["Anchoring the shin"]);
        assert_eq!(lines[1].badges, vec!["Using inferred foot"]);
        assert!(
            lines[2].text.contains("residual +30.0 cm"),
            "{}",
            lines[2].text
        );
        assert_eq!(lines[2].badges, vec!["Elbow disagrees with hand"]);
        assert!(
            lines[3].text.contains("off · residual n/a"),
            "{}",
            lines[3].text
        );
        assert_eq!(
            lines[4].text,
            "Ankle prior (stance filter) · L active · 7 updates · R 0 updates"
        );
        // Without the stance filter the ankle prior cannot act: not shown.
        s.estimator_settings.stance_heading = false;
        assert_eq!(optional_heading_lines(&s).len(), 4);
        s.estimator.optional_heading[0].total_degrees = f32::NAN;
        assert!(optional_heading_lines(&s)[0].text.ends_with("total n/a"));
    }
}
