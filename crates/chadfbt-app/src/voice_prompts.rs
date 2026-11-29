//! Spoken guidance wording (pure). One table maps movement-calibration
//! blockers to short instructions so the UI can reuse the same words. Every
//! phrase is meant to be spoken in under about three seconds.
use tracking_core::{
    Role,
    motion_calibration::{MotionCalibrationStatus, MotionGate, MotionSegmentStatus},
};

pub const CALIBRATION_START: &str = "Calibration. Stand straight and still.";
pub const CALIBRATION_MOVE_ONLY_START: &str = "Get ready to move, facing the same way.";
pub const CALIBRATION_MOVE: &str = "Now bow forward, then lift each knee twice.";
pub const CALIBRATION_COMPLETE: &str = "Calibration complete.";
pub const CALIBRATION_CANCELLED: &str = "Calibration cancelled.";
pub const NEUTRAL_START: &str = "Stand straight and still.";
pub const SKI_POSE_START: &str = "Take the skiing pose and hold it.";
pub const HEIGHT_START: &str = "Stand up straight and look ahead.";
pub const CAPTURED: &str = "Captured.";
pub const RECOVERY_REQUESTED: &str = "Resetting heading. Hold still, facing forward.";
pub const RECOVERY_APPLIED: &str = "Heading reset.";
pub const RECOVERY_NEEDS_CALIBRATION: &str =
    "Heading reset needs a live calibration first. Triple tap to calibrate.";
pub const RECOVERY_RETRY: &str = "Stand still and face forward, then double tap again.";
pub const TEST_SOUND: &str = "Voice test. This is how calibration prompts will sound.";
/// A desktop calibration is about to be carried over to the headset.
pub const HEADSET_FOUND_ALIGN: &str = "Headset found. Stand straight and look ahead.";
pub const ALIGNED: &str = "Aligned.";
/// Prefixed to the next calibration prompt after a large automatic eye-height change.
pub const HEIGHT_UPDATED: &str = "Height updated.";

/// Spoken once when headset tracking resumes after a long gap (SteamVR
/// restarted, headset idle) with the calibration kept.
pub fn tracking_resumed(gestures: bool) -> &'static str {
    if gestures {
        "Tracking resumed. If the body faces the wrong way, double tap to reset heading."
    } else {
        "Tracking resumed. If the body faces the wrong way, reset heading in the app."
    }
}

/// Spoken when an assigned tracker rebooted and the calibration was cleared.
pub fn tracker_restarted(gestures: bool) -> &'static str {
    if gestures {
        "A tracker restarted. Triple tap to calibrate."
    } else {
        "A tracker restarted. Calibrate again in the app."
    }
}

/// Spoken when a tracker assigned to an optional role restarted; the rest
/// of the calibration is kept. `realigns`: the foot heading correction is on,
/// so a foot re-acquires its heading by itself.
pub fn optional_tracker_restarted(role: Role, realigns: bool) -> String {
    let (part, _, label) = part_and_side(role);
    match part {
        Part::Foot if realigns => {
            format!("The {label} tracker restarted. It is re-aligning by itself.")
        }
        Part::Foot => {
            format!("The {label} tracker restarted. Recalibrate by movement to restore it.")
        }
        _ => {
            format!("The {label} tracker restarted. Recalibrate by movement to restore the elbow.")
        }
    }
}

/// The app message for [`optional_tracker_restarted`]: what happens now.
pub fn optional_tracker_restarted_text(role: Role, realigns: bool) -> String {
    let (part, _, label) = part_and_side(role);
    let label = format!("{}{}", label[..1].to_uppercase(), &label[1..]);
    match part {
        Part::Foot if realigns => format!(
            "{label} tracker restarted. The rest of the calibration is kept; the foot is not used as measured (the inferred foot is shown) until the ankle-hinge correction has re-aligned its heading by itself."
        ),
        Part::Foot => format!(
            "{label} tracker restarted. The rest of the calibration is kept; the foot stays inferred from the shin until a movement calibration (the foot heading correction is off, so it cannot re-align by itself)."
        ),
        _ => format!(
            "{label} tracker restarted. The rest of the calibration is kept; no elbow tracker is published for it until a movement calibration restores it."
        ),
    }
}

/// App message when an optional tracker restarts before it was ever calibrated.
pub fn optional_uncalibrated_restarted_text(role: Role) -> String {
    let (_, _, label) = part_and_side(role);
    let label = format!("{}{}", label[..1].to_uppercase(), &label[1..]);
    format!(
        "{label} tracker restarted. It was not calibrated yet; the rest of the calibration is kept."
    )
}

/// Coalesced spoken prompt for one or more simultaneous optional tracker
/// restarts. Each entry carries `(role, was_certified)`.
pub fn optional_trackers_restarted(restarted: &[(Role, bool)], foot_realigns: bool) -> String {
    match restarted {
        [] => String::new(),
        [(role, true)] => optional_tracker_restarted(*role, foot_realigns),
        [(role, false)] => {
            let (_, _, label) = part_and_side(*role);
            format!("The {label} tracker restarted. Recalibrate by movement to add it.")
        }
        many => {
            let names: Vec<&str> = many.iter().map(|(role, _)| part_and_side(*role).2).collect();
            let all_realign = foot_realigns
                && many
                    .iter()
                    .all(|(role, certified)| *certified && part_and_side(*role).0 == Part::Foot);
            if all_realign {
                format!(
                    "The {} trackers restarted. They are re-aligning by themselves.",
                    join_and(&names)
                )
            } else {
                format!(
                    "The {} trackers restarted. Recalibrate by movement to restore them.",
                    join_and(&names)
                )
            }
        }
    }
}

/// Body part as far as wording is concerned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Part {
    Torso,
    Thigh,
    Calf,
    /// Optional foot tracker: evidence from the hanging foot in knee lifts.
    Foot,
    /// Optional upper-arm tracker: evidence from forward arm raises.
    Arm,
}

/// One row: what to say while moving (`{side}` becomes left/right), and what
/// is missing, for the timeout sentence "<segment> needs <need>".
pub struct BlockerPhrase {
    pub gate: MotionGate,
    pub torso: &'static str,
    pub thigh: &'static str,
    pub calf: &'static str,
    pub foot: &'static str,
    pub arm: &'static str,
    pub need: &'static str,
}

/// Blocker gate → wording. Global gates (body turn, headset reference) use the
/// `torso` column for every segment.
pub const BLOCKER_PHRASES: &[BlockerPhrase] = &[
    BlockerPhrase {
        gate: MotionGate::BodyTurn,
        torso: "Keep facing the same way.",
        thigh: "Keep facing the same way.",
        calf: "Keep facing the same way.",
        foot: "Keep facing the same way.",
        arm: "Keep facing the same way.",
        need: "you to keep facing the same way",
    },
    BlockerPhrase {
        gate: MotionGate::Reference,
        torso: "Keep the headset on and face forward.",
        thigh: "Keep the headset on and face forward.",
        calf: "Keep the headset on and face forward.",
        foot: "Keep the headset on and face forward.",
        arm: "Keep the headset on and face forward.",
        need: "a usable headset direction",
    },
    BlockerPhrase {
        gate: MotionGate::NoData,
        torso: "The {part} tracker is not sending data.",
        thigh: "The {side} thigh tracker is not sending data.",
        calf: "The {side} calf tracker is not sending data.",
        foot: "The {side} foot tracker is not sending data.",
        arm: "The {side} upper arm tracker is not sending data.",
        need: "a working tracker",
    },
    BlockerPhrase {
        gate: MotionGate::Stale,
        torso: "The {part} tracker stopped sending data.",
        thigh: "The {side} thigh tracker stopped sending data.",
        calf: "The {side} calf tracker stopped sending data.",
        foot: "The {side} foot tracker stopped sending data.",
        arm: "The {side} upper arm tracker stopped sending data.",
        need: "a working tracker",
    },
    BlockerPhrase {
        gate: MotionGate::Excitation,
        torso: "Bow a little deeper.",
        thigh: "Lift your {side} knee higher.",
        calf: "Bend your {side} knee more.",
        foot: "Lift your {side} knee and let the foot hang.",
        arm: "Stand upright and raise both arms forward.",
        need: "more movement",
    },
    BlockerPhrase {
        gate: MotionGate::Planarity,
        torso: "Bow straight forward, not sideways.",
        thigh: "Lift your {side} knee straight forward.",
        calf: "Bend your {side} knee straight forward.",
        foot: "Let your {side} foot hang straight down.",
        arm: "Raise your {side} arm straight forward.",
        need: "a straighter forward movement",
    },
    BlockerPhrase {
        gate: MotionGate::OneSidedness,
        torso: "Bow forward only, don't lean back.",
        thigh: "Lift your {side} knee forward, don't swing it back.",
        calf: "Lift your {side} knee, don't swing the leg.",
        foot: "Point your {side} toes down, not up.",
        arm: "Raise your {side} arm forward, not back.",
        need: "movement in one direction only",
    },
    BlockerPhrase {
        gate: MotionGate::ModelResidual,
        torso: "Keep the bow straight, not sideways.",
        thigh: "Keep your {side} leg moving straight forward.",
        calf: "Keep your {side} leg moving straight forward.",
        foot: "Keep your {side} foot pointing straight ahead.",
        arm: "Keep your {side} arm moving straight forward.",
        need: "less sideways movement",
    },
    BlockerPhrase {
        gate: MotionGate::Repeatability,
        torso: "Repeat the same bow steadily.",
        thigh: "Repeat the same knee lift steadily.",
        calf: "Repeat the same knee lift steadily.",
        foot: "Repeat the same knee lift steadily.",
        arm: "Raise both arms forward the same way again.",
        need: "steadier repetitions",
    },
    BlockerPhrase {
        gate: MotionGate::KneeHyperextension,
        torso: "Keep going.",
        thigh: "Don't push your {side} knee backward.",
        calf: "Don't push your {side} knee backward.",
        foot: "Keep going.",
        arm: "Keep going.",
        need: "less backward knee bend",
    },
    BlockerPhrase {
        gate: MotionGate::KneeAxis,
        torso: "Keep going.",
        thigh: "Point your {side} knee forward.",
        calf: "Point your {side} knee forward.",
        foot: "Keep going.",
        arm: "Keep going.",
        need: "the knee pointing forward",
    },
    BlockerPhrase {
        gate: MotionGate::KneeUnchecked,
        torso: "Keep going.",
        thigh: "Lift your {side} knee.",
        calf: "Lift your {side} knee.",
        foot: "Keep going.",
        arm: "Keep going.",
        need: "a knee lift",
    },
    BlockerPhrase {
        gate: MotionGate::Stability,
        torso: "Keep going.",
        thigh: "Keep going.",
        calf: "Keep going.",
        foot: "Keep going.",
        arm: "Keep going.",
        need: "a little more movement",
    },
    BlockerPhrase {
        gate: MotionGate::SuspectedSwap,
        torso: "Left and right trackers look swapped.",
        thigh: "Your thigh trackers look swapped.",
        calf: "Your calf trackers look swapped.",
        foot: "Your foot trackers look swapped.",
        arm: "Your upper arm trackers look swapped.",
        need: "left and right trackers on the matching side",
    },
];

fn row(gate: MotionGate) -> Option<&'static BlockerPhrase> {
    BLOCKER_PHRASES.iter().find(|row| row.gate == gate)
}

fn part_and_side(role: Role) -> (Part, &'static str, &'static str) {
    match role {
        Role::Chest => (Part::Torso, "", "chest"),
        Role::Hip => (Part::Torso, "", "hip"),
        Role::LeftThigh => (Part::Thigh, "left", "left thigh"),
        Role::RightThigh => (Part::Thigh, "right", "right thigh"),
        Role::LeftCalf => (Part::Calf, "left", "left calf"),
        Role::RightCalf => (Part::Calf, "right", "right calf"),
        Role::LeftFoot => (Part::Foot, "left", "left foot"),
        Role::RightFoot => (Part::Foot, "right", "right foot"),
        Role::LeftUpperArm => (Part::Arm, "left", "left upper arm"),
        Role::RightUpperArm => (Part::Arm, "right", "right upper arm"),
    }
}

/// The instruction for one segment's blocker, e.g. "Lift your left knee higher."
pub fn blocker_instruction(gate: MotionGate, role: Role) -> Option<String> {
    let row = row(gate)?;
    let (part, side, label) = part_and_side(role);
    let template = match part {
        Part::Torso => row.torso,
        Part::Thigh => row.thigh,
        Part::Calf => row.calf,
        Part::Foot => row.foot,
        Part::Arm => row.arm,
    };
    Some(template.replace("{side}", side).replace("{part}", label))
}

/// Spoken when the movement phase begins: the core movements, plus the
/// optional foot and arm movements only for registered optional trackers.
pub fn calibration_move(feet: bool, arms: bool) -> String {
    let mut text = CALIBRATION_MOVE.to_owned();
    if feet {
        text.push_str(" Let each foot hang, toes down.");
    }
    if arms {
        text.push_str(" Then, upright, raise both arms forward twice.");
    }
    text
}

/// Which optional (foot, upper-arm) trackers a movement calibration covered.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OptionalResult {
    /// Solved by this calibration.
    Calibrated,
    /// Not re-solved, but its earlier calibration from this session is kept.
    KeptEarlier,
    /// Not calibrated: foot stays inferred from the shin, no elbow tracker.
    NotCalibrated,
}

/// Spoken after a committed movement calibration. With six trackers (no
/// optional outcomes) this is exactly [`CALIBRATION_COMPLETE`].
pub fn motion_complete(optional: &[(Role, OptionalResult)]) -> String {
    let missing: Vec<&str> = optional
        .iter()
        .filter(|(_, result)| *result == OptionalResult::NotCalibrated)
        .map(|(role, _)| part_and_side(*role).2)
        .collect();
    match missing.as_slice() {
        [] => CALIBRATION_COMPLETE.to_owned(),
        [one] => format!("{CALIBRATION_COMPLETE} The {one} was not calibrated."),
        many => format!("{CALIBRATION_COMPLETE} Not calibrated: {}.", join_and(many)),
    }
}

fn join_and(items: &[&str]) -> String {
    match items {
        [] => String::new(),
        [one] => (*one).to_owned(),
        [rest @ .., last] => format!("{} and {last}", rest.join(", ")),
    }
}

/// The segment's current blocker in plain words (progress rows and result
/// messages), e.g. "tilt further: lift the knee higher".
pub fn segment_hint(segment: &MotionSegmentStatus) -> String {
    if segment.ready {
        return "ready".into();
    }
    let Some(blocker) = segment.blockers.first() else {
        return "keep moving".into();
    };
    let (part, _, _) = part_and_side(segment.role);
    match blocker.gate {
        MotionGate::NotStarted => "waiting to start".into(),
        MotionGate::NoData => "no data from this tracker".into(),
        MotionGate::Stale => "tracker data stopped".into(),
        MotionGate::Excitation => match segment.role {
            Role::Chest => "tilt further: bow deeper".into(),
            Role::Hip => "tilt further: push the hips back".into(),
            Role::LeftThigh | Role::RightThigh => "tilt further: lift the knee higher".into(),
            Role::LeftFoot | Role::RightFoot => {
                "tilt further: in a knee lift let the foot hang, toes down".into()
            }
            Role::LeftUpperArm | Role::RightUpperArm => {
                "tilt further: stand upright, raise both arms forward".into()
            }
            Role::LeftCalf | Role::RightCalf => "tilt further: bend the knee forward".into(),
        },
        MotionGate::Planarity => "keep it in one plane".into(),
        MotionGate::OneSidedness => match part {
            Part::Foot => "toes down only, not up".into(),
            Part::Arm => "raise forward only, not back".into(),
            _ => "bend one way only, no swinging".into(),
        },
        MotionGate::Repeatability if segment.repeatability_degrees.is_none() => {
            "wait: checking consistency".into()
        }
        MotionGate::Repeatability => "repeat the same movement".into(),
        MotionGate::ModelResidual => "forward and back only, not sideways".into(),
        MotionGate::Stability => "keep going: still settling".into(),
        MotionGate::KneeHyperextension => "knee bends backward: check assignment".into(),
        MotionGate::KneeAxis => "thigh and calf disagree: face one way".into(),
        MotionGate::KneeUnchecked => "wait: checking the knee".into(),
        MotionGate::BodyTurn => "you turned: face one way".into(),
        MotionGate::Reference => "no forward reference".into(),
        MotionGate::SuspectedSwap => match part {
            Part::Foot => "moves with the other leg: swap the foot trackers".into(),
            Part::Arm => "moves with the other arm: swap the arm trackers".into(),
            _ => "moves with the other side: check left and right".into(),
        },
    }
}

/// Gates in the order they are worth mentioning: whole-calibration problems,
/// then dead trackers, then what the user should do more of.
const PRIORITY: [MotionGate; 14] = [
    MotionGate::BodyTurn,
    MotionGate::Reference,
    MotionGate::NoData,
    MotionGate::Stale,
    MotionGate::SuspectedSwap,
    MotionGate::Excitation,
    MotionGate::KneeUnchecked,
    MotionGate::Planarity,
    MotionGate::OneSidedness,
    MotionGate::ModelResidual,
    MotionGate::KneeAxis,
    MotionGate::KneeHyperextension,
    MotionGate::Repeatability,
    MotionGate::Stability,
];

/// The single most useful (gate, role) to mention: calibration-wide blockers
/// first, then each blocking segment's first blocker by gate priority and body
/// order (torso before thighs before calves, matching the instructed order).
/// Optional (foot, upper-arm) segments are mentioned only once the six core
/// segments have nothing left to say.
fn main_blocker(status: &MotionCalibrationStatus) -> Option<(MotionGate, Option<Role>)> {
    let global = status
        .blockers
        .iter()
        .filter(|b| row(b.gate).is_some())
        .min_by_key(|b| PRIORITY.iter().position(|g| *g == b.gate))
        .map(|b| (b.gate, None));
    if global.is_some() {
        return global;
    }
    let first = |segments: &[MotionSegmentStatus]| {
        let blocking: Vec<&MotionSegmentStatus> = segments.iter().filter(|s| !s.ready).collect();
        PRIORITY.iter().find_map(|gate| {
            blocking
                .iter()
                .find(|s| s.blockers.first().is_some_and(|b| b.gate == *gate))
                .map(|s| (*gate, Some(s.role)))
        })
    };
    first(&status.segments).or_else(|| first(&status.optional_segments))
}

/// What to say while the movement phase is still incomplete, or `None` when
/// nothing useful can be said (ready including every registered optional
/// segment, or no recognised blocker).
pub fn motion_guidance(status: &MotionCalibrationStatus) -> Option<String> {
    if status.ready && status.optional_ready() {
        return None;
    }
    match main_blocker(status)? {
        (gate, Some(role)) => blocker_instruction(gate, role),
        (gate, None) => blocker_instruction(gate, Role::Chest),
    }
}

/// "hip needs more forward bend", "left thigh needs a higher knee lift", ...
fn missing_clause(status: &MotionCalibrationStatus) -> Option<String> {
    let (gate, role) = main_blocker(status)?;
    let row = row(gate)?;
    let Some(role) = role else {
        return Some(format!("it needs {}", row.need));
    };
    let (part, _, label) = part_and_side(role);
    let need = match (gate, part) {
        (MotionGate::Excitation, Part::Torso) => "more forward bend",
        (MotionGate::Excitation, Part::Thigh) => "a higher knee lift",
        (MotionGate::Excitation, Part::Calf) => "more knee bend",
        (MotionGate::Excitation, Part::Foot) => "the foot hanging toes down in a knee lift",
        (MotionGate::Excitation, Part::Arm) => "both arms raised forward while upright",
        _ => row.need,
    };
    Some(format!("{label} needs {need}"))
}

fn retry_hint(gestures: bool) -> &'static str {
    if gestures {
        " Triple tap to try again."
    } else {
        ""
    }
}

/// Spoken when the movement phase times out.
pub fn motion_timeout(status: Option<&MotionCalibrationStatus>, gestures: bool) -> String {
    match status.and_then(missing_clause) {
        Some(clause) => format!(
            "Calibration did not finish: {clause}.{}",
            retry_hint(gestures)
        ),
        None => format!("Calibration did not finish.{}", retry_hint(gestures)),
    }
}

/// Core neutral-gate / recovery rejection text → short spoken phrase. The
/// first matching key wins (more specific keys first).
const NEUTRAL_REASONS: &[(&str, &str)] = &[
    (
        "Live neutral and forward-direction calibration are required",
        RECOVERY_NEEDS_CALIBRATION,
    ),
    ("Assign the", "Assign all six trackers first."),
    ("fresh, valid live HMD", "The headset is not tracked."),
    (
        "Headset height",
        "Headset height is off. Stand up straight.",
    ),
    (
        "Look forward with the headset upright",
        "Look straight ahead.",
    ),
    ("Headset is moving", "Hold your head still."),
    ("HMD", "The headset is not tracked steadily."),
    ("sensor health error", "A tracker reports an error."),
    ("tilt is incompatible", "Stand up straight."),
    ("heading is ambiguous", "Face forward with your whole body."),
    ("not valid for recovery", "A tracker is not ready."),
    ("is moving", "Hold still."),
    ("stale", "A tracker stopped sending data."),
    ("gaps", "A tracker signal is dropping out."),
    ("firmware-held", "Hold still."),
    ("history", "Hold still."),
    ("settle", "Hold still."),
    ("paused", "Hold still."),
];

pub fn neutral_reason(reason: &str) -> &'static str {
    NEUTRAL_REASONS
        .iter()
        .find(|(key, _)| reason.contains(key))
        .map_or("Stand straight and hold still.", |(_, phrase)| phrase)
}

/// Spoken when a neutral (or other single) capture times out.
pub fn capture_timeout(message: &str, gestures: bool) -> String {
    let reason = neutral_reason(message);
    if reason == RECOVERY_NEEDS_CALIBRATION {
        return reason.into();
    }
    format!(
        "Calibration did not start. {reason}{}",
        retry_hint(gestures)
    )
}

/// Spoken for a movement request that stopped for a reason other than its
/// timeout (session could not start or was interrupted).
pub fn motion_aborted(gestures: bool) -> String {
    format!(
        "Calibration stopped because tracking changed.{}",
        retry_hint(gestures)
    )
}

/// Spoken when the core declines a heading recovery (immediately or after its
/// timeout).
pub fn recovery_declined(reason: &str) -> String {
    let phrase = neutral_reason(reason);
    if phrase == RECOVERY_NEEDS_CALIBRATION {
        return phrase.into();
    }
    format!("Heading not reset. {phrase} {RECOVERY_RETRY}")
}

#[cfg(test)]
mod tests {
    use super::*;
    use tracking_core::motion_calibration::{MotionBlocker, MotionCalibrator};

    fn base() -> MotionCalibrationStatus {
        MotionCalibrator::new(Default::default()).unwrap().status()
    }

    fn segment(role: Role, blockers: &[MotionGate]) -> MotionSegmentStatus {
        let mut segment = base().segments[0].clone();
        segment.role = role;
        segment.ready = blockers.is_empty();
        segment.blockers = blockers
            .iter()
            .map(|gate| MotionBlocker {
                gate: *gate,
                message: format!("{role:?}: {gate:?}"),
            })
            .collect();
        segment
    }

    fn status(
        segments: Vec<MotionSegmentStatus>,
        global: &[MotionGate],
    ) -> MotionCalibrationStatus {
        let mut status = base();
        status.ready = segments.iter().all(|s| s.ready) && global.is_empty();
        status.segments = segments;
        status.blockers = global
            .iter()
            .map(|gate| MotionBlocker {
                gate: *gate,
                message: format!("{gate:?}"),
            })
            .collect();
        status
    }

    #[test]
    fn every_gate_except_not_started_has_a_phrase_for_every_role() {
        for gate in PRIORITY {
            for role in Role::ALL {
                let text = blocker_instruction(gate, role).unwrap();
                assert!(!text.contains('{'), "{text}");
                assert!(text.ends_with('.'), "{text}");
                // About three seconds of speech at most.
                assert!(text.split_whitespace().count() <= 10, "{text}");
            }
        }
        assert!(blocker_instruction(MotionGate::NotStarted, Role::Hip).is_none());
    }

    #[test]
    fn guidance_names_the_most_useful_missing_movement() {
        let s = status(
            vec![
                segment(Role::Chest, &[]),
                segment(Role::Hip, &[MotionGate::Excitation]),
                segment(Role::LeftThigh, &[MotionGate::Excitation]),
                segment(Role::RightThigh, &[]),
                segment(Role::LeftCalf, &[MotionGate::Stability]),
                segment(Role::RightCalf, &[]),
            ],
            &[],
        );
        assert_eq!(motion_guidance(&s).as_deref(), Some("Bow a little deeper."));
        assert_eq!(
            motion_timeout(Some(&s), true),
            "Calibration did not finish: hip needs more forward bend. Triple tap to try again."
        );

        let s = status(
            vec![
                segment(Role::Chest, &[]),
                segment(Role::Hip, &[]),
                segment(Role::LeftThigh, &[MotionGate::Excitation]),
                segment(Role::RightCalf, &[MotionGate::Stability]),
            ],
            &[],
        );
        assert_eq!(
            motion_guidance(&s).as_deref(),
            Some("Lift your left knee higher.")
        );
        assert_eq!(
            motion_timeout(Some(&s), false),
            "Calibration did not finish: left thigh needs a higher knee lift."
        );

        // A body turn outranks every segment blocker.
        let s = status(
            vec![segment(Role::Hip, &[MotionGate::Excitation])],
            &[MotionGate::BodyTurn],
        );
        assert_eq!(
            motion_guidance(&s).as_deref(),
            Some("Keep facing the same way.")
        );
        // A stale tracker outranks movement advice.
        let s = status(
            vec![
                segment(Role::Chest, &[MotionGate::Excitation]),
                segment(Role::RightCalf, &[MotionGate::Stale]),
            ],
            &[],
        );
        assert_eq!(
            motion_guidance(&s).as_deref(),
            Some("The right calf tracker stopped sending data.")
        );
        // Ready: nothing to say; unknown: generic timeout.
        let s = status(vec![segment(Role::Chest, &[])], &[]);
        assert_eq!(motion_guidance(&s), None);
        assert_eq!(
            motion_timeout(None, true),
            "Calibration did not finish. Triple tap to try again."
        );
    }

    #[test]
    fn optional_segments_get_their_own_words_and_only_after_the_core() {
        // Feet are not calves and upper arms are not the torso.
        assert_eq!(
            blocker_instruction(MotionGate::Excitation, Role::LeftFoot).as_deref(),
            Some("Lift your left knee and let the foot hang.")
        );
        assert_eq!(
            blocker_instruction(MotionGate::Excitation, Role::RightUpperArm).as_deref(),
            Some("Stand upright and raise both arms forward.")
        );
        assert_eq!(
            blocker_instruction(MotionGate::Stale, Role::LeftUpperArm).as_deref(),
            Some("The left upper arm tracker stopped sending data.")
        );
        let core_ready: Vec<_> = Role::CORE.iter().map(|r| segment(*r, &[])).collect();
        // A core blocker is mentioned before any optional one.
        let mut s = status(
            vec![
                segment(Role::Chest, &[]),
                segment(Role::LeftCalf, &[MotionGate::Stability]),
            ],
            &[],
        );
        s.optional_segments = vec![segment(Role::LeftFoot, &[MotionGate::Excitation])];
        assert_eq!(motion_guidance(&s).as_deref(), Some("Keep going."));
        // Core ready, a foot still missing: guidance and the timeout clause name it.
        let mut s = status(core_ready.clone(), &[]);
        assert!(s.ready);
        s.optional_segments = vec![
            segment(Role::RightUpperArm, &[]),
            segment(Role::RightFoot, &[MotionGate::Excitation]),
        ];
        assert_eq!(
            motion_guidance(&s).as_deref(),
            Some("Lift your right knee and let the foot hang.")
        );
        assert_eq!(
            motion_timeout(Some(&s), false),
            "Calibration did not finish: right foot needs the foot hanging toes down in a knee lift."
        );
        s.optional_segments[1] = segment(Role::RightFoot, &[]);
        assert_eq!(motion_guidance(&s), None);
        // Six trackers: nothing optional to say.
        let s = status(core_ready, &[]);
        assert!(s.optional_segments.is_empty());
        assert_eq!(motion_guidance(&s), None);
    }

    #[test]
    fn move_and_complete_prompts_mention_optional_trackers_only_when_registered() {
        assert_eq!(calibration_move(false, false), CALIBRATION_MOVE);
        let both = calibration_move(true, true);
        assert!(both.starts_with(CALIBRATION_MOVE));
        assert!(both.contains("toes down") && both.contains("raise both arms forward twice"));
        assert!(!calibration_move(true, false).contains("arms"));
        assert!(!calibration_move(false, true).contains("foot"));

        assert_eq!(motion_complete(&[]), CALIBRATION_COMPLETE);
        assert_eq!(
            motion_complete(&[
                (Role::LeftFoot, OptionalResult::Calibrated),
                (Role::RightFoot, OptionalResult::KeptEarlier),
            ]),
            CALIBRATION_COMPLETE
        );
        assert_eq!(
            motion_complete(&[
                (Role::LeftFoot, OptionalResult::NotCalibrated),
                (Role::RightFoot, OptionalResult::Calibrated),
            ]),
            "Calibration complete. The left foot was not calibrated."
        );
        assert_eq!(
            motion_complete(&[
                (Role::LeftFoot, OptionalResult::NotCalibrated),
                (Role::LeftUpperArm, OptionalResult::NotCalibrated),
                (Role::RightUpperArm, OptionalResult::NotCalibrated),
            ]),
            "Calibration complete. Not calibrated: left foot, left upper arm and right upper arm."
        );
    }

    #[test]
    fn segment_hints_use_plain_words_for_every_role() {
        assert_eq!(
            segment_hint(&segment(Role::LeftFoot, &[MotionGate::Excitation])),
            "tilt further: in a knee lift let the foot hang, toes down"
        );
        assert_eq!(
            segment_hint(&segment(Role::RightUpperArm, &[MotionGate::OneSidedness])),
            "raise forward only, not back"
        );
        assert_eq!(
            segment_hint(&segment(Role::RightCalf, &[MotionGate::Excitation])),
            "tilt further: bend the knee forward"
        );
        assert_eq!(segment_hint(&segment(Role::Hip, &[])), "ready");
        assert_eq!(
            segment_hint(&segment(Role::LeftFoot, &[MotionGate::SuspectedSwap])),
            "moves with the other leg: swap the foot trackers"
        );
    }

    #[test]
    fn optional_restart_prompts_say_which_tracker_and_what_happens() {
        assert_eq!(
            optional_tracker_restarted(Role::LeftFoot, true),
            "The left foot tracker restarted. It is re-aligning by itself."
        );
        assert_eq!(
            optional_tracker_restarted(Role::RightUpperArm, true),
            "The right upper arm tracker restarted. Recalibrate by movement to restore the elbow."
        );
        assert!(
            optional_tracker_restarted(Role::RightFoot, false).contains("Recalibrate by movement")
        );
        for role in [
            Role::LeftFoot,
            Role::RightFoot,
            Role::LeftUpperArm,
            Role::RightUpperArm,
        ] {
            for realigns in [false, true] {
                // About four seconds of speech at most.
                assert!(
                    optional_tracker_restarted(role, realigns)
                        .split_whitespace()
                        .count()
                        <= 14
                );
                assert!(
                    optional_tracker_restarted_text(role, realigns).contains("calibration is kept")
                );
            }
        }
        assert!(
            optional_tracker_restarted_text(Role::LeftUpperArm, true)
                .starts_with("Left upper arm tracker restarted.")
        );
        // Uncalibrated foot does not claim it is re-aligning by itself.
        let uncal = optional_trackers_restarted(&[(Role::LeftFoot, false)], true);
        assert!(!uncal.contains("re-aligning"), "{uncal}");
        assert!(optional_uncalibrated_restarted_text(Role::LeftFoot).contains("not calibrated"));
        // Multiple simultaneous restarts coalesce into one spoken prompt.
        let both_feet =
            optional_trackers_restarted(&[(Role::LeftFoot, true), (Role::RightFoot, true)], true);
        assert!(both_feet.contains("left foot and right foot") && both_feet.contains("re-aligning"));
        let mixed = optional_trackers_restarted(
            &[(Role::LeftFoot, true), (Role::RightUpperArm, true)],
            true,
        );
        assert!(
            mixed.contains("left foot and right upper arm")
                && mixed.contains("Recalibrate by movement")
        );
    }

    #[test]
    fn a_suspected_foot_swap_is_named_after_the_core_and_before_movement_advice() {
        let core_ready: Vec<_> = Role::CORE.iter().map(|r| segment(*r, &[])).collect();
        let mut s = status(core_ready, &[]);
        s.optional_segments = vec![
            segment(Role::LeftUpperArm, &[MotionGate::Excitation]),
            segment(Role::RightFoot, &[MotionGate::SuspectedSwap]),
        ];
        assert_eq!(
            motion_guidance(&s).as_deref(),
            Some("Your foot trackers look swapped.")
        );
        assert_eq!(
            motion_timeout(Some(&s), false),
            "Calibration did not finish: right foot needs left and right trackers on the matching side."
        );
    }

    #[test]
    fn neutral_and_recovery_reasons_become_short_phrases() {
        assert_eq!(
            neutral_reason(
                "Headset height 0.75 m is outside 1.42–1.82 m (configured eye height 1.62 m)"
            ),
            "Headset height is off. Stand up straight."
        );
        assert_eq!(
            neutral_reason("Headset is moving; hold the neutral pose"),
            "Hold your head still."
        );
        assert_eq!(
            neutral_reason("Hip is moving; wait for the tap and body motion to settle"),
            "Hold still."
        );
        assert_eq!(
            neutral_reason("HMD sample gaps interrupted stable history"),
            "The headset is not tracked steadily."
        );
        assert_eq!(
            neutral_reason(
                "LeftThigh heading is ambiguous; face forward and use explicit calibration"
            ),
            "Face forward with your whole body."
        );
        assert_eq!(
            capture_timeout(
                "Calibration timed out. Last blocked reason: Look forward with the headset upright",
                true
            ),
            "Calibration did not start. Look straight ahead. Triple tap to try again."
        );
        assert_eq!(
            recovery_declined(
                "Live neutral and forward-direction calibration are required before recovery"
            ),
            RECOVERY_NEEDS_CALIBRATION
        );
        assert_eq!(
            recovery_declined("Chest is moving; wait for the tap and body motion to settle"),
            "Heading not reset. Hold still. Stand still and face forward, then double tap again."
        );
        assert_eq!(
            neutral_reason("something new"),
            "Stand straight and hold still."
        );
    }
}
