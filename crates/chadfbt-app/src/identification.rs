//! Guided, user-confirmed identification from observed quaternion changes.
//! Scores describe the path visible to snapshot polling, not an integrated IMU
//! path or motion confidence. No assignment or body-role inference occurs here.
use std::collections::BTreeMap;

pub const WINDOW_SECONDS: f64 = 3.0;
const CONNECTED_AGE_SECONDS: f32 = 1.5;
const MAX_OBSERVATION_GAP_SECONDS: f64 = 0.75;
const MAX_NEW_SAMPLE_AGE_SECONDS: f32 = 0.5;
const MIN_STEP_DEGREES: f64 = 0.75;
const ANCHOR_STEP_DEGREES: f64 = 10.0;
// A single anomalous sample and the return to rest must contribute less
// than MIN_ACTIVITY_DEGREES, even if many stationary packets follow.
const MAX_STEP_DEGREES: f64 = 25.0;
const MIN_ACTIVITY_DEGREES: f64 = 60.0;
const MIN_LEAD_DEGREES: f64 = 30.0;
const MIN_LEAD_RATIO: f64 = 1.6;
const MIN_OBSERVATIONS: u32 = 3;

#[derive(Clone, Copy)]
pub struct Observation<'a> {
    pub id: &'a str,
    pub quaternion_xyzw: [f32; 4],
    /// Transport's measurement continuity marker. A fresh reading after
    /// invalidation can keep the same ID and an increasing packet count.
    pub measurement_epoch: u64,
    /// Actual received rotation counter; repeated firmware-held tokens do not advance it.
    pub rotation_packets: u64,
    /// Age of the original received quaternion, never the age of its held token.
    pub rotation_age_seconds: f32,
    pub device_packet_age_seconds: Option<f32>,
}

impl Observation<'_> {
    fn connected(&self) -> bool {
        self.device_packet_age_seconds
            .is_some_and(|age| age.is_finite() && (0.0..CONNECTED_AGE_SECONDS).contains(&age))
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum Outcome {
    Candidate { tracker_id: String },
    NoMovement,
    Ambiguous,
    CandidateDisconnected,
    Interrupted,
}

#[derive(Debug, Clone)]
pub struct Activity {
    pub tracker_id: String,
    pub observed_degrees: f64,
    pub observed_degrees_per_second: f64,
    pub new_observations: u32,
    pub connected: bool,
}

/// Credit only the farthest excursion within a small neighborhood. Otherwise
/// a few degrees of repeated wobble can outscore a deliberate quarter turn
/// just because we polled that tracker more often.
struct ActivityAnchor {
    orientation: [f64; 4],
    credited_degrees: f64,
    last_sample_at: f64,
}

impl ActivityAnchor {
    fn new(orientation: [f64; 4], received_at: f64) -> Self {
        Self {
            orientation,
            credited_degrees: 0.0,
            last_sample_at: received_at,
        }
    }

    fn advance(&mut self, orientation: [f64; 4], received_at: f64) -> f64 {
        self.last_sample_at = received_at;
        let dot = self
            .orientation
            .iter()
            .zip(orientation)
            .map(|(a, b)| a * b)
            .sum::<f64>()
            .abs()
            .clamp(0.0, 1.0);
        let degrees = (2.0 * dot.acos()).to_degrees();
        if degrees < MIN_STEP_DEGREES || degrees <= self.credited_degrees {
            return 0.0;
        }
        let added = degrees.min(MAX_STEP_DEGREES) - self.credited_degrees;
        if degrees >= ANCHOR_STEP_DEGREES {
            self.orientation = orientation;
            self.credited_degrees = 0.0;
        } else {
            self.credited_degrees = degrees;
        }
        added
    }
}

struct Device {
    activity_anchor: Option<ActivityAnchor>,
    measurement_epoch: u64,
    last_counter: u64,
    observed_degrees: f64,
    observations: u32,
    connected: bool,
    lost_connection: bool,
}

impl Device {
    fn confirmation_counter(&self, id: &str, observations: &[Observation<'_>]) -> Option<u64> {
        let mut matching = observations.iter().filter(|o| o.id == id);
        let candidate = matching.next()?;
        if matching.next().is_some()
            || !candidate.connected()
            || candidate.measurement_epoch != self.measurement_epoch
            || candidate.rotation_packets < self.last_counter
        {
            return None;
        }
        Some(candidate.rotation_packets)
    }
}

pub struct Session {
    started_at: f64,
    last_update_at: f64,
    elapsed: f64,
    devices: BTreeMap<String, Device>,
    interrupted: bool,
    outcome: Option<Outcome>,
}

impl Session {
    pub fn start(now: f64, observations: &[Observation<'_>]) -> Self {
        let devices = observations
            .iter()
            .map(|observation| {
                (
                    observation.id.to_owned(),
                    Device {
                        // The first new sample inside this capture establishes
                        // a baseline. Never count a jump from pre-capture data.
                        activity_anchor: None,
                        measurement_epoch: observation.measurement_epoch,
                        last_counter: observation.rotation_packets,
                        observed_degrees: 0.0,
                        observations: 0,
                        connected: observation.connected(),
                        lost_connection: false,
                    },
                )
            })
            .collect();
        Self {
            started_at: now,
            last_update_at: now,
            elapsed: 0.0,
            devices,
            interrupted: !now.is_finite(),
            outcome: None,
        }
    }

    /// Continue observing while a suggestion awaits confirmation. Freeze the
    /// motion scores at the deadline, but never revive a lost match just
    /// because a tracker with the same ID subsequently reconnects.
    pub fn observe(&mut self, now: f64, observations: &[Observation<'_>]) {
        match &self.outcome {
            Some(Outcome::Candidate { tracker_id }) => {
                if let Some(device) = self.devices.get_mut(tracker_id)
                    && let Some(counter) = device.confirmation_counter(tracker_id, observations)
                {
                    device.last_counter = counter;
                } else {
                    self.outcome = Some(Outcome::CandidateDisconnected);
                }
                return;
            }
            Some(_) => return,
            None => {}
        }
        if !now.is_finite() || !self.started_at.is_finite() {
            self.outcome = Some(Outcome::Interrupted);
            return;
        }
        if now < self.last_update_at || now - self.last_update_at > MAX_OBSERVATION_GAP_SECONDS {
            self.interrupted = true;
        }
        self.last_update_at = now;
        self.elapsed = (now - self.started_at).clamp(0.0, WINDOW_SECONDS);
        // Changing the cohort makes comparison unfair; ask the user to retry.
        if observations.len() != self.devices.len() {
            self.interrupted = true;
        }
        for (id, device) in &mut self.devices {
            let Some(observation) = observations.iter().find(|o| o.id == id) else {
                self.interrupted = true;
                device.connected = false;
                device.lost_connection = true;
                continue;
            };
            device.connected = observation.connected();
            device.lost_connection |= !device.connected;
            if observation.measurement_epoch != device.measurement_epoch {
                // The transport can lose and reacquire a sensor between two
                // UI frames. Do not compare motion across those sessions.
                self.interrupted = true;
                device.activity_anchor = None;
                continue;
            }
            if observation.rotation_packets < device.last_counter {
                self.interrupted = true;
            }
            let age = observation.rotation_age_seconds;
            let received_at = now - f64::from(age);
            let in_window = age.is_finite()
                && (0.0..=MAX_NEW_SAMPLE_AGE_SECONDS).contains(&age)
                && received_at >= self.started_at
                && received_at <= self.started_at + WINDOW_SECONDS;
            if !in_window || !device.connected {
                // Even unchanged counters can go stale during a long hold.
                // Never credit a jump over a gap as captured movement.
                device.activity_anchor = None;
            }
            if observation.rotation_packets == device.last_counter {
                continue;
            }
            device.last_counter = observation.rotation_packets;
            let Some(quaternion) = normalized(observation.quaternion_xyzw) else {
                self.interrupted = true;
                continue;
            };
            if in_window && device.connected {
                // The old reading can expire between snapshots without a
                // single frame displaying a stale age. Check the gap too.
                if let Some(anchor) = &mut device.activity_anchor
                    && received_at - anchor.last_sample_at <= f64::from(MAX_NEW_SAMPLE_AGE_SECONDS)
                {
                    device.observed_degrees += anchor.advance(quaternion, received_at);
                    device.observations = device.observations.saturating_add(1);
                } else {
                    device.activity_anchor = Some(ActivityAnchor::new(quaternion, received_at));
                }
            }
        }
        if self.elapsed >= WINDOW_SECONDS {
            self.finish();
        }
    }

    fn finish(&mut self) {
        let ranked = self.activities();
        let result = if self.interrupted {
            Outcome::Interrupted
        } else if let Some(leader) = ranked.first() {
            if leader.observed_degrees < MIN_ACTIVITY_DEGREES
                || leader.new_observations < MIN_OBSERVATIONS
            {
                Outcome::NoMovement
            } else {
                let device = &self.devices[&leader.tracker_id];
                if !device.connected || device.lost_connection {
                    Outcome::CandidateDisconnected
                } else if ranked.get(1).is_some_and(|second| {
                    // A worn rig naturally moves together. Require a meaningful
                    // margin on small turns and a relative lead on large ones.
                    leader.observed_degrees - second.observed_degrees < MIN_LEAD_DEGREES
                        || leader.observed_degrees < second.observed_degrees * MIN_LEAD_RATIO
                }) {
                    Outcome::Ambiguous
                } else {
                    Outcome::Candidate {
                        tracker_id: leader.tracker_id.clone(),
                    }
                }
            }
        } else {
            Outcome::NoMovement
        };
        self.outcome = Some(result);
    }

    pub fn activities(&self) -> Vec<Activity> {
        let denominator = self.elapsed.max(0.05);
        let mut ranked: Vec<_> = self
            .devices
            .iter()
            .map(|(id, device)| Activity {
                tracker_id: id.clone(),
                observed_degrees: device.observed_degrees,
                observed_degrees_per_second: device.observed_degrees / denominator,
                new_observations: device.observations,
                connected: device.connected,
            })
            .collect();
        ranked.sort_by(|a, b| {
            b.observed_degrees
                .total_cmp(&a.observed_degrees)
                .then_with(|| a.tracker_id.cmp(&b.tracker_id))
        });
        ranked
    }

    pub fn progress(&self) -> f32 {
        (self.elapsed / WINDOW_SECONDS).clamp(0.0, 1.0) as f32
    }
    pub fn outcome(&self) -> Option<&Outcome> {
        self.outcome.as_ref()
    }
    pub fn candidate_id(&self) -> Option<&str> {
        match &self.outcome {
            Some(Outcome::Candidate { tracker_id }) => Some(tracker_id),
            _ => None,
        }
    }
    pub fn candidate_still_connected(&self, observations: &[Observation<'_>]) -> bool {
        let Some(id) = self.candidate_id() else {
            return false;
        };
        self.devices[id]
            .confirmation_counter(id, observations)
            .is_some()
    }
}

fn normalized(quaternion: [f32; 4]) -> Option<[f64; 4]> {
    if !quaternion.iter().all(|value| value.is_finite()) {
        return None;
    }
    let q = quaternion.map(f64::from);
    let norm = q.iter().map(|value| value * value).sum::<f64>().sqrt();
    if norm < 1e-8 {
        return None;
    }
    Some(q.map(|value| value / norm))
}

#[cfg(test)]
mod tests {
    use super::*;
    fn q(angle: f64) -> [f32; 4] {
        [0., (angle / 2.).sin() as f32, 0., (angle / 2.).cos() as f32]
    }
    fn sample(id: &str, packets: u64, angle: f64) -> Observation<'_> {
        Observation {
            id,
            quaternion_xyzw: q(angle),
            measurement_epoch: 1,
            rotation_packets: packets,
            rotation_age_seconds: 0.,
            device_packet_age_seconds: Some(0.),
        }
    }
    fn trial(moving_ids: &[&str]) -> Session {
        let baseline = [
            sample("a", 500, 0.),
            sample("b", 900, 0.),
            sample("c", 100, 0.),
        ];
        let mut session = Session::start(0., &baseline);
        for step in 1..=90 {
            let time = f64::from(step) / 30.;
            let observations: Vec<_> = baseline
                .iter()
                .map(|base| {
                    let moving = moving_ids.contains(&base.id);
                    sample(
                        base.id,
                        base.rotation_packets + if moving { step as u64 * 5 } else { 0 },
                        if moving {
                            (time * std::f64::consts::TAU / 3.).sin()
                        } else {
                            0.
                        },
                    )
                })
                .collect();
            session.observe(time, &observations);
        }
        session
    }
    #[test]
    fn clear_mover_identifies_stable_id_without_assigning_a_role() {
        let session = trial(&["b"]);
        assert_eq!(
            session.outcome(),
            Some(&Outcome::Candidate {
                tracker_id: "b".to_owned()
            })
        );
        assert!(session.activities()[0].observed_degrees > 180.);
        assert!(
            (session.activities()[0].observed_degrees_per_second * 3.
                - session.activities()[0].observed_degrees)
                .abs()
                < 1e-6
        );
    }
    #[test]
    fn no_movement_or_small_noise_never_selects_a_tracker() {
        assert_eq!(trial(&[]).outcome(), Some(&Outcome::NoMovement));
        let mut session = Session::start(0., &[sample("a", 5, 0.)]);
        for step in 1..=90 {
            session.observe(
                f64::from(step) / 30.,
                &[sample(
                    "a",
                    5 + step as u64,
                    if step % 2 == 0 { 0.001 } else { -0.001 },
                )],
            );
        }
        assert_eq!(session.outcome(), Some(&Outcome::NoMovement));
    }
    #[test]
    fn two_movers_and_all_movers_are_ambiguous() {
        assert_eq!(trial(&["a", "b"]).outcome(), Some(&Outcome::Ambiguous));
        assert_eq!(trial(&["a", "b", "c"]).outcome(), Some(&Outcome::Ambiguous));
    }

    // All three sensors turn and return. The intended tracker reports every
    // other frame while the first device sends many packets between snapshots.
    fn simultaneous_turns(hz: u32, target: f64, background: f64) -> Session {
        let frame = |step: u32| {
            let turn = |degrees: f64, tick: u32| {
                let time = f64::from(tick) / f64::from(hz);
                degrees.to_radians() * (1. - (time - 1.5).abs()).max(0.)
            };
            let mut slower = sample("b", u64::from(step / 2), turn(target, step / 2 * 2));
            slower.rotation_age_seconds = (f64::from(step % 2) / f64::from(hz)) as f32;
            [
                sample("a", 20 * u64::from(step), turn(background, step)),
                slower,
                sample("c", u64::from(step), turn(-0.7 * background, step)),
            ]
        };
        let mut session = Session::start(0., &frame(0));
        for step in 1..=3 * hz {
            session.observe(f64::from(step) / f64::from(hz), &frame(step));
        }
        session
    }

    #[test]
    fn deliberate_turn_stands_out_even_when_all_trackers_move() {
        for hz in [20, 30, 60] {
            let session = simultaneous_turns(hz, 90., 48.);
            let scores = session.activities();
            assert_eq!(session.candidate_id(), Some("b"), "{hz} Hz: {scores:?}");
            assert!(scores[1].observed_degrees > 80.);
            assert!(scores[2].observed_degrees > 50.);
            assert!(scores[0].new_observations < scores[1].new_observations);
        }
    }

    #[test]
    fn large_but_similar_turns_still_require_a_retry() {
        for hz in [20, 30, 60] {
            let session = simultaneous_turns(hz, 90., 70.);
            assert_eq!(session.outcome(), Some(&Outcome::Ambiguous));
            assert!(session.candidate_id().is_none());
        }
    }

    #[test]
    fn a_large_ratio_without_a_meaningful_absolute_lead_is_ambiguous() {
        let mut session = Session::start(0., &[sample("a", 0, 0.), sample("b", 0, 0.)]);
        for step in 1..=90 {
            let fraction = f64::from(step) / 90.;
            session.observe(
                f64::from(step) / 30.,
                &[
                    sample("a", step as u64, (64. * fraction).to_radians()),
                    sample("b", step as u64, (37. * fraction).to_radians()),
                ],
            );
        }
        let scores = session.activities();
        assert!(scores[0].observed_degrees > MIN_LEAD_RATIO * scores[1].observed_degrees);
        assert_eq!(session.outcome(), Some(&Outcome::Ambiguous));
    }

    #[test]
    fn repeated_small_wobble_neither_wins_nor_hides_a_clear_turn() {
        for angle in [0.0_f64, 90.0] {
            let mut session = Session::start(0., &[sample("a", 0, 0.), sample("b", 0, 0.)]);
            for step in 1..=180 {
                let wobble = if step % 2 == 0 { 2.0_f64 } else { -2.0 };
                session.observe(
                    f64::from(step) / 60.,
                    &[
                        sample("a", step as u64, wobble.to_radians()),
                        sample(
                            "b",
                            step as u64,
                            angle.to_radians() * f64::from(step) / 180.,
                        ),
                    ],
                );
            }
            let scores = session.activities();
            let noise = scores.iter().find(|score| score.tracker_id == "a").unwrap();
            assert!(noise.observed_degrees < 5.);
            if angle == 0. {
                assert_eq!(session.outcome(), Some(&Outcome::NoMovement));
            } else {
                assert_eq!(session.candidate_id(), Some("b"));
            }
        }
    }

    #[test]
    fn high_frequency_vibration_cannot_build_up_a_turn_from_small_excursions() {
        let mut session = Session::start(0., &[sample("a", 0, 0.)]);
        for step in 1..=90 {
            // Start at an extreme so the reference sees the full 8° span.
            let phase = std::f64::consts::TAU * 5. * f64::from(step - 1) / 30.;
            let angle = 4.0_f64.to_radians() * phase.cos();
            session.observe(f64::from(step) / 30., &[sample("a", step as u64, angle)]);
        }
        assert_eq!(session.outcome(), Some(&Outcome::NoMovement));
        assert!(session.activities()[0].observed_degrees < 9.);
    }

    #[test]
    fn one_orientation_spike_and_return_neither_wins_nor_hides_a_real_turn() {
        for moving in [false, true] {
            let mut session = Session::start(0., &[sample("a", 0, 0.), sample("b", 0, 0.)]);
            for step in 1..=90 {
                let phase = std::f64::consts::PI * f64::from(step) / 90.;
                let turn = if moving {
                    90.0_f64.to_radians() * phase.sin()
                } else {
                    0.
                };
                let spike = if step == 45 {
                    160.0_f64.to_radians()
                } else {
                    0.
                };
                session.observe(
                    f64::from(step) / 30.,
                    &[
                        sample("a", step as u64, turn),
                        sample("b", step as u64, spike),
                    ],
                );
            }
            if moving {
                assert_eq!(session.candidate_id(), Some("a"));
            } else {
                assert_eq!(session.outcome(), Some(&Outcome::NoMovement));
            }
        }
    }

    #[test]
    fn quaternion_sign_flips_and_held_repetitions_are_not_motion() {
        let mut session = Session::start(0., &[sample("a", 1, 0.), sample("b", 10, 0.)]);
        for step in 1..=90 {
            let mut a = sample("a", 1 + step as u64, 0.);
            if step % 2 == 0 {
                a.quaternion_xyzw = a.quaternion_xyzw.map(|v| -v);
            }
            let mut held = sample("b", 10, f64::from(step));
            held.rotation_age_seconds = 30.;
            session.observe(f64::from(step) / 30., &[a, held]);
        }
        assert_eq!(session.outcome(), Some(&Outcome::NoMovement));
    }
    #[test]
    fn moving_candidate_dropout_rejects_assignment() {
        // A reconnect does not rescue this capture, and we must never
        // substitute the connected runner-up for the lost leader.
        for reconnect in [false, true] {
            let mut session = Session::start(0., &[sample("a", 1, 0.), sample("b", 1, 0.)]);
            for step in 1..=90 {
                let packets = 1 + step as u64;
                let mut leader = sample("a", packets, f64::from(step) * 0.05);
                let runner = sample("b", packets, f64::from(step) * 0.02);
                if step == 80 || (step > 80 && !reconnect) {
                    leader.device_packet_age_seconds = Some(2.);
                }
                session.observe(f64::from(step) / 30., &[leader, runner]);
            }
            assert_eq!(session.outcome(), Some(&Outcome::CandidateDisconnected));
        }
    }
    #[test]
    fn confirmed_candidate_must_still_be_connected() {
        let session = trial(&["b"]);
        let mut candidate = sample("b", 2000, 0.);
        assert!(session.candidate_still_connected(&[candidate]));
        assert!(!session.candidate_still_connected(&[sample("b", 1, 0.)]));
        candidate.device_packet_age_seconds = Some(2.);
        assert!(!session.candidate_still_connected(&[candidate]));
    }

    #[test]
    fn a_lost_match_cannot_be_revived_by_a_later_snapshot() {
        let live = sample("b", 2000, 0.);
        let offline = Observation {
            device_packet_age_seconds: Some(2.),
            ..live
        };
        let quarantined = Observation {
            device_packet_age_seconds: None,
            ..live
        };
        for snapshot in [&[][..], &[offline], &[quarantined], &[live, live]] {
            let mut session = trial(&["b"]);
            assert!(session.candidate_still_connected(&[live]));
            session.observe(3.1, snapshot);
            session.observe(3.2, &[live]);
            assert_eq!(session.outcome(), Some(&Outcome::CandidateDisconnected));
            assert!(!session.candidate_still_connected(&[live]));
        }
    }

    #[test]
    fn pending_match_tracks_counter_rollbacks_without_extending_the_motion_window() {
        let mut session = trial(&["b"]);
        let captured = session.activities()[0].observed_degrees;
        // The other trackers can disappear once the comparison is over.
        session.observe(10., &[sample("b", 2000, 2.)]);
        session.observe(11., &[sample("b", 2000, 2.)]);
        assert_eq!(session.candidate_id(), Some("b"));
        assert_eq!(session.activities()[0].observed_degrees, captured);
        // This counter is above the end of capture, but below the latest
        // snapshot seen while the user was reviewing the suggestion.
        session.observe(12., &[sample("b", 1999, 0.)]);
        session.observe(13., &[sample("b", 2001, 0.)]);
        assert_eq!(session.outcome(), Some(&Outcome::CandidateDisconnected));
        assert!(session.candidate_id().is_none());
    }

    #[test]
    fn a_new_measurement_epoch_interrupts_the_whole_capture_even_between_ui_frames() {
        for changed in [0, 1] {
            let mut session = Session::start(0., &[sample("a", 0, 0.), sample("b", 0, 0.)]);
            for step in 1..=90 {
                let mut frame = [
                    sample("a", step as u64, f64::from(step) * 0.04),
                    sample("b", step as u64, 0.),
                ];
                // Both sensors still look connected. Either the intended
                // mover or its competitor had a new handshake and rotation.
                if step >= 45 {
                    frame[changed].measurement_epoch += 1;
                }
                session.observe(f64::from(step) / 30., &frame);
            }
            assert_eq!(session.outcome(), Some(&Outcome::Interrupted));
            assert!(session.candidate_id().is_none());
        }
    }

    #[test]
    fn a_new_measurement_epoch_expires_a_pending_match_even_with_more_packets() {
        let mut session = trial(&["b"]);
        let current = sample("b", 2000, 0.);
        session.observe(3.1, &[current]);
        let resumed = Observation {
            measurement_epoch: current.measurement_epoch + 1,
            rotation_packets: current.rotation_packets + 1,
            ..current
        };
        assert!(!session.candidate_still_connected(&[resumed]));
        session.observe(3.2, &[resumed]);
        session.observe(3.3, &[resumed]);
        assert_eq!(session.outcome(), Some(&Outcome::CandidateDisconnected));
        assert!(!session.candidate_still_connected(&[resumed]));
    }
    #[test]
    fn reset_changed_devices_and_missed_observation_window_require_retry() {
        for interrupted in [
            sample("b", 1, 0.),  // Counter reset.
            sample("c", 60, 0.), // Replacement.
            sample("a", 60, 0.), // Duplicate, missing b.
        ] {
            let mut session = Session::start(0., &[sample("a", 0, 0.), sample("b", 0, 0.)]);
            for step in 1..=90 {
                let other = if step == 60 {
                    interrupted
                } else {
                    sample("b", step as u64, 0.)
                };
                session.observe(
                    f64::from(step) / 30.,
                    &[sample("a", step as u64, f64::from(step) * 0.04), other],
                );
            }
            assert_eq!(session.outcome(), Some(&Outcome::Interrupted));
        }
        let mut session = Session::start(0., &[sample("a", 1, 0.)]);
        session.observe(3., &[sample("a", 500, 2.)]);
        assert_eq!(session.outcome(), Some(&Outcome::Interrupted));
    }
    #[test]
    fn stale_samples_that_arrive_in_later_snapshots_are_not_new_motion() {
        let mut session = Session::start(0., &[sample("a", 1, 0.)]);
        for step in 1..=90 {
            let mut observation = sample("a", 1 + step as u64, f64::from(step));
            observation.rotation_age_seconds = 5.;
            session.observe(f64::from(step) / 30., &[observation]);
        }
        assert_eq!(session.outcome(), Some(&Outcome::NoMovement));
    }

    #[test]
    fn first_rotation_after_stale_repetitions_establishes_a_new_baseline() {
        let mut session = Session::start(0., &[sample("a", 0, 0.)]);
        for step in 1..=90 {
            let mut observation = match step {
                1..=12 => sample("a", step as u64, 0.),
                13..=45 => sample("a", 12, 0.),
                _ => sample("a", step as u64, 2.),
            };
            if (13..=45).contains(&step) {
                observation.rotation_age_seconds = (step - 12) as f32 / 30.;
            }
            session.observe(f64::from(step) / 30., &[observation]);
        }
        assert_eq!(session.outcome(), Some(&Outcome::NoMovement));
        assert_eq!(session.activities()[0].observed_degrees, 0.);
    }

    #[test]
    fn a_gap_can_go_stale_between_ui_frames_without_showing_a_stale_sample() {
        let mut session = Session::start(0., &[sample("a", 0, 0.)]);
        for step in 1..=90 {
            // A real 42° turn, then a hold. At frame 30 the old reading is
            // exactly 0.5 s old. Frame 31 already has the new orientation.
            let observation = match step {
                1..=15 => sample("a", step as u64, (3. * f64::from(step - 1)).to_radians()),
                16..=30 => Observation {
                    rotation_age_seconds: (step - 15) as f32 / 30.,
                    ..sample("a", 15, 42.0_f64.to_radians())
                },
                _ => sample("a", step as u64, 142.0_f64.to_radians()),
            };
            session.observe(f64::from(step) / 30., &[observation]);
        }
        assert_eq!(session.outcome(), Some(&Outcome::NoMovement));
        assert!((session.activities()[0].observed_degrees - 42.).abs() < 0.01);
    }

    #[test]
    fn slow_small_steps_accumulate_without_turning_stationary_noise_into_motion() {
        let mut session = Session::start(0., &[sample("a", 100, 0.), sample("b", 500, 0.)]);
        for step in 1..=180 {
            let time = f64::from(step) / 60.;
            let slow = sample(
                "a",
                100 + step as u64,
                f64::from(step) * 0.5_f64.to_radians(),
            );
            let noise = sample(
                "b",
                500 + step as u64,
                if step % 2 == 0 { 0.001 } else { -0.001 },
            );
            session.observe(time, &[slow, noise]);
        }
        assert_eq!(session.candidate_id(), Some("a"));
        let activity = session.activities();
        assert!(activity[0].observed_degrees > 88. && activity[0].observed_degrees < 91.);
        assert_eq!(activity[1].observed_degrees, 0.);
    }

    #[test]
    fn old_baseline_and_first_fresh_jump_do_not_count_as_captured_movement() {
        let mut old = sample("a", 100, 0.);
        old.rotation_age_seconds = 30.;
        let mut session = Session::start(0., &[old]);
        for step in 1..=90 {
            session.observe(f64::from(step) / 30., &[sample("a", 100 + step as u64, 2.)]);
        }
        assert_eq!(session.outcome(), Some(&Outcome::NoMovement));
        assert_eq!(session.activities()[0].observed_degrees, 0.);
    }

    #[test]
    fn packet_counter_magnitude_is_not_an_activity_weight() {
        let mut first = Session::start(0., &[sample("a", 100, 0.)]);
        let mut second = Session::start(0., &[sample("a", 10_000, 0.)]);
        for step in 1..=90 {
            let time = f64::from(step) / 30.;
            let angle = (time * std::f64::consts::TAU / 3.).sin();
            first.observe(time, &[sample("a", 100 + step as u64, angle)]);
            second.observe(time, &[sample("a", 10_000 + step as u64 * 20, angle)]);
        }
        assert_eq!(
            first.activities()[0].observed_degrees,
            second.activities()[0].observed_degrees
        );
        assert_eq!(
            first.activities()[0].observed_degrees_per_second,
            second.activities()[0].observed_degrees_per_second
        );
    }
}
