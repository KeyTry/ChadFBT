# ChadFBT user guide

Open `chadfbt.exe` in the portable bundle. Keep the helper, OpenVR client DLL, `chadfbt.vrmanifest` and driver folder with it. The completed Windows bundle runs without development tools.

ChadFBT is a research build. The [validation record](VALIDATION.md) distinguishes synthetic tests, earlier worn sessions and outstanding checks. Accuracy against other tracking software remains unmeasured.

## Everyday tracking

**Overview** opens with your connections, eye height, calibration and body preview together. The top right shows headset and SteamVR helper availability. The lower left shows the current output and the selected mode. Click it to change output settings.

1. **Connect.** Close any other tracker server using UDP 6969. Turn on the trackers on the same reachable local network as the PC. Saved locations reconnect automatically. For live tracking, start SteamVR through your usual headset software. ChadFBT connects when SteamVR becomes available and reconnects when it returns.
2. **Check locations.** On first use or after changing equipment, open **Trackers**. The six required locations are Chest, Hip, both thighs and both calves. Choose a location, click **Identify**, turn that tracker a quarter turn and back over one to two seconds, then confirm the highlighted match. Other trackers can move. Alternatively select the device and location directly. See [Identify a tracker](TRACKER-IDENTIFICATION.md) for replacements and optional sensors.
3. **Set eye height.** Measure from the floor to your eyes while standing. Click the number to type in centimetres and press Enter, or drag it to adjust. Escape cancels a typed edit. With a fresh headset pose, **Use headset** gives you three seconds to stand upright. The compact window labels this button **Headset**. Check the SteamVR floor level first. A height change rescales body dimensions and requires a fresh calibration.
4. **Calibrate.** Click **Calibrate by movement**. Stand tall with your feet under your hips, arms relaxed, head and torso facing forward. Stay still during the three-second countdown and the neutral check. At **Move now**, bow forward once, then lift each knee twice or do two slow squats. Keep the knees pointing forward and avoid twisting. The movement phase finishes automatically.
5. **Check the result.** Return upright and try a few bends and turns. The desktop preview is local. For VR, put on the headset, check the output status, assign the virtual body roles in SteamVR and complete VRChat’s avatar calibration when needed.

**Hide to tray** leaves tracking running. Click the tray icon or reopen the executable to restore the window. Use **Exit ChadFBT** in the tray menu to quit completely. If the tray is unavailable, closing the window exits.

## Read the connection list

The connected count refers to recent device traffic. The ready count covers usable rotations at the six required body locations. An assigned device can be offline and a connected device can lack a usable orientation.

| Reading | What to do |
|---|---|
| Rate in Hz | The app is receiving measured rotations. The rate counts received rotations, which can slow down at rest. |
| Held | A previous rotation is being reused with reduced confidence. Move the tracker gently to refresh it. |
| Stale or Awaiting | Check the device and rotate it to send a fresh reading. Earlier queued readings may have been discarded. |
| Offline | Check power and Wi-Fi. A saved location remains assigned until you change it. |
| Unassigned | Select the row or open **Trackers** to give it a location. |

A dash in the battery column means no current level is available. Click a row for its firmware, timing, raw orientation and acceleration details. When a device reports Wi-Fi signal strength or sensor temperature, hover over its row or open its details to see those readings.

## Calibration controls

During a capture, the countdown and **Cancel capture** stay available from any page. Escape also cancels. The app pauses output during the check. A result stays on Overview until dismissed or superseded. Review **Movement details** for individual segment progress, warnings and headset direction when available.

**Retry movement** reuses a valid recent neutral pose for up to five minutes. Return to the same position and face the same direction first. A neutral capture has up to three additional seconds to find stable readings. Movement needs at least three seconds and half a second with every core segment ready. After 30 seconds with the core trackers alone, or 45 seconds with optional trackers taking part, the app explains any blockers. If neutral failed, start the full procedure again.

In **Settings → Tracking** you can change the following preferences.

- **Calibration audio** offers **Voice + tones**, **Tones only** and **Silent**. **Test sound** checks Windows audio before you put on the headset. Speech uses an installed Windows voice with tones as a fallback. Your streaming software determines whether the default Windows audio device reaches the headset. Spoken prompts identify the current step and can suggest a correction while you move.
- **Update eye height during live calibration** is on by default. A successful live neutral capture can adopt the stable average headset height when the difference exceeds 1.5 cm and stays within the configured tolerance, normally ±20 cm. A change over 5 cm is announced with voice guidance. A rejected capture keeps the original height. Switch this off to keep a manual value.
- **Held ski pose** offers an alternative to movement calibration. Choose **Capture neutral** on Overview, then **Capture forward bend**. Face the same way with feet flat and parallel, knees forward and hips back. Lean forward comfortably. Your pelvis can tilt less than your chest. After the countdown you have up to ten seconds to settle. Use **Ski pose guide** for the illustration. **Switch to movement calibration** restores the daily action.

Both procedures depend on how you stand and move. Unknown mounting makes it impossible to verify anatomical uprightness from the first neutral capture alone. Sideways movement can look like a different mounting direction. Knees turned outward can bias the estimated leg directions. During live movement calibration the headset provides forward evidence from its neutral direction and neck travel during the bow. The stance heading filter can refine estimates later when enabled. Desktop calibration lacks this absolute reference. See the [movement method](research/motion-calibration.md) and [ski pose method](research/functional-mounting.md) for the assumptions and synthetic checks.

### Optional feet and upper arms

You can assign up to four more trackers in **Trackers**. Check the list on **Overview** before you start. Optional movement calibration has synthetic test coverage only. Worn use with ten trackers and output to SteamVR or VRChat still need validation.

- **Neutral.** Point both feet forward and keep them flat. Let your arms hang at your sides. Only fresh, stable optional trackers join the capture. Once the six core locations are ready, the app can wait up to two seconds for a moving optional tracker. A missing or moving optional tracker never prevents the six from calibrating. Repeat neutral to include a tracker that missed this step.
- **Feet.** Lift each knee twice. Let the foot hang with toes pointing down.
- **Upper arms.** Stand upright after the bow and raise both arms straight forward to shoulder height twice. The app ignores arm movement while the chest tilts more than 10°.
- **Results.** If the six core trackers are ready, the app waits for optional trackers until the last second of the longer movement window. It reports any it could not calibrate. Retry movement to finish a tracker that passed neutral. Without a usable mount the app infers foot orientation from the shin and leaves that side’s elbow output off.

### Manual mounting

In **Settings → Manual mounting**, use **Capture neutral** if requested. This leaves your preferred calibration method intact. Select a tracker and inspect the raw axes alongside the body preview. **Bend direction** preserves the captured neutral pose. **Physical mount trim** adjusts local X, Y and Z and can change the standing tilt. Drag a handle or use the sliders, apply the change and check the actual motion. **Confirm direction** is available for an unconfirmed tracker after the worker has accepted the values and a measured reading is available. **Undo adjustment** and **Reset this tracker** affect the selected tracker.

Confirmation is your assessment of the motion. Movement calibration can solve the optional feet and upper arms as well as the six core roles. With the held ski pose, use manual confirmation for optional trackers. Assignment changes clear the neutral reference and adjustment history.

## Preview and output

Before calibration, **Scale guide** shows reference proportions. After calibration, joint positions are estimates. Ring markers show the six core locations and assigned optional locations on visible limbs. They indicate sensor status. Positions come from the body model. The floor arrow and compass show the reference direction. Choose **Front**, **Back** or **Side**, drag to orbit, right-drag to pan, or scroll to zoom. Double-click to reset the camera. The axes button shows sensor orientations or target names. Pausing and expanding affect only the view.

Use **Settings → Tracking → Tracking output** to choose a mode.

| Mode | Behavior |
|---|---|
| Auto | Uses desktop preview without a worn headset. Routes valid live poses to SteamVR when the headset is available and calibration is aligned. |
| SteamVR | Waits for a headset and live calibration, then sends valid poses to the OpenVR driver. |
| VRChat OSC | Waits for live tracking and sends OSC to VRChat. The last pose may remain visible after output stops. |
| Desktop only | Ignores the headset and sends nothing. Switch to Auto to measure height from the headset. |

**SteamVR ready** and **OSC ready** mean all target poses are valid and the app has no current local send error. They cannot confirm that SteamVR or VRChat received the poses. **Output error** indicates a local socket or send failure. Click the output indicator for details. **No valid poses** and **Partial output** describe which targets can currently be used. Check **Diagnostics → Output confidence** for individual targets and their evidence.

When calibrating on desktop, choose one forward direction for the entire procedure. When a worn headset appears, stand upright and still for about a second, looking straight ahead with your torso and legs aligned. With a usable calibration the app can align the body to the headset and start live output.

Auto estimates whether the headset is worn. At startup or after a long loss of tracking, a fresh pose near your standing eye height is needed to leave desktop preview. A headset resting on a low desk can show as online while output stays off. Once Auto sees the headset at standing height, sitting or kneeling keeps the session active while fresh poses continue. A missing anchor always stops valid live output.

**Estimate desktop movement** uses inferred supporting-foot contact to estimate displacement, including lowering the body in a squat. It is experimental and enabled by default. Jumps and movement without informative leg motion can be hard to recover. Switch it off for a fixed reference. Calibration resets estimated displacement and recenters the view.

### SteamVR installation

On a new installation, register the bundled driver with `driver/registration.ps1 -Action install`. SteamVR needs `steamvr.activateMultipleDrivers=true` to use these devices alongside another headset driver. Avoid publishing duplicate body targets from multiple applications. See [validation notes](VALIDATION.md) for the development installation.

### Calibration or grey SteamVR trackers

The driver can be registered while no virtual trackers are visible: it adds a tracker to SteamVR only when the app first sends a valid pose for it, so trackers the app cannot drive (such as elbows without upper-arm sensors) never appear. **Desktop only** or **VRChat OSC** mode, a running calibration countdown or capture, incomplete neutral/direction calibration, a desktop calibration not yet aligned to the headset, or a missing valid headset anchor means no valid body poses are published to SteamVR. Check the output indicator, then open **Diagnostics** for individual targets. Once calibration and alignment succeed, assign virtual tracker roles in SteamVR or use `--assign-core-roles` below.

SteamVR-side events never clear the calibration. A new helper session (SteamVR restarted), a change of SteamVR's raw-to-standing transform (driver restart, switching between controllers and hand tracking, relocalisation, recenter), headset gaps and hands or controllers appearing or disappearing are all routine. What decides is whether the headset's standing-space pose stayed physically continuous: within plausible head motion for the elapsed time nothing changes; a jump (a recenter) rotates the calibration by the jump's yaw, using the transform's exact yaw when it agrees with the jump. After a gap longer than 2 s (SteamVR restarted, headset idle) the calibration is kept on the assumption that the same headset in the same room reports the same standing space; the stance heading filter starts with wider uncertainty and you hear once "Tracking resumed. If the body faces the wrong way, double tap to reset heading." Only an assigned chest, hip, thigh or calf tracker that really rebooted clears the calibration ("A tracker restarted. Triple tap to calibrate."); a rebooted foot or upper-arm tracker affects only itself (see [Optional trackers: heading and guards](#optional-trackers-heading-and-guards)). None of this has been exercised yet against a real SteamVR restart, input-mode switch or recenter; see [validation notes](VALIDATION.md). A tracker that has appeared is reported out of range at its last valid position when its pose is lost, and disconnected when the app stops sending for more than 1 s; how SteamVR and VRChat display those states has not been checked live. Missing or grey trackers alone do not establish that the driver failed to load.

**Overview** displays the calibration result. A live height rejection includes the actual headset height, configured eye height and permitted range. Leaning toward the desktop to click a button can take you outside this range. Use the countdown to stand upright. If the reading is still wrong, check the eye-height setting and the headset’s floor alignment before trying again. Desktop preview skips the live headset check.

For read-only integration diagnostics while SteamVR is already running, `chadfbt-anchors.exe --inspect` prints standing-space HMD height and presence/validity of the eight ChadFBT output slots. It sends no tracker poses and does not start SteamVR. Slot names describe the driver's serial identities, not verified SteamVR body-role assignments.

With SteamVR running, open **Settings → Tracking**. **Assign 6 SteamVR roles** sets Waist, Chest, Left/Right Foot and Left/Right Knee. With upper-arm sensors assigned, **Assign 8 SteamVR roles** includes both elbows. These controls run `chadfbt-anchors.exe --assign-core-roles` or `--assign-all-roles` and read back the requested settings. Other devices are preserved. A partial failure can leave successful changes applied. Normal startup and `--inspect` leave the roles alone.

**Start with SteamVR (experimental; not yet run against SteamVR).** With SteamVR running, **Start with SteamVR** in **Settings → Tracking** registers this ChadFBT folder with SteamVR (`chadfbt-anchors.exe --register-startup`: the bundled `chadfbt.vrmanifest` plus SteamVR's auto-launch flag) and reports whether SteamVR accepted it. **Do not start with SteamVR** (`--unregister-startup`) turns the flag off and removes the registration; `--startup-status` prints what SteamVR currently has. Registration needs the packaged folder, where the manifest sits next to `chadfbt.exe`, and stores that folder's full path. What is expected but not yet observed: SteamVR starts `chadfbt.exe` each time it starts and lists ChadFBT under **Settings > Startup / Shutdown > Choose startup overlay apps** (SteamVR only offers auto-launch for applications declared as overlays, so the manifest declares one although ChadFBT draws nothing in the headset); after moving the folder, registering again from the new location replaces the old registration; and ChadFBT, which does not exit on its own when SteamVR does, is left running. If ChadFBT is already open when it is started again, its window is brought forward instead of a second copy starting.

## Estimator layers (experimental)

Use **Settings → Estimator** to control each layer independently. Changes are saved to the profile. Wait for calibration to finish or cancel it before making changes. Synthetic tests and replays exercise these controls. Their effect on worn accuracy needs separate measurement. See the [design and limitations](research/stance-anchored-estimator.md) and [synthetic results](research/stance-heading-results.md).

- **In the app:** each layer as a whole (including the three
  *Optional trackers · heading* switches), the prediction lead, the foot lock tolerance, foot
  planting and the legacy drift correction.
- **Only when replaying a recording** (`--replay FILE --dump OUT --estimator JSON`, see
  [Recordings and diagnostics](#recordings-and-diagnostics)): the parts inside a layer and their
  tuning. For Contact-aware legs these are `leg_ik.root_correction_enabled`,
  `foot_lock_enabled`, `flat_foot_enabled`, `support_floor_enabled` (pull-down) and
  `floor_clamp_enabled` (raise below the floor). Three rules are ablated through their numbers:
  the thigh part of the standing-floor rule by setting `support_thigh_full_tilt_rad` and
  `support_thigh_zero_tilt_rad` to π or more, the squat rule by setting
  `squat_bow_start_tilt_rad` and `squat_bow_full_tilt_rad` above π/2, and the measured
  knee-angle guard by a large `knee_flex_slack_rad` (π). The stance filter's and the contact
  detector's settings are under `stance` and `contact`. The optional tracker heading layers' tuning is under `optional_heading` (for example `{"optional_heading":{"enable_foot_anchor":false}}`).
- **No switch at all:** the backward-lean rule (pull-down budget and lock limits), the fade-out
  for gaps the budget cannot explain, and the soft full extension of the knee solve. The shin
  part of the standing-floor rule shares its thresholds with the flat-foot rule and cannot be
  changed separately from it.

- **Stance heading filter.** While a foot is standing still, the IMU leg chain has to reproduce
  how the headset actually moved. The mismatch estimates each sensor's heading drift, including
  the whole-body drift that joint constraints cannot see. It needs a live headset and movement:
  a perfectly still user gets no correction. It cannot see a strap that rotated around the limb.
- **Stationary yaw-drift hold.** This experimental option holds core tracker headings when both the tracker and the live headset appear still. A slow pivot may be mistaken for drift. It is off by default.
- **Contact-aware legs.** A foot guessed to be planted is locked horizontally, the hips are
  shifted a bounded distance toward consistency with it, and the knee is re-solved so bone
  lengths stay exact. A planted foot without a foot tracker is shown flat while its shin is near
  upright. Foot contact and hip position are inferred, never measured.
  - *Standing and squatting legs* (thigh and shin both near upright, or a folded thigh under a
    torso bowed forward by more than about 20–35°): the support foot is assumed to be on the
    floor. The hips and legs may be lowered to put it there, by an amount that grows when the
    torso bows forward or sideways; a backward lean earns nothing. If the foot is further above
    the floor than that amount can explain (a jump, a step, a stool), it is left where the model
    puts it. A planted foot near the floor is held at floor height.
  - *Seated and lying legs* (thigh beyond about 60–80° from vertical with an upright or reclined
    torso, or shin beyond 40–60°): no floor assumption. The foot's height follows the body
    model, so "locked" does not mean a fixed height, and the lock may not change the knee angle
    the thigh and shin sensors measure by more than about 1°; beyond that the ankle slides
    along the leg instead of the knee bending. With a backward-leaning or supine torso the lock
    also lets go sooner, so a slowly moved leg is followed.
  - A chair and a parallel squat fold the legs the same way. Only the forward bow of the torso
    tells them apart, so leaning well forward on a seat is treated as a squat.
  - Feet below the floor always raise the body, in any pose.
- **Foot lock tolerance** (0.5×–2.0×, default 1.0×; available while Contact-aware legs is on)
  sets how far the body model may disagree with a planted foot before the lock lets go. 1.0× is
  about 7 cm for one foot and 10 cm of disagreement between two planted feet; the slider scales
  both (`leg_ik.lock_break_m` and `leg_ik.anchor_pair_break_m`, from their defaults). Lower:
  feet release sooner and slide more. Higher: feet stay planted longer, and a wrongly planted
  foot is held further before it releases. A bowed torso widens both radii on top of this. It is
  a tuning preference, not a validated accuracy setting. The value is applied when the slider
  is released and saved with the other switches.
- **Foot planting** (0.5×–2.0×, default 1.0×; available while Contact-aware legs is on) sets how
  readily a foot counts as planted for the foot lock: lower makes feet lift off more easily and
  take longer to count as planted, higher makes them plant sooner and stay planted through more
  movement. About 1.4× is how the lock behaved before 2026-11-17. Very low values can let standing
  feet un-plant during upper-body movement, which brings leg jitter back. Since 2026-11-17 the
  foot lock and the stance heading filter use separate contact gates, and this slider changes
  only the foot lock's; the heading filter keeps its own, stickier gate, so a foot can count as
  heading evidence while it is not locked. It controls the ankle pin and the flat foot. It does
  not decide where the hips are while both feet stand: in double support the hips stay anchored
  to both feet by the drift correction's gate even while the pin has let go, so a released foot
  then shows small leg-model motion instead of the hips following the chest. Starting a step from
  two feet, the lifting foot shows about half its motion until it is released. Foot lock tolerance
  decides how far the model may
  disagree with a planted foot before the lock lets go; Foot planting decides when a foot counts
  as planted in the first place. Both are tuning preferences, not validated accuracy settings.
- **Motion prediction.** Each sensor is extrapolated along its measured rotation rate to the
  moment of solving. A silent tracker means "still", never "keep turning". Sudden stops can
  overshoot briefly.
- **Prediction lead** (0–30 ms, default 0; available while Motion prediction is on) advances each
  tracker's own rotation by this much to offset latency. Joint positions are not led: they come
  from the body model at the current time, and SteamVR extrapolates them from the sent velocity.
  If **Send angular velocity to SteamVR** is also on, SteamVR extrapolates rotation as well, so
  use one or the other. Larger leads overshoot more on sudden stops; 0 ms is the safest setting.
  The value is applied when the slider is released. (Before 2026-11-17 the lead also moved the
  joints, which made them rougher without predicting them better.)
- **Headset extrapolation** advances the headset and controller positions by their reported
  velocity over their age, at most 30 ms. Orientation is not extrapolated, and calibration gates
  use the raw pose. It assumes SteamVR's velocity is current.
- **Preserve calibration on recenter.** A headset tracking jump (including a recenter reported by a
  SteamVR transform change) rotates the stored heading references instead of discarding
  calibration; a transform change without a headset jump changes nothing.
- **Send angular velocity to SteamVR** is off by default: the frame SteamVR expects for that field
  is unverified. Linear velocity and pose age are always sent.
- **Experimental drift correction** is the older knee-hinge heading adjustment described under
  [Recovery and experimental correction](#recovery-and-experimental-correction). It is off by
  default and does nothing while the stance heading filter is on.

### Optional trackers: heading and guards

Foot and upper-arm trackers have no magnetometer, and the stance heading filter covers only the
six core trackers, so three further switches (all on by default; they do nothing without an
assigned foot or upper-arm tracker, and are greyed out then) hold their heading. All three are
hypotheses checked on synthetic data only; none has been shown to reduce drift on a worn body,
and none eliminates drift: the absolute heading reference remains the headset. Model, equations
and failure modes: [optional-heading.md](research/optional-heading.md).

- **Foot heading from the ankle.** The ankle is treated as a hinge about the shin's sideways
  axis, so the foot tracker is turned slowly toward its shin's heading, leaving a few degrees for
  toe-out. A foot that disagrees with its shin by a lot, or bends beyond the normal ankle range,
  for half a second is *not trusted*: the inferred foot is shown until it agrees again. Needs a
  foot tracker calibrated by movement. Limit: a foot deliberately held turned against the shin is
  slowly drawn back.
- **Planted foot anchors the shin.** While a foot is judged planted and its tracker is not turning,
  any slow heading change is treated as drift and cancelled; after a short settle that foot's
  heading steadies its shin inside the stance heading filter, and through the knee, hip and chest
  links the rest of the body. A foot turning fast is never treated as planted. Needs *Foot heading
  from the ankle*; anchoring the shin also needs the stance heading filter and a live headset
  (without them only the hold and the fast-turn veto act). Limits: a slow pivot on the spot is
  mistaken for drift and cancelled, a wrong "planted" guess freezes a moving foot's heading, and
  the foot still drifts while it swings, so this bounds drift rather than removing it.
- **Upper-arm heading from the hand.** With a tracked hand or controller that moved recently, the
  elbow should sit one forearm length from the wrist; the upper arm's heading is turned slowly
  until it does. Needs hand or controller tracking; with the hand at rest, out of reach or not
  tracked nothing changes. An elbow that stays far from the hand is shown with lower confidence,
  never removed, because the controller may simply not be in the hand. Limits: a controller that
  is not in the hand, or wrong arm lengths, bias the elbow heading.

When an optional tracker is assigned, the section shows one line per optional tracker: its state
in plain words, the residual (feet: ankle disagreement in degrees; arms: elbow-to-hand
disagreement in centimetres), the total heading the layer has turned it since calibration, and
the badges *not trusted — using inferred foot*, *elbow disagrees with hand* and *planted —
anchoring the shin*; with a foot and the stance filter on, also the ankle-prior update counts.
These describe the layers' own state, not tracking accuracy.

**A restarted optional tracker** no longer voids the whole calibration (a restarted chest, hip,
thigh or calf tracker still does). A restarted foot tracker is not trusted until the ankle
correction has re-aligned it by itself (with *Foot heading from the ankle* off it stays
inferred until the next movement calibration); a restarted upper-arm tracker publishes no elbow
until you calibrate by movement again. The app says which tracker restarted and what happens.

**Diagnostics** shows solve rate, packet-to-solve latency, per-sensor heading corrections with
their uncertainty, contact states and foot locks. Those numbers describe the model's internal
consistency, not tracking accuracy.

### Sitting and lying down

Sitting and lying have **not been validated on a worn body**. Low hips and raised legs were
reported in both the app view and the avatar, including lying in bed. Mechanisms that produce
such errors were reproduced on synthetic seated and lying poses and changed, and on those
synthetic poses the output now stays close to the simulated body. Whether that fixes what you
see is exactly what needs checking.

What to expect:

- The hips have no position sensor. Their height comes from the headset through a simple torso
  model with fixed proportions. Nothing knows how high your chair or bed is. Slouching or
  tilting the pelvis back while seated can leave the modelled hips a few centimetres low, and a
  wrong split between torso and leg length, which standing does not reveal, shifts the seated
  hips as well.
- Seated and lying legs are shown as the sensors measure them. Feet are not pulled to the floor,
  so seated feet that really are on the floor can float or sink a little when the body
  proportions are off.
- While sitting down or standing up, the hips can still be pulled down briefly: the thighs are
  not yet level, or the torso leans forward as it does in a squat.
- Leaning well forward on a seat (more than about 20–35°) is treated as a squat: the feet are
  pulled to the floor again, which is wrong if they are off the floor or on a rung.
- Lying on your side or face down is less protected than lying on your back: only the leg angles
  keep the floor assumption away there.

What **Contact-aware legs** does there: with it on, planted feet are still locked horizontally and
the hips still shift slightly toward them, but the standing-floor assumption and any knee bending
beyond the measured angle are off for those legs. With it off you see the plain chain from the
headset down, with nothing locked.

How to help validate:

1. Calibrate standing as usual. Do not recalibrate while seated or lying to hide an offset.
2. Start **Record session** before the calibration if you can, so the session can be replayed.
3. Sit on a seat of known height with both feet flat on the floor and your back upright. Check
   whether the hips sit at seat height, the thighs are level and the feet are on the floor.
   Then lean back, and lean well forward, once with the feet on the floor and once lifted.
4. Lie flat on your back with straight legs, on the floor if possible, then on a bed. Move your
   head a little: the legs should stay flat and not lift at the knees. Move one leg slowly
   sideways: the shown leg should follow. Try lying on your side as well.
5. Do a deep squat with the feet flat: the feet should stay on the floor.
6. In each pose, switch **Contact-aware legs** off and on without moving. A difference is the
   contribution of this layer; no difference points at mounting, body proportions or the torso
   model instead.
7. Note the pose, the seat height and what you saw. Recordings stay local; see
   [Recordings and diagnostics](#recordings-and-diagnostics).

Background, mechanisms and open questions:
[seated and lying investigation](research/seated-ik-investigation.md).

## Recovery and experimental correction

Use **Recover heading** on Overview after live calibration, in **Settings → Tracking** or through **Open heading recovery** in the tray. Stand upright and still with your head and torso facing the same direction. Confirm the request. Recovery checks stability and headset height before adjusting bounded heading offsets. It preserves mounting and body dimensions. **Undo recovery** removes the last recovery adjustment while preserving subsequent corrections.

**Hands-free taps on chest or hip** is off by default. Enable it under **Settings → Tracking → Heading & gestures**. While otherwise still, tap the same chest or hip tracker firmly with your fingertips.

- **Double tap** requests heading recovery after a live calibration. The pose still has to pass the normal checks.
- **Triple tap** starts movement calibration in the current session, or cancels a capture already in progress. Double taps during calibration are ignored.

A sequence ends after 0.7 seconds without another tap. Single taps and four or more taps do nothing. The recognizer filters out comparable simultaneous impacts on other trackers, strong tracker rotations, soft pushes and impulses without a quiet interval. **Last gesture** shows recognition or rejection information when available. With voice guidance enabled, listen for the request and its result.

A gesture only requests recovery. The app still requires stillness, an upright headset at standing height and a torso direction within 20° of the headset within eight seconds. A small head-only turn can look like shared heading drift. Synthetic checks cover taps, movement and packet timing. Deliberate worn triples and audio routing to a headset require live verification.

**Settings → Estimator → Experimental drift correction** controls the legacy knee correction. This correction is off by default. The stance heading filter has its own knee prior and suppresses the legacy correction when enabled. The legacy correction uses recent flexion and compatible joint-axis geometry to reduce bounded *relative* thigh/calf heading disagreement. It cannot determine which IMU drifted, cannot remove common heading drift, and can incorrectly reduce a real anatomical twist. The synthetic benchmark explicitly demonstrates this counterexample. The research plan proposes an estimator that tests the observability of each correction and uses independent evidence to reject harmful updates.

The core also contains a separate sliding-window **shadow estimator** and a [two-landmark heading experiment](research/contact-heading.md). These produce research hypotheses and diagnostics without changing live output. The shadow estimator reports the common-yaw nullspace and can reject a joint-model candidate when independently supplied physical evidence disagrees. Its raw-acceleration validation helper requires measurements the current stock firmware stream does not supply.

SlimeVR firmware suppresses unchanged rotations. A tracker that completed its handshake, reports a healthy sensor and keeps its packet sequence continuous can therefore show **Held**: a low-confidence estimate based on the last measured rotation and continuity/liveness assumptions. This applies to any firmware version string, including DIY builds, and to extension sensors. The actual sample age remains visible, confidence is capped at 45%, and the heading filter never treats a held orientation as motion evidence (a planted foot stays locked through it). A lost packet revokes the hold only when it could plausibly have been the last rotation of a movement; sensor errors, reconnects and transport silence always revoke it. Gently rotate a tracker once if it is awaiting its first new measurement. This is compatibility with the firmware's behavior, not proof of a new measurement or a remedy for silent sensor failure.

## Outputs and coordinate conventions

- Core: right-handed meters, +Y up, -Z forward, XYZW quaternions.
- Firmware adapter: an explicit world-basis conversion, separate from mounting calibration.
- OpenVR bridge: versioned loopback protocol (v2 carries linear and angular velocity and pose age), WXYZ quaternion wire order and explicit raw/standing transform. The driver submits each pose from its own receive thread as it arrives. Invalid/stale targets are marked invalid after 100 ms; a tracker reports "connected, out of range" during transient loss and disconnects only after a second of silence from the app. **The app, helper and driver must come from the same build.**
- Output mode: Auto (default) and SteamVR send to the OpenVR driver, VRChat OSC sends OSC, Desktop only sends nothing. Exactly one sink is active at a time.
- VRChat OSC: optional mutually exclusive output to `127.0.0.1:9000`, reflected into Unity's left-handed space with Z-X-Y Euler application order. OSC has no implemented per-tracker invalidation message; stopping sends does not guarantee that VRChat immediately clears its last pose. Use SteamVR for the primary PC validation path.

The SteamVR helper reads the runtime's left/right controller-role poses. Steam Link can expose hand tracking, but hand-only availability through those legacy pose roles requires testing. This implementation does not fabricate missing hand anchors or claim a complete skeletal-hand API integration.

## Recordings and diagnostics

Profiles, diagnostic exports and recordings live in `%LOCALAPPDATA%/ChadFBT`. The output mode (default Auto) and the automatic eye-height switch are saved in the profile; nothing is sent until a calibration of this session is valid for live use. Profiles preserve assignments, dimensions and mounting data but require fresh session alignment because IMU yaw origins may change after reboot.

In **Diagnostics**, choose **Record session** before neutral calibration to capture replayable inputs, anchors, configuration changes and solver outputs. While recording, **Stop recording** remains in the sidebar. **Save diagnostic snapshot** exports a local report. Diagnostic snapshots include identities, firmware, packet health and current estimates; they stay local. Recordings started after calibration require a new captured calibration for valid deterministic replay. Movement calibration is recorded as `motion_begin`, `motion_finish` and `motion_cancel` events and replayed through the same core calls; recorded frames carry the session's per-segment status (refreshed at most every 0.1 s). A possible SteamVR tracking-space event is recorded as `tracking_space_event` (with the transform's yaw when it was a pure yaw) and a desktop calibration carried over to the headset as `align_to_headset`; replay feeds them to the core, which reaches the same decisions from the recorded headset poses. An automatic eye-height update is recorded as a `configuration` record before its `calibrate` record. In Desktop only mode the recorded anchors are empty, exactly what the core saw. Older recordings with `rebase` events still replay.

Developer commands:

```powershell
cargo test --workspace
cargo run -p chadfbt -- --headless --seconds 30
cargo run -p chadfbt -- --replay C:\path\to\session.jsonl
cargo run -p chadfbt -- --replay C:\path\to\session.jsonl --dump C:\path\to\out.jsonl --every 10
cargo run -p chadfbt -- --analyze-heading C:\path\to\session.jsonl --report C:\path\to\new-heading-report.json
cargo run --release -p tracking-core --example benchmark
```

`--headless --seconds N` (1–3600, default 30) runs the tracking worker without a window and prints
a snapshot as JSON. `--replay FILE` alone replays a recording without any network output.

`--replay FILE --dump OUT.jsonl` re-solves the recorded inputs with the current code and writes the
solved frames (joints, segments, targets, estimator diagnostics). Its output is what the model
computes from real inputs; it has no ground truth and is not an accuracy measurement. Options:

- `--every N` writes every N-th solved frame (default 1).
- `--estimator JSON` or `--estimator @FILE` merges a JSON object into the recorded estimator
  configuration before it is applied, for example a file containing
  `{"leg_ik": {"support_floor_enabled": false}}` or `{"enable_leg_ik": false}`. Top-level keys
  are `enable_prediction`, `prediction_lead_secs`, `enable_hmd_extrapolation`,
  `enable_auto_rebase`, `enable_stance_heading`, `enable_leg_ik`, and the `contact`, `stance`
  and `leg_ik` groups. Invalid values are rejected. This is the only way to switch the parts
  inside a layer.
- `--raw-dimensions` keeps the recorded body dimensions instead of applying the chest-to-hip
  normalisation the app applies when it loads a profile.

Scripts in `tools/`:

- `build.ps1` builds the driver, helper and the release application (`-DebugBuild` for a debug
  build); release builds remap source paths so the binary does not contain the builder's
  directory names.
- `package.ps1` assembles the portable bundle in `dist\ChadFBT` with documentation, dependency
  licenses and checksums (needs Python for the license step).
- `collect-licenses.py` copies dependency license texts from Cargo's local sources; called by
  `package.ps1`.
- `probe-trackers.py` is a bounded, LAN-only receiver that captures tracker datagrams to
  `local-data` without changing tracker configuration; close other tracker servers first.
- `analyze-wire.py` summarises such a capture (packet types, firmware names) without printing
  addresses or tracker identifiers.
- `capture-window.ps1` saves a screenshot of the running ChadFBT window for UI checks.

`--analyze-heading` streams an existing JSONL recording into the offline relative-heading shadow estimator before starting any single-instance service, tracker receiver or VR output. The report must be a **new file**; an existing file is never overwritten. The reader bounds line size and record count, and the JSON report is limited to 256 KiB. Malformed or incompatible input returns an error without creating a report. Missing original measurement timestamps in older recordings are excluded rather than treated as fresh data.

The report separates preview-calibrated, live-HMD and unanchored eligible pairs, counts held/reused/invalid inputs and epoch resets, and includes the last report and largest proposed model-relative angle for each leg. Production yaw corrections are removed before fitting. No independent witness is invented and no correction is applied. A model candidate cannot distinguish consistent real twist from drift or establish tracking accuracy. An empty or uncalibrated recording explicitly reports **zero eligible pairs**, rather than a successful tracking experiment.

`CHADFBT_NO_HELPER=1` prevents starting the anchor helper for isolated tests. A process running under a restricted execution account may have different network access from the normal desktop application. No Codex-managed firewall restriction is changed by this project.

## Build and package

Requires Rust stable, Visual Studio 2022 C++ tools and Windows SDK. The supplied direct MSVC build does not require CMake; a CMake project is also available under `driver/`.

```powershell
.\tools\build.ps1
.\tools\package.ps1
```

The release build statically links the Rust application's C runtime. The portable bundle contains the native application, anchor helper, official OpenVR client DLL and tracker driver. It is unsigned development software; code signing, installer/update design and broad Windows compatibility testing are pending.

## Source organization

| Component | Responsibility |
|---|---|
| `crates/tracker-protocol` | Original bounded firmware-wire parser and response encoders |
| `crates/tracking-core` | Calibration, shared kinematic chain, contact hypotheses, stance heading filter, leg IK, prediction, recovery, research shadow estimators, tests |
| `crates/steamvr-bridge` | Versioned local IPC and validation |
| `crates/chadfbt-app` | Network worker, calibration flows, tracker identification, tap gestures, voice prompts, output modes, recording/replay/analysis, profiles, OSC and native UI |
| `driver` | Original OpenVR driver/helper, build, registration, pinned upstream SDK |
| `docs/research` | Source-backed comparison and integration research |

Read [the research plan](RESEARCH-PLAN.md), [the core's exact behavior](../crates/tracking-core/README.md), [validation evidence](VALIDATION.md), the [SlimeVR source review](research/slimevr-internals.md) and the [literature review](research/literature-review.md). Measured foot articulation, body-proportion fitting, sensor clock mapping, mounting-twist estimation, torso acceleration heading and learned priors remain active research work. Claims of superiority require matched worn comparisons, not feature counts or synthetic tests.
