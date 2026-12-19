# ChadFBT user guide

Open `chadfbt.exe` in the portable bundle. Keep the helper, OpenVR client DLL and driver folder with it. The completed Windows bundle runs without development tools.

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

A dash in the battery column means no current level is available. Click a row for its firmware, timing, raw orientation and acceleration details. Previously confirmed optional trackers can also be required for a new neutral capture. Reconnect or unassign one if Overview identifies it as missing.

## Calibration controls

During a capture, the countdown and **Cancel capture** stay available from any page. Escape also cancels. The app pauses output during the check. A result stays on Overview until dismissed or superseded. Review **Movement details** for individual segment progress, warnings and headset direction when available.

**Retry movement** reuses a valid recent neutral pose for up to five minutes. Return to the same position and face the same direction first. A neutral capture has up to three additional seconds to find stable readings. Movement needs at least three seconds and half a second with every core segment ready. After 30 seconds the app explains any blockers. If neutral failed, start the full procedure again.

In **Settings → Tracking** you can change the following preferences.

- **Calibration audio** offers **Voice + tones**, **Tones only** and **Silent**. **Test sound** checks Windows audio before you put on the headset. Speech uses an installed Windows voice with tones as a fallback. Your streaming software determines whether the default Windows audio device reaches the headset. Spoken prompts identify the current step and can suggest a correction while you move.
- **Update eye height during live calibration** is on by default. A successful live neutral capture can adopt the stable average headset height when the difference exceeds 1.5 cm and stays within the configured tolerance, normally ±20 cm. A change over 5 cm is announced with voice guidance. A rejected capture keeps the original height. Switch this off to keep a manual value.
- **Held ski pose** offers an alternative to movement calibration. Choose **Capture neutral** on Overview, then **Capture forward bend**. Face the same way with feet flat and parallel, knees forward and hips back. Lean forward comfortably. Your pelvis can tilt less than your chest. After the countdown you have up to ten seconds to settle. Use **Ski pose guide** for the illustration. **Switch to movement calibration** restores the daily action.

Both procedures depend on how you stand and move. Unknown mounting makes it impossible to verify anatomical uprightness from the first neutral capture alone. Sideways movement can look like a different mounting direction. Knees turned outward can bias the estimated leg directions. During live movement calibration the headset provides forward evidence from its neutral direction and neck travel during the bow. The stance heading filter can refine estimates later when enabled. Desktop calibration lacks this absolute reference. See the [movement method](research/motion-calibration.md) and [ski pose method](research/functional-mounting.md) for the assumptions and synthetic checks.

### Manual mounting

In **Settings → Manual mounting**, use **Capture neutral** if requested. This leaves your preferred calibration method intact. Select a tracker and inspect the raw axes alongside the body preview. **Bend direction** preserves the captured neutral pose. **Physical mount trim** adjusts local X, Y and Z and can change the standing tilt. Drag a handle or use the sliders, apply the change and check the actual motion. **Confirm direction** is available for an unconfirmed tracker after the worker has accepted the values and a measured reading is available. **Undo adjustment** and **Reset this tracker** affect the selected tracker.

Confirmation is your assessment of the motion. Movement and ski pose calibration solve the six core roles. Optional feet and upper arms need manual confirmation to supply measured segment orientations. Assignment changes clear the neutral reference and adjustment history.

## Preview and output

Before calibration, **Scale guide** shows reference proportions. After calibration, joint positions are estimates. Ring markers show core tracker locations. The floor arrow and compass show the reference direction. Choose **Front**, **Back** or **Side**, drag to orbit, right-drag to pan, or scroll to zoom. Double-click to reset the camera. The axes button shows sensor orientations or target names. Pausing and expanding affect only the view.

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

SteamVR-side events never clear the calibration. A new helper session (SteamVR restarted), a change of SteamVR's raw-to-standing transform (driver restart, switching between controllers and hand tracking, relocalisation, recenter), headset gaps and hands or controllers appearing or disappearing are all routine. What decides is whether the headset's standing-space pose stayed physically continuous: within plausible head motion for the elapsed time nothing changes; a jump (a recenter) rotates the calibration by the jump's yaw, using the transform's exact yaw when it agrees with the jump. After a gap longer than 2 s (SteamVR restarted, headset idle) the calibration is kept on the assumption that the same headset in the same room reports the same standing space; the stance heading filter starts with wider uncertainty and you hear once "Tracking resumed. If the body faces the wrong way, double tap to reset heading." Only an assigned tracker that really rebooted clears the calibration ("A tracker restarted. Triple tap to calibrate."). None of this has been exercised yet against a real SteamVR restart, input-mode switch or recenter; see [validation notes](VALIDATION.md). A tracker that has appeared is reported out of range at its last valid position when its pose is lost, and disconnected when the app stops sending for more than 1 s; how SteamVR and VRChat display those states has not been checked live. Missing or grey trackers alone do not establish that the driver failed to load.

**Overview** displays the calibration result. A live height rejection includes the actual headset height, configured eye height and permitted range. Leaning toward the desktop to click a button can take you outside this range. Use the countdown to stand upright. If the reading is still wrong, check the eye-height setting and the headset’s floor alignment before trying again. Desktop preview skips the live headset check.

For read-only integration diagnostics while SteamVR is already running, `chadfbt-anchors.exe --inspect` prints standing-space HMD height and presence/validity of the eight ChadFBT output slots. It sends no tracker poses and does not start SteamVR. Slot names describe the driver's serial identities, not verified SteamVR body-role assignments.

`chadfbt-anchors.exe --assign-core-roles` explicitly assigns the six core virtual trackers to Waist, Chest, Left/Right Foot and Left/Right Knee through SteamVR's settings API, then reads the values back. SteamVR must already be running. Other devices and elbow roles are preserved. This is a setup command; normal app startup and `--inspect` do not change roles. A partial failure reports which writes succeeded and exits with an error.

## Estimator layers (experimental)

Use **Settings → Estimator** to control each layer independently. Synthetic tests exercise the behavior of these layers. Their effect on worn accuracy needs separate measurement. See the [design and limitations](research/stance-anchored-estimator.md) and [synthetic results](research/stance-heading-results.md).

- **Stance heading filter.** While a foot is standing still, the IMU leg chain has to reproduce
  how the headset actually moved. The mismatch estimates each sensor's heading drift, including
  the whole-body drift that joint constraints cannot see. It needs a live headset and movement:
  a perfectly still user gets no correction. It cannot see a strap that rotated around the limb.
- **Contact-aware legs.** A planted foot is held in place, the hips are shifted toward
  consistency with it, the knee is re-solved so bone lengths stay exact, and planted feet are
  kept flat. Foot contact is inferred, never measured.
- **Motion prediction.** Each sensor is extrapolated along its measured rotation rate to the
  moment of solving. A silent tracker means "still", never "keep turning".
- **Headset extrapolation** advances the headset position by its reported velocity over its age.
- **Preserve calibration on recenter.** A headset tracking jump (including a recenter reported by a
  SteamVR transform change) rotates the stored heading references instead of discarding
  calibration; a transform change without a headset jump changes nothing.
- **Send angular velocity to SteamVR** is off by default: the frame SteamVR expects for that field
  is unverified. Linear velocity and pose age are always sent.

**Diagnostics** shows solve rate, packet-to-solve latency, per-sensor heading corrections with
their uncertainty, contact states and foot locks. Those numbers describe the model's internal
consistency, not tracking accuracy.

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
cargo run -p chadfbt -- --analyze-heading C:\path\to\session.jsonl --report C:\path\to\new-heading-report.json
cargo run --release -p tracking-core --example benchmark
```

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
| `crates/chadfbt-app` | Network worker, recording/replay, profiles, OSC and native UI |
| `driver` | Original OpenVR driver/helper, build, registration, pinned upstream SDK |
| `docs/research` | Source-backed comparison and integration research |

Read [the research plan](RESEARCH-PLAN.md), [the core's exact behavior](../crates/tracking-core/README.md), [validation evidence](VALIDATION.md), the [SlimeVR source review](research/slimevr-internals.md) and the [literature review](research/literature-review.md). Measured foot articulation, body-proportion fitting, sensor clock mapping, mounting-twist estimation, torso acceleration heading and learned priors remain active research work. Claims of superiority require matched worn comparisons, not feature counts or synthetic tests.
