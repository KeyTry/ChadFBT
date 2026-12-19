# ChadFBT native interface review

Reviewed on Windows on December 19, 2026. This review covers the redesigned interface before integration with v0.2.0. It describes simulated states and the commands sent from them. See the [validation record](docs/VALIDATION.md) for release checks. The linked captures and simulation harnesses are local evidence in the ignored `local-data` directory.

## Visual targets and renders

| State | Design target | Implementation |
| --- | --- | --- |
| Overview with six connected trackers and desktop preview | Overview concept (`local-data/design/overview-concept.png`) | Overview render (`local-data/design/qa-gpu-ready-overview-1598x984-100pct.png`) |
| Trackers with a suggestion awaiting confirmation | Trackers concept (`local-data/design/trackers-concept.png`) | Trackers render (`local-data/design/qa-gpu-setup-candidate-1598x984-100pct.png`) |

Each full concept is 1597 × 985 pixels. The corresponding native viewport is 1598 × 984 logical points, captured at 1598 × 984 pixels. The images were compared at 1× using the full client area, allowing one pixel of difference on each axis. CSS sizing does not apply to the native egui interface. At 1240 × 780 points the 100% (`local-data/design/qa-gpu-ready-overview-1240x780-100pct.png`), 125% (`local-data/design/qa-gpu-ready-overview-1240x780-125pct.png`) and 150% (`local-data/design/qa-gpu-ready-overview-1240x780-150pct.png`) captures are 1240 × 780, 1550 × 975 and 1860 × 1170 pixels respectively. Layout comparisons use pixels divided by the scale factor.

The native screenshots were rendered offscreen through WGPU using the application widgets, fonts, projection and synthetic state. The harness identifies itself as **SIMULATION**, disables the tray and asserts that output is off and no target is valid. It has no live tracker receiver. Render logs were checked for errors and panics. This is a native Windows executable with no browser or browser console.

## Comparison

- **Layout.** Both full views retain a left rail of about one sixth of the client width, four destinations, a title with headset and SteamVR state, and two content columns. The Overview uses the first column for height, calibration and tracker rows. Trackers uses it for devices. The right column switches from the camera to body locations and confirmation.
- **Type.** Windows Segoe UI regular, semibold and bold keep titles, actions and helper text distinct. The smaller render keeps all six required labels and uses a shorter headset button. The small headset view (`local-data/design/qa-gpu-headset-overview-900x600-100pct.png`) shows the measured and configured values together.
- **Color.** Dark graphite surfaces separate the control panels. Lavender identifies primary actions and selections. Mint, amber, red and gray are accompanied by status text or counts. The mixed state (`local-data/design/qa-gpu-mixed-overview-900x600-100pct.png`) distinguishes held, waiting and offline readings.
- **Graphics.** Lucide glyphs replace the illustrative controls, including a neutral monitor icon for SteamVR. The perspective grid, articulated figure, six rings and facing cue are drawn from the app model. The arrow points along the projected forward axis. The expanded view (`local-data/design/qa-gpu-ready-expanded-1598x984-100pct.png`) retains camera controls.
- **Copy and state.** The concept's height arrows became a direct click, type or drag field. A missing headset disables measurement. The action changes to **Recalibrate by movement** once calibrated. The fixture starts with six unassigned trackers, so its match targets Chest instead of the concept's remaining calf. Each motion bar reports a filtered score. Assignment requires the named confirmation even when the motion is clear.

## Corrections and evidence

| Finding | Change | Verification |
| --- | --- | --- |
| P1. Previous first screen (`local-data/design/02-original.jpg`) placed height (`local-data/design/03-original-height.jpg`) and calibration (`local-data/design/04-original-calibration.jpg`) below the fold. | Grouped the three daily tasks on Overview, with the camera in a separate column. | Restored window (`local-data/design/qa-gpu-ready-overview-1180x720-100pct.png`) and pointer tests at eight sizes. |
| P1. Previous tracker setup (`local-data/design/05-original-trackers.jpg`) repeated assignment controls. Background motion could veto a clear suggestion. | Separated occasional setup, accepted either selection order and ranked filtered turns. A restart expires a pending match. | Pending match (`local-data/design/qa-gpu-setup-candidate-900x600-100pct.png`), interruption (`local-data/design/qa-gpu-setup-disconnected-900x600-100pct.png`), detector tests and the [validation record](docs/VALIDATION.md). |
| P1. A cancelled height edit could still issue a command. Calibration or recovery could collide with another dialog. | Discarded drafts on Escape, blocked underlying actions and made confirmations mutually exclusive. | Interaction tests cover height, cancellation, recovery loss and explicit clear. Movement at minimum size (`local-data/design/qa-gpu-ready-motion-900x600-100pct.png`) keeps the clock and Cancel in view. |
| P1. A selected output could look healthy with invalid poses, a failed local send or an unworn headset. | Separated pose validity, local errors and Auto presence. Stopped workers hide cached status. | Worker and UI tests cover failure, retry, seated use and reconnect. Receiver unavailable (`local-data/design/qa-gpu-blocked-overview-900x600-100pct.png`) and stopped worker (`local-data/design/qa-gpu-stopped-overview-900x600-100pct.png`) have distinct states. |
| P2. Wide, short windows clipped the lower rows, and a long output label clipped in the narrow rail. | Scaled row heights to the available vertical space and made the compact status fit. | 1080 × 600 (`local-data/design/qa-gpu-ready-overview-1080x600-100pct.png`), 1430 × 820 (`local-data/design/qa-gpu-ready-overview-1430x820-100pct.png`) and visible-label checks at 900 × 600. |
| P2. The disabled primary label and timer against its moving fill were hard to read. | Used muted text on a dark disabled surface and moved the timer beside the scan heading. | No devices (`local-data/design/qa-gpu-empty-overview-1180x720-100pct.png`) and scan in progress (`local-data/design/qa-gpu-setup-identifying-900x600-100pct.png`). |

The focused checks above use whole-window captures to preserve the relationship between the rail, active control and preview. Scrolling is intentional for additional trackers, extended messages, optional locations and technical details.

## Scope of the result

The 20 scripted UI workflows use actual egui events and isolated command channels. The release ZIP was extracted, checked against its manifest and exercised in headless mode with an isolated profile. A later native check of the pre-integration Windows build covered manual height entry, Escape, validation, persistence across restart, empty tracker setup, optional locations and hiding and restoring the window from the tray. Live worn calibration, real tracker motion, sound playback and receiving applications remain unverified. The screenshots and counts above describe the redesign before integration with the v0.2.0 feature set. The software checks do not establish tracking accuracy.

## Final result

passed
