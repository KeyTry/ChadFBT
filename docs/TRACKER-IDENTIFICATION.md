# Identify a tracker by deliberate movement

ChadFBT remembers assignments between sessions. Use **Trackers** for first setup, a replacement or a changed strap location. To check ordinary connections, use the list on **Overview**.

## Match by movement

1. Choose a body location. The first empty required location is already selected. Expand **Optional locations** for feet and upper arms.
2. Click **Identify** for that location. During the three-second scan, turn the intended tracker roughly a quarter turn and back over one to two seconds. Other trackers can move. Make the target turn stand out.
3. Check the highlighted device and activity bars. The app compares the rotation it actually saw, so a very fast flick can be missed.
4. Check the destination and any replacement notice. If the location is wrong, choose the correct one before confirming. Click **Assign to** for that location only when the match is the device you moved.

The next empty required location is selected automatically. Once the six required locations are assigned, choose a location explicitly to replace it. Select **Back to Overview** to calibrate.

## Choose a device directly

Select a row under **Devices**, choose a body location and confirm the named assignment. You can also choose the location first. Selecting the same device again closes its details. Use **Unassign** to free its current location. Saved offline devices stay visible until they are unassigned or replaced.

Moving a tracker frees its old location. Replacing an assigned tracker frees the previous occupant, including an offline one. A core assignment change clears calibration. Assignment changes also clear adjustment history, the recent neutral reference and undo for heading recovery. Capture neutral again before adjusting mounts.

## When a suggestion is unavailable

- **No clear movement** means the app needs a larger or slower turn. **Try again** starts another scan.
- **Two movements were too similar** means the lead was too small. Give the intended tracker a larger turn, or choose it directly.
- An interrupted scan, a changed device list, a counter reset or a lost match requires a new scan. A transport backlog can leave a row **Awaiting** a new rotation. Rotate it gently after packet reception recovers.
- **Cancel** and **Try again** leave assignments untouched. A scan alone never saves an assignment.

## What the activity bars mean

The comparison uses actual received rotation counters and normalized quaternion changes observed during a bounded three-second window. Quaternion `q` and `-q` represent the same orientation and contribute no false motion. A new, recent sample inside the capture establishes the initial baseline; the detector never credits a jump from an old pre-capture quaternion. Repeated firmware-held tokens do not advance rotation counters and add no activity. An actual packet-counter advance can contribute its original recent sample even if the UI's current provenance label has since changed to held.

The detector measures turns from a reference orientation. It ignores changes below 0.75°, counts only the farthest excursion from that reference, and moves the reference each time the excursion reaches 10°. Slow turns accumulate while a few degrees of repeated wobble contribute very little. A stale rotation or an observed gap of more than half a second between fresh samples clears the reference so the next sample cannot score an unseen jump.

Each step contributes at most 25° to the score. A single bad orientation and the return to rest together cannot reach the 60° movement threshold on their own. Very fast turns can also be undercounted, especially at low update rates. If a quick flick fails, turn smoothly and back over a second or two.

The displayed **filtered rotation per second** divides this angular activity by elapsed observation time. A higher packet count alone adds no weight. This value measures neither the IMU sampling rate nor identification confidence.

One fast turn can be less visible to the app than a slower one of the same size. Strong repeated vibration can also score as movement. If the wrong tracker stands out, choose **Try again** or select the device directly.

Other trackers can move during capture. A suggestion requires at least three new observations after establishing a reference and at least 60° of observed activity. The leader must exceed the runner-up by at least 30° and reach at least 1.6 times its activity. This allows a clear turn to stand out even when another tracker moves substantially. Similar turns still require a retry.

These thresholds are usability heuristics. Motion alone cannot establish which tracker you intended to move or where it is worn. You select the body location and confirm the suggestion.

If any tracker begins a new measurement session during the scan, the app stops comparing those readings and asks for a retry. This includes a tracker that reconnects and sends a new rotation between screen updates, even when its identity stays the same and the packet count keeps increasing.

Activity scores freeze after three seconds. While the suggestion is visible, the app keeps checking the matched tracker in each snapshot. If it disappears, disconnects, starts a new measurement session, enters transport quarantine, has a duplicate identity or shows a drop in its rotation counter, the suggestion expires. A later reconnection requires a new scan. Other trackers can disconnect after the comparison ends without affecting the match.

The implementation is independent of tracker firmware changes and uses the existing native app model. It does not add another network listener or restart a running tracker session.

## Validation

Synthetic tests exercise a deliberate turn among several moving sensors at 20, 30 and 60 snapshots per second, with different packet and observation rates. They also cover similar turns, small leads, vibration, an isolated orientation spike competing with a real turn, slow turns, quaternion sign flips, stale gaps between frames, held samples, candidate dropout, packet-counter resets and interrupted captures. Tests cover reconnection between snapshots during both capture and confirmation. They check that scores remain fixed after capture and a lost match stays invalid after reconnection. Physical identification usability and worn-body assignment still need live validation.

A separate app-boundary regression verifies that quarantined queued rotations cannot identify or confirm a tracker, while subsequent clean motion can.
