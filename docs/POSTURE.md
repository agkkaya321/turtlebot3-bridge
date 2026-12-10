# NextStep posture analysis

Analysis runs on the Mac. The Raspberry Pi supplies JPEG frames through the
existing bridge; MediaPipe does not need to be installed on the robot.

## Prepare the Mac with internet access

Use a Python virtual environment compatible with MediaPipe:

```bash
# Only if no virtual environment exists yet:
python3 -m venv .venv
.venv/bin/python -m pip install -r client/next_step/posture_analysis/requirements.txt
curl -fL -o client/next_step/posture_analysis/pose_landmarker_lite.task \
  https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/1/pose_landmarker_lite.task
```

`opencv-contrib-python` provides `cv2` and is also used by MediaPipe. Do not
install another OpenCV distribution in the same environment. The model and
`.venv/` are ignored by Git. Prepare both before joining the isolated robot
network; the client does not download them automatically at startup.
Set `Main(pose_model="PATH")` or `POSE_MODEL` to use another model.

## Run a test without command-line arguments

From the repository root, start the tunnel and UI with `./start.sh`.
In a second terminal, activate the prepared environment and run:

```bash
source .venv/bin/activate
python3 client/next_step/main.py
```

With the environment activated, `python3` uses its installed dependencies.
The script has no argument parser. Select the test at the bottom of
`client/next_step/main.py`, leaving exactly one call enabled:

```python
if __name__ == "__main__":
    robot = Main()

    # Choose one test: comment out the other call.
    robot.camera_test()
    # robot.user_follow_test()  # Motors are enabled; use Main(dry_run=True) to disable them.
```

- `camera_test()` starts the camera and MediaPipe through `posture_checking`
  (state 2), the only state in this test. It disables motor commands for the duration of the test, skips
  motor readiness and unrelated telemetry requests, and displays analysis in
  the UI's main camera view. It still reads the real camera through the bridge.
  This is the default selection; the original dry-run setting is restored on exit.
- `user_follow_test()` starts LiDAR following (state 1) and can move the robot.
  Change the constructor to `Main(dry_run=True)` to calculate commands without
  sending movement commands. This still accesses the real bridge and sensors.

Stop the current test with Ctrl+C before switching to the other one. Both
methods run the FSM loop and preserve shutdown handling.

If the ports printed by `start.sh` differ from the defaults, edit the
constructor in the same block:

```python
robot = Main(
    url="http://127.0.0.1:8000",
    ui_url="http://127.0.0.1:8080",
    hz=10,
    dry_run=True,
    # pose_model="/path/to/model.task",
)
```

Dimensions can also be supplied through `Main(measurements=...)`; see
[GUIDE_ROBOT.md](GUIDE_ROBOT.md). No Rust rebuild is needed for client changes.

## Guided calibration

At the bottom of `client/next_step/main.py`, use
`robot.camera_test(calibration=True)` as the single active test call. This
mode reads odometry, LiDAR and camera data with wheel commands disabled.
The operator positions the robot. The camera panel shows the current state
and the condition it is waiting for. Keep one person in front of the robot.
The terminal prints each state on entry, including when `Main.verbose` is
false. During calibration it also reports changes in the waiting condition,
the captured reference distance, and simulated laser confirmation when enabled.

| FSM state | Condition for advancing |
| --- | --- |
| 5 · Repositioning | Three recent odometry readings below 0.005 m/s and 0.02 rad/s, then a newer image with visible shoulders and hips. Readings are spaced beyond the 0.20 s odometry freshness window. Image time is Mac receipt time. |
| 6 · Reference capture | Stand upright. All four landmarks must stay within 0.02 normalized units per axis of their initial locations for at least 0.50 s across distinct frames. For live calibration, a scan at most 0.50 s old must show two leg candidates with their midpoint within ±0.5° of straight ahead, including when mechanical homing is disabled. Lost framing, movement or missing odometry restarts positioning. |
| 7 · Laser zeroing | Reports the level reference derived from the captured LiDAR position. With `level_servo_home=True`, requests the saved ESP home once and checks both reported setpoints and positions. Simulation advances without servo I/O. |
| 2 · Posture checking | The camera stays active. The calibrated 0–100 score measures the retained vertical shoulder-to-hip span relative to the captured upright span. Unusable or expired observations clear the score. |

Reference segments are horizontal at the measured shoulder and hip midpoints.
Dashed lines show the saved segments on the analyzed image. The reference
range is the Euclidean distance to a leg candidate and assumes it belongs to
the framed person. Keep the same distance and camera framing during scoring.
The threshold values are experimental. The reference and score live in memory
for this run. The UI receives state updates through `/local/calibration` even
while waiting for the first image.

On each guided run, reference capture calls the same `axis.py` function as
the standalone LiDAR tool on the current scan. A stable pose and a fresh
two-leg pair give `robot.calibration_axes.x`, `.y` and `.z`, expressed as
(LiDAR forward, left, up). The state updates the scene snapshot while waiting
for centering and retains the accepted snapshot once it leaves capture.
Re-entering repositioning clears the previous axes and transforms.

`robot.transform` holds the robot pose. The keys `"robot"`, `"camera"` and
`"user"` in `robot.transforms` expose the scene objects. Each
in-memory `Transform` has a `Vector3` position (metres) and Euler
rotation (degrees in [0, 360)). The scene uses the robot ground anchor
(1, 0, 1) from `OBJECT_POS_ROT.csv`. Scene X points toward the leg midpoint,
Y points up and Z points to the right of X. A model's local forward is +Z,
so a robot facing scene +X has a Y rotation of 90 degrees. The robot and
camera are modelled level, with their forward directions aligned to LiDAR
forward. The camera is assumed directly above the robot anchor at
`Measurements.camera_height_m`. The user ground position is measured
relative to that anchor; facing the robot is an assumed orientation.

The scanner reports forward and left coordinates in metres. The laser and
LiDAR are assumed to share a horizontal origin on a level robot. The LiDAR
height defaults to 0.214 m and the emitter height to 0.315 m, giving a vertical
separation of 0.101 m. Projecting the leg reference to the emitter height gives a yaw of
`atan2(left, forward)` and a level pitch of 0°. Both horizontal coordinates
come from the same scan.

For the next step, both aiming states subtract the empirical shin-to-foot
offset from the captured forward distance. Without a capture they use the configured
person distance. Each state subtracts one step length from that initial
distance and places its target half the total foot spacing to its side.
Entry uses the lower ends of the configured ranges (0.25 m step and 0.25 m
total spacing by default). `compute_next_step_angle(step_length_m, foot_spacing_m)`
returns horizontal and vertical beam angles in radians. Horizontal is positive
toward the robot's left, vertical is negative toward the floor. The states
print the angles once on entry without moving the servos.

**Ground-target geometry to verify on the robot (2026-12-09).** With the
robot level on a flat floor, projecting a shin detected at scan height
(about 21 cm) onto the floor preserves its horizontal coordinates. For a
floor target, the vertical leg of the aiming triangle is the full 31.5 cm
from the emitter to the floor. The roughly 10 cm between the instruments
is their vertical separation when comparing sensor reference frames.

Two assumptions remain to be checked empirically. First, compare the
projected midpoint of the shins with the midpoint of the actual foot
placements; shin inclination or staggered feet can shift that reference.
Second, measure the emitter's lateral offset from the LiDAR (configured
as 2 cm to the robot's left). The step-angle calculation currently uses
a common horizontal origin. On an empty floor, mark both expected targets
and record the forward and lateral error of each laser spot. This will
help determine whether to account for the emitter offset when aiming.

### Test footstep zone occupancy from LiDAR scans

With the HTTP tunnel open and the robot stationary, run either command.
Set `BRIDGE_URL` to the tunnel URL if the bridge uses a different port.

```bash
python3 client/next_step/lidar_footsteps_same_line.py --radius-cm 8
python3 client/next_step/lidar_footsteps_successive.py --radius-cm 8
```

Each script waits up to 10 seconds for two leg candidates in a scan at most
0.5 seconds old. Acquisition, occupancy and cluster diagnostics use a sector
centered on LiDAR forward. The default extends 20 degrees to each side, with
the existing range limit of less than 3 m. Set `--half-angle-deg` on either
script to adjust it. A cluster must lie entirely inside the sector, including
its boundaries. The same-line pre-projection clearance check covers the front
half-disk. Each script prints the mean (x, y) of each cluster and the midpoint
of those two means. Each cluster contributes equally regardless of ray count.
The person is assumed to face the robot. The direction of travel runs from
that midpoint toward the robot, including for an off-center starting position.
The operator observed a 25 cm discrepancy. The trial estimates the initial
foot line by shifting the measured shin midpoint 0.25 m toward the robot along
this axis. Adjust `Measurements.shin_to_foot_m` to tune this empirical value.
Advances are measured from this corrected line. For a measured depth of 1.744 m,
the foot line is at 1.494 m and the first 0.25 m step is at 1.244 m.
Foot 1 is the person's left. Lateral spacing is the measured separation
perpendicular to the direction of travel. With the default 0.25 m advance,
the first scenario places both feet on the 0.25 m line. The second places
left, right and left at advances of 0.25, 0.50 and 0.75 m.

The occupancy and preview modes use read-only telemetry. The trial displays the intended point
and the predicted spot for every step. The ray starts at the configured emitter
position (default 0.020 m left of the LiDAR and 0.315 m above the floor) using
the planned beam angles rounded to whole degrees. The printed offset is the
distance between these two floor points. Use the predicted spot for the floor
mark when testing the radius. The axes and targets stay fixed for the trial.

Each step waits for a fresh pair of estimated foot positions outside the circle.
The same fixed shift converts subsequent shin centers into estimated foot
positions for occupancy. Diagnostics and projection clearance use raw clusters.
Either estimated foot inside the circle can confirm occupancy. Distinct ROS scan timestamps
must span 0.30 s. Leaving the circle, losing the selection, stale readings,
out-of-order scans or a gap over 0.25 s interrupt the hold. Polling the same
scan twice adds no time. The terminal reports the nearest center distance,
radius and hold duration. Compare an on-mark placement, a near miss and a
brief pass to tune the trial radius. The initial 8 cm is experimental.

The trial needs a bridge build exposing `sensors.scan.data.stamp` in
`GET /telemetry`. Add `--preview` to print the initial plan and exit,
including with older bridge versions.

To compare the calculated angles with actual floor spots, place two shin-sized
reference objects in front of the stationary robot. Run either script with
`--project` and mark the printed floor coordinates. Each line gives horizontal
alpha, signed vertical beta and the absolute A/B servo setpoints. All targets
must fit the 0–180 degree servo travel before motion begins.
With `lidar_footsteps_successive.py --project`, the initial pair starts the
left, right, left servo sequence automatically. With the same-line script,
remove the objects, clear the beam path and type `PROJECT` for a clearance scan.
Both scripts hold each target for five seconds, return to (8, 140) for five
seconds between targets, and return home at the end.
The optical zero and axis directions remain mounting assumptions.

To inspect a projection block, use `--diagnose-clusters` on either footstep
script. Press Enter once with the person out of the scan area (leave furniture
in place), then again with the person in position. Each snapshot lists centers
(x forward, y left), widths and point counts for 5–20 cm candidates. The
summary compares minimum counts of 4 and 5 on that same scan. IDs apply only
within one snapshot. The second snapshot includes the distance to the nearest
room candidate when available. Use `--min-cluster-points N` for a single
diagnostic threshold. A projection block prints distances to the initial left
and right centers from the actual blocking scan.

Mechanical calibration uses the fixed home previously stored on the ESP.
On 2026-12-09 the operator reported that the laser and camera share the
same orientation at the saved home. The ESP display showed A (tilt) at 8°
and B (pan) at 140°, both at target. For this mounting reference the laser's
rotation relative to the camera is (0°, 0°, 0°), so its scene rotation at
home equals the camera's scene rotation for the current calibration.
The emitter is powered continuously; the software cannot blank the beam.
The power-on orientation and ESP angles alone do not establish optical level.
The UI server terminal (normally `./start.sh`) prints the first ESP reading
for A and B and then changes in target, arrival status or saved home for each
channel. Servo A controls vertical tilt and servo B controls horizontal pan.
The printed position is the controller's reported angle. Verify on an empty
bench that the saved home points straight ahead
and level before selecting `Main(ui_url=ui_url, level_servo_home=True)`. Both legs
must be visible and their midpoint must be within half a degree of straight
ahead (half the servo command resolution). Reposition the robot manually if
the midpoint is off center. The reported ESP positions describe the controller
state. Optical alignment depends on the mount. Calibration never saves a new
home. An ESP error requires restarting the calibration. For geometry and
posture scoring without servo commands use `simulate_laser_zero=True`.
`Main(dry_run=True)` also simulates the servo home in this sequence.

## Simulate forward lean with static landmarks

Run `python3 simulation/forward_lean.py` from the repository root. Edit
`PERSON_HEIGHT_M` and the four normalized `(x, y)` pairs in each scenario.
The order is left shoulder, right shoulder, left hip and right hip (MediaPipe
11, 12, 23 and 24). For the robot client, enter the person's height with
`Main(measurements=Measurements(person_height_m=1.80))`.

The simulation assumes a frontal view at fixed distance and framing. Its
upright 1.80 m reference has a shoulder-to-hip span of 0.30 image heights.
It scales that reference in proportion to the entered height, assuming the
same torso proportions. The score is the observed vertical midpoint span
divided by the upright span, multiplied by 100, clamped to 0–100 and rounded
to an integer. The categories are Poor (0–50), Moderate (51–75) and Good
(76–100). The examples produce 100, 70 and 40.

Apparent torso shortening is an experimental proxy. Depth changes and bending
backward can also change the projected span. The live detector continues to
report its existing absolute-deviation score.

## Camera display and lifecycle

The main camera view shows visible landmarks and skeleton connections on the
exact analyzed frame. While MediaPipe is active, the UI uses this local stream
instead of requesting a second raw stream from the robot. If analysis becomes
inactive or expires, it returns to the raw camera feed.

**Pause** freezes the view and suspends its image requests; the Python detector
continues processing. **Capture** saves the displayed image with its landmarks.
The display follows the frame's rotation and dimensions in portrait or landscape.
Restart the UI server if it was already running before an update.

Analysis continues indefinitely when no pose is detected. Startup prints
"MediaPipe started" with the model and UI URL. The console then reports
"Pose detected", "No pose detected" or "Waiting for an image". After the
initial report, normal status changes must persist for one second before
being logged, so brief detection misses do not flood the console. This only
debounces messages; images and landmarks are not held or fabricated.
An empty MediaPipe result does not prove that no person is in the image.
Analysis errors are reported immediately, including when a previous result is
still fresh. Ctrl+C or a state exit releases the detector. Repeated Ctrl+C
during the worker join is handled while cleanup continues (up to six seconds);
a worker that remains alive is reported rather than silently forgotten.
**The UI, bridge and Raspberry Pi remain running.**

OpenCV/MediaPipe technical logs (information, warnings and debug), including
native C++ output, are filtered. Errors remain visible. A disconnected camera,
an invalid stream or a missing MediaPipe response is reported; absence of a
person does not trigger an automatic shutdown. Displayed analysis expires after
3 seconds so an old posture does not remain on screen if the process disappears.

### Missing landmarks with a partially visible person

Seeing only the upper body can make pose detection fail; the unchanged default
MediaPipe confidence thresholds are 0.5. Check framing before changing them.
Include the shoulders and hips for pose detection, and the legs and feet for
step analysis. Adjust the camera position or tilt to frame the person. Use the
UI rotation control only to correct the image orientation of a physically
rotated camera; software rotation alone cannot reveal body parts outside the
camera's field of view.

The client forwards all 33 landmarks when MediaPipe produces a pose. The UI
draws only points inside the image with visibility at least 0.5. Low-visibility
or missing feet must not be treated as measured foot positions. A frame with
no detected pose clears the previous landmarks instead of freezing them.

Completed results are published by a separate worker, immediately after the
callback, without waiting for the next camera response. The latest image and
its own landmarks stay paired. The publisher clears the UI on exit after any
in-flight publication, preventing a late packet from restoring stale points.

The upstream MediaPipe package can log a failed Clearcut diagnostic upload
on an offline network; this has been [reported upstream](https://github.com/google-ai-edge/mediapipe/issues/6291).
That message alone does not establish a pose detection failure. Native errors
remain visible; no telemetry-disabling setting is assumed by this client.

## macOS executable in build/

After preparing `.venv` and the model, select the test and configure `Main(...)`
at the bottom of `main.py`, then build from the repository root:

```bash
.venv/bin/python -m pip install 'pyinstaller==6.22.3'
./build-client.sh
```

The script uses [PyInstaller](https://pyinstaller.org/en/stable/usage.html)
to create `build/nextstep/nextstep` with Python, OpenCV, MediaPipe and the posture
model included. It does not run the executable after building.

Keep the **entire `build/nextstep/` directory**, including `_internal/`, when
copying it. The executable targets macOS and the build Mac's architecture
(Apple Silicon for the existing build). It does not run on the Raspberry Pi
and does not require `.venv` at runtime. Build outputs and caches remain in
`build/`, which is ignored by Git.

After `./start.sh`, launch it in a second terminal:

```bash
./build/nextstep/nextstep
```

The executable runs the test selected in `main.py` when it was built.
**Rebuild after changing the selected test or constructor settings.**
There are no `--state`, `--dry-run`, `--url`, `--ui-url` or `--pose-model`
options. Set `dry_run=True` in the constructor before building to disable
movement. `POSE_MODEL` can override the bundled model when no explicit
`pose_model` is configured. Ctrl+C stops the selected test; the bridge and UI
remain open and are still launched separately by `start.sh`.

The previous macOS ARM64 build was checked against a local fake HTTP bridge:
both modes with movement disabled, MediaPipe analysis of a synthetic JPEG with
no person, publication of the analyzed frame and clean Ctrl+C shutdown.
Those checks predate the removal of the argument parser; the executable has
not been rebuilt or revalidated for this change. They do not validate hardware.

## Components and HTTP routes

- `BridgeClient.camera_frame(after)`: requests `GET /camera/frame?after=N`
  through the tunnel and returns `(jpeg, frame_nb)`, or `None` for HTTP 204,
  with a 4-second HTTP timeout.
- `decode_live_stream.py`: `LiveStreamDecoder.get_image()` decodes the JPEG
  into `(bgr_frame, timestamp_ms)`; `bgr_to_rgb()` converts it to RGB.
  Receipt timestamps strictly increase. After HTTP 204, the cursor resets to
  recover from a restarted bridge.
- `posture_detector.py` replaces `mediapipe_test.py`. A worker acquires
  frames, supplies `rgb_frame` and `timestamp_ms` to `detect_async()` and
  prepares the latest result. A separate publisher sends it to the UI without
  waiting for the next acquisition. The callback retains the exact frame
  associated with the landmarks. HTTP and MediaPipe work do not block the 10 Hz FSM loop.
- `POST /local/posture` on the **Mac's UI server** receives
  `{timestamp_ms, image, poses}`: a base64 JPEG and up to one pose containing
  33 `{x, y, visibility}` landmarks. `{stopped: true}` clears the result.
- `GET /local/posture` returns the latest result with `active` and `age_ms`,
  or `{active: false, image: null, poses: []}` after expiration. Data stays in
  memory and is not sent back through the robot.

The historical `decode_image.py` and `openCV_test.py` examples are independent
tutorial scripts, not FSM components.

API reference:
[MediaPipe PoseLandmarker — LIVE_STREAM and detect_async](https://developers.google.com/edge/api/mediapipe/python/mp/tasks/vision/PoseLandmarker).
MediaPipe may skip frames while busy, so the UI draws on the callback frame
rather than a different stream frame.

## Verify without a robot

```bash
.venv/bin/python -B -m unittest discover -s client -p 'test_*.py'
python3 -B -m unittest discover -s ui -p 'test_*.py'
```

Tests cover acquisition, JPEG decoding and color conversion (when OpenCV is
installed), waiting without an absence timeout, stale results, log filtering,
state exit and display expiration. They do not validate posture tracking on
the C270 or a clinical score.

Previous local checks used MediaPipe 0.10.35 and OpenCV 4.14.0: a real
LIVE_STREAM callback on frames without a person served by a fake HTTP bridge,
and UI cleanup on exit. Skeleton rendering was checked in Chrome with
33 synthetic points. Person detection and tracking on the real C270 stream
remain unconfirmed.

On 2026-11-30, the user-provided 480×270 camera JPEG was replayed locally with
the existing lite model and unchanged confidence thresholds: 30/30 detections
in VIDEO mode and 30/30 in LIVE_STREAM mode. The corrected client also sent
the matching JPEG and 33 landmarks to a temporary real HTTP UI server; all ten
sampled snapshots were active with a pose, and shutdown cleared the UI in
about 0.2 seconds. No source photo was added to the repository. This validates
offline replay and publication, not sustained tracking on the live robot stream.
