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
  (state 2). It disables motor commands for the duration of the test, skips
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
| 6 · Reference capture | Stand upright. All four landmarks must stay within 0.02 normalized units per axis of their initial locations for at least 0.50 s across distinct frames. A LiDAR leg candidate from a scan at most 0.50 s old supplies the reference range. Lost framing, movement or missing odometry restarts positioning. |
| 7 · Laser zeroing | The state records a single base setpoint (horizontal 0°, vertical 0°). Hardware feedback is unavailable, so the state waits. To test the next state, explicitly construct `Main(..., simulate_laser_zero=True)`. The UI labels this confirmation as simulated. |
| 2 · Posture checking | The camera stays active. The calibrated 0–100 score measures the retained vertical shoulder-to-hip span relative to the captured upright span. Unusable or expired observations clear the score. |

Reference segments are horizontal at the measured shoulder and hip midpoints.
Dashed lines show the saved segments on the analyzed image. The reference
range is the Euclidean distance to a leg candidate and assumes it belongs to
the framed person. Keep the same distance and camera framing during scoring.
The threshold values are experimental. The reference and score live in memory
for this run. The UI receives state updates through `/local/calibration` even
while waiting for the first image.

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
