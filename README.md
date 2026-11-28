# Laundry teleoperation

A fixed iPhone tracks two 80 mm image markers with ARKit. The station maps each marker’s relative translation and orientation to the matching arm from the instant the operator engages the clutch. The default backend simulates both arms. The optional robot backend uses ROS 2 rosbridge.

## Desktop preview

Use Python 3.11+ on the laptop. On a trusted private LAN:

```sh
python3 -m venv .venv
. .venv/bin/activate
pip install -r requirements.txt
python -m unittest discover -s tests -v
python server.py --bind 0.0.0.0
```

Open http://127.0.0.1:8765 on that laptop. Print markers.html at actual size and measure the squares. Mount each flat, facing the fixed phone. Enter the laptop’s Bonjour hostname and port (e.g. my-mac.local:8765) and the station’s printed token in the app. The phone sends only marker poses. On the laptop, Space engages both arms while held. A/S and K/L control the two grippers. A USB pedal and grip buttons can emit these same keyboard keys. Keyboard controls require focus in the console. Pairing uses cleartext WebSockets on the LAN.

Start an episode, move each grip, then finish. episodes/ contains one JSONL file per run with a backend label, phone samples, command and feedback events, and host receipt timestamps. ROS observations preserve message headers. Configure camera and joint topics before collecting training data. Check recorded image counts, timestamp offsets, throughput and gaps before treating a run as a dataset. Preview episodes contain simulated arm feedback.

## Mac build and TestFlight

Install Xcode with iOS 17+ support and XcodeGen. In ios/, run `xcodegen generate`, open LaundryCamera.xcodeproj, choose the Apple Developer team and an available bundle ID, and build the LaundryCamera scheme. Use a real supported iPhone for ARKit tracking. Verify camera and local-network permissions and image detection with the printed markers. For TestFlight, choose a generic iOS device, archive in Xcode, validate and distribute to App Store Connect, then select the processed build for internal testers. Increment CURRENT_PROJECT_VERSION for subsequent uploads. Project settings and usage descriptions live in project.yml.

## Robot integration

robot.example.json documents the bridge contract. Copy it to robot.local.json only when commissioning. Verify both pose command and feedback topic types (PoseStamped), frame IDs, open/closed values, and Cartesian controller mode. The template assumes a common axis convention for left and right poses. Measure the proper rotation from the ARKit world axes at session startup to those axes; identity is only an example. Recheck after restarting the camera session. For different arm base orientations, implement separate calibrations first. Configure observations as topic-to-ROS-type entries for robot images, joint states and gripper feedback; prefer compressed images. Preview is independent of this file.

The optional station invocation is `python server.py --bind 0.0.0.0 --robot-config robot.local.json`. It connects to the configured rosbridge and requires fresh matching arm feedback. Targets are rate-limited to 0.10 m/s and 0.5 rad/s, within 0.30 m of each engagement position. Release, tracking loss, or a stale operator lease suppresses further targets. The physical controller must hold its last target; this requires independent verification, as do collision handling, joint limits and emergency stop. Left and right publishes are separate. A connection fault can interrupt a pair. Bridge commands and real camera recording have only been implemented against the documented contract; verify on the intended hardware. Robot commissioning and Apple signing are separate from the offline tests.

## MuJoCo 4 dual-arm simulation

From the project directory, install into the station environment and launch with:

```sh
.venv/bin/python -m pip install -r requirements-sim.txt
# macOS interactive viewer
.venv/bin/mjpython server.py --mujoco --viewer --bind 0.0.0.0
# Linux desktop: .venv/bin/python server.py --mujoco --viewer --bind 0.0.0.0
```

With a uv-created environment use `uv pip install --python .venv/bin/python -r requirements-sim.txt`. For headless use omit --viewer and run the standard Python interpreter. Open http://127.0.0.1:8765 and check for **mujoco mode**. Give the browser keyboard focus for the clutch/gripper controls. The native viewer displays the same scene that receives the iPhone controls. The mapping assumes a stationary, upright iPhone: at session start phone right maps to robot −Y, up to +Z, and motion away from the camera to +X. Pair the phone and operate the console as in Desktop preview. Episodes include actual simulated joint coordinates at each station tick and measured gripper-base poses while following. Ctrl-C in the station terminal closes the session.

`sim/artixon.xml` is a standalone MJCF with relative mesh paths. Its fixed arm bases, joint axes, limits, inertias and meshes were converted from X Square Robot’s [public X2Real assets](https://huggingface.co/datasets/x-square-robot/x2real-assets), specifically `art_assets/urdf/optimized/ex001/v00.05.03/ex001_6r_legacy.urdf` (SHA-256 `4bbcb2793fb5536647b1e881981794c3922d4bae5fbd54d312a140cf5680f817`). The vendor's license is in sim/LICENSE. The conversion uses the legacy H jaws and separate finger servos. It omits the gripper camera and motor linkage, uses simplified collision meshes for display, and adds a table, a starting posture, position servos and damped least-squares IK. Like the vendor benchmark the arm dynamics use zero gravity. Contacts are enabled between the arms and with the table; same-arm collisions are filtered. This mode models arm tracking and gripper motion only; cloth, force calibration and the physical unit’s gripper variant are unverified.
