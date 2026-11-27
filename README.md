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
