# hand_arm_ws — Hand-tracking control of a 2-DOF arm

Raspberry Pi 4 (Ubuntu 22.04.5, ROS 2 Humble) + Intel RealSense D415 + MediaPipe → Arduino Mega 2560 → two RMCS2303 drivers.


Inverse kinematics runs on the Pi, so the Arduino only receives joint angles. The arm geometry lives in one YAML file and can be tested without touching the firmware.

## 1a. Kinematics of this arm (checked against the CAD, photos and Appendix 3–5)

**Structure.** The base motor (10 rpm, 1:1800, CPR 2 069 464) turns about a **vertical** axis and swings link 1 (L1 = 12 cm) horizontally. The link motor (60 rpm, 1:300, CPR 310 000) is mounted at the end of link 1 with its shaft **along link 1**, so link 2 (L2 = 10 cm) swings in the vertical plane perpendicular to link 1. Origin: top of the base motor, z up, link 1 along +y at θ1 = 0.

**Forward kinematics** (same as the report):

```
X = L2·cosθ1·cosθ2 − L1·sinθ1
Y = L1·cosθ1 + L2·cosθ2·sinθ1
Z = −L2·sinθ2
```

**DH table.** The report's table is correct only when read as *modified (Craig) DH* (rows hold α(i−1), a(i−1), d(i), θ(i)) **and** the tool point is added as L2 along x2. Read as standard DH it gives a planar arm and wrong results. Both correct forms:

| Convention | Row | α | a | d | θ |
|---|---|---|---|---|---|
| Modified (Craig) | 1 | 0 | 0 | 0 | θ1 |
| | 2 | −π/2 | 0 | L1 | θ2 |
| | tool | 0 | L2 | 0 | 0 |
| Standard | 1 | −π/2 | 0 | 0 | θ1 |
| | 2 | 0 | L2 | L1 | θ2 |

Both reproduce the FK equations above (verified numerically).

**Workspace.** X² + Y² + Z² = L1² + L2² for every θ1, θ2, so the tip always lies on a **sphere of radius √(L1² + L2²) = 15.62 cm** centred at the origin. With ±90° limits it is a patch of that sphere, not a planar or semicircular area. All ten targets in Appendix 5 lie exactly on this sphere.

**Inverse kinematics** (used in `kinematics.py`):

```
θ2 = asin(−Z / L2)                      (|Z| ≤ L2)
θ1 = atan2(Y, X) − atan2(L1, L2·cosθ2)
```

This is the report's formula rewritten with `atan2`. The original `atan(...)` loses the quadrant: a target that needs θ1 = 120° comes back as −60°, which passes the ±90° check and moves the arm to the wrong place. For a point off the sphere the IK keeps its height Z and compass direction atan2(Y, X), which is the closest reachable point of the same direction; the controller warns when that happens.

**Check it yourself:** `ros2 run hand_arm_control kinematics_check` runs all Appendix 5 targets (θ1, θ2 come out at round values such as 45°/45°, 60°/60°, 30°/50°). `kinematics_check fk 30 -45` and `kinematics_check ik 0.10 0.12 0.0` test single points.

Why not rosserial or micro-ROS: rosserial is ROS 1 only, and micro-ROS does not support the ATmega2560 (too little RAM). A plain text protocol over pyserial is the standard way to connect an AVR board to ROS 2.

### Serial protocol (115200 baud, one line per message, `\n` terminated)

| Direction | Line | Meaning |
|---|---|---|
| Pi → Mega | `J,30.00,-45.00` | Move joint1 to 30°, joint2 to −45° (clamped to limits) |
| Pi → Mega | `S` | Hold current position |
| Pi → Mega | `H` | Go to 0°, 0° |
| Pi → Mega | `P` | Ping |
| Mega → Pi | `F,29.87,-44.91` | Encoder feedback in degrees, every 100 ms |
| Mega → Pi | `A,...` | Acknowledge |
| Mega → Pi | `READY` / `E,...` | Ready / error |

Any other text (for example debug prints from the RMCS library) is ignored by the bridge and is visible on `/arduino/raw`.

## 1b. The camera rides on the arm (eye-in-hand)

**Mounting assumed in the default config.** The D415 is fixed on link 2 and its lens (the black glass) looks **along link 2, out toward the end point**. It sits 2 cm before the end point (`x = L2 − 2 cm = 8 cm` along link 2) and 2 cm to the side, toward the direction link 1 points (`y = +2 cm` in the link-2 frame). The image is upright when link 2 is horizontal, with the image's right side toward −y of the link-2 frame. This is `camera_mount_xyz: [0.08, 0.02, 0.0]` and `camera_mount_rpy_deg: [-90, 0, -90]` in the YAML. At home the camera therefore looks along +x of the base frame, so stand in front of the arm on that side. Measure your real mount and edit both lines (table below).

**Why this needs a transform.** `hand_tracker` reports the hand relative to the *camera*. Because the camera moves with the arm, the same stationary hand gives different camera coordinates every time a joint moves. If those numbers were used directly the arm would chase its own motion. So every measurement is converted into the fixed base frame:

```
P_base = R_B2(q1,q2) · ( R_2C · P_cam + t_2C ) + p_B2(q1,q2)
R_B2 = Rz(q1)·Ry(q2)         p_B2 = Rz(q1)·(0, L1, 0)
```

`R_B2, p_B2` are the same forward kinematics as before (link 2's frame: origin at the joint-2 axis, +x along link 2, +y along joint 2's axis). `R_2C, t_2C` are the fixed camera mount. With this, a hand that does not move gives the same `P_base` whatever the arm is doing — the controller publishes it on `/hand/position_base` so you can see that.

**Time matching.** The camera stamps each hand measurement with its capture time. The controller keeps the last 60 encoder readings and interpolates joint angles at that exact time, so a frame taken while the arm was moving is transformed with the joint angles it was actually taken at.

**What the arm does with the hand position.** With the lens looking along link 2, joint 1 pans the camera left/right and joint 2 tilts it up/down, so the arm works as a pan-tilt head. `tracking_mode: look_at` solves both joint angles so that the camera's optical axis points at the hand (a damped least-squares solve of the camera's azimuth and elevation, using the real mount). The arm "follows" the hand by pointing at it, and the hand stays in the camera's view, which matters because the camera moves with the arm.

If your camera instead looks sideways (along joint 2's axis), joint 2 can no longer tilt the view; set `tracking_mode: height_pan` and the arm pans to face the hand with joint 1 and follows the hand's height with joint 2 (`height_gain`).

Both modes use the base-frame hand position, so the arm never reacts to its own camera motion.

**Limits of an arm-mounted camera.** The hand must stay in the camera's field of view (about 65° wide); fast moves can leave it. When the hand is lost the arm holds. The hand must stay at least ~0.35 m from the camera. Fast joint motion blurs the image and lowers detection quality, which is another reason for the 30°/s speed limit.

**Measuring the mount.** Origin of the link-2 frame is on the joint-2 axis at the joint; +x runs along link 2 to the tip, +y is the joint-2 axis pointing the way link 1 points (away from the base), +z = x × y (up at home). Measure the centre of the camera's *colour lens* in that frame (`camera_mount_xyz`, metres). Orientation (`camera_mount_rpy_deg`, URDF roll-pitch-yaw in degrees) is the rotation that takes the link-2 axes to the camera's optical axes (optical frame: x right, y down, z out of the lens):

| Camera looks along (link-2 axes) | Image "down" points | `camera_mount_rpy_deg` |
|---|---|---|
| +x (along link 2, out past the tip, **default**) | −z | `[-90, 0, -90]` |
| +y (along joint 2's axis, toward link 1's direction) | −z | `[-90, 0, 0]` |
| −y (back toward the base side) | −z | `[-90, 0, 180]` |
| +z (perpendicular to link 2, up at home) | +y | `[0, 0, 0]` |

All four rows were checked numerically against the rotation convention used in the code.

Image "down" in the first row is the direction at home with link 2 horizontal; if your camera is turned 180° about its lens axis, use `[90, 0, 90]` for the first row instead (check with the test below).

**Verify the mount with one test (no hand needed in the math):** hold your hand still at about 0.5 m in front of the camera, start `hand_tracker` and `arm_controller` with tracking **disabled**, and move the arm by sending small joint commands. `/hand/position_base` should barely change while `/hand/position` changes a lot. If it drifts, the mount numbers or axes are wrong. `ros2 run hand_arm_control kinematics_check cam 30 -20 0.05 0.02 0.6` prints the camera pose and where a camera-frame point lands in the base frame.

## 2. Directory tree

```
~/hand_arm_ws/
├── README.md
├── firmware/
│   └── Task5_ROS/
│       ├── Task5_ROS.ino
│       ├── RMCS2303drive.h        ← copy your library file here
│       └── RMCS2303drive.cpp      ← copy your library file here
├── udev/
│   └── 99-hand-arm.rules
└── src/
    └── hand_arm_control/
        ├── package.xml
        ├── setup.py
        ├── setup.cfg
        ├── resource/hand_arm_control        (empty file, required)
        ├── config/arm_params.yaml
        ├── launch/bringup.launch.py
        ├── urdf/two_link_arm.urdf.in           (camera mount values are filled in at launch)
        └── hand_arm_control/
            ├── __init__.py                   (empty file, required)
            ├── hand_tracking_node.py
            ├── arm_controller_node.py
            ├── serial_bridge_node.py
            ├── kinematics.py
            └── camera_check.py
```

`colcon` ignores `firmware/` and `udev/` because they contain no `package.xml`.

## 3. Wiring

1. Arduino Mega USB → any Raspberry Pi USB port (this is the Pi ↔ Mega link and powers the Mega).
2. Mega TX1 (pin 18) → RMCS2303 RX, Mega RX1 (pin 19) → RMCS2303 TX, Mega GND → driver GND. Both drivers share the bus and are addressed by slave ID (6 and 7).
3. Motor supply to the drivers from their own supply, never from the Pi.
4. RealSense D415 → a **blue USB 3.0 port** on the Pi.
5. Use the official 5 V 3 A Pi supply; the D415 plus the Mega draw noticeable current.
6. Keep a switch on the motor supply within reach. It is the real emergency stop.

## 4. Install system packages on the Pi

ROS 2 Humble is assumed to be installed already. Add the remaining tools:

```bash
sudo apt update
sudo apt install -y python3-pip python3-serial python3-colcon-common-extensions \
    ros-humble-robot-state-publisher unzip git cmake build-essential \
    libssl-dev libusb-1.0-0-dev libudev-dev pkg-config python3-dev
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

If you use the Pi desktop and want RViz: `sudo apt install -y ros-humble-rviz2`.

## 5. Camera setup — Intel RealSense D415

The D415 gives a colour image (used by MediaPipe to find the hand) and an aligned depth image (used to get the hand's distance and its 3D position in metres). The code talks to the camera directly through the Python wrapper `pyrealsense2`, so the separate `realsense-ros` package is **not** needed.

### 5.1 Mount and connect the camera

1. Mount the D415 on link 2 as described in section 1b, facing the operator, with the hand 0.4–1.0 m away. The D415 cannot measure closer than about 0.3 m, which is why `min_hand_depth` is 0.35 m.
2. In this project the camera is bolted to link 2 (section 1b), so it moves with the arm. Fix it rigidly: if it shifts on its bracket after you measured the mount, the camera-to-base transform becomes wrong.
3. Use the original USB-C to USB-A **3.0** cable into a **blue USB 3 port** on the Pi. On USB 2 the camera may enumerate but drops frames.
4. Avoid strong sunlight on the hand and shiny backgrounds; the D415's stereo depth needs texture, and its IR projector helps indoors.

### 5.2 Build librealsense (SDK + Python bindings) from source

Intel publishes no `pyrealsense2` pip wheels for ARM (aarch64) and its apt packages do not cover the Pi, so build the SDK on the Pi (about 45–60 min). The RSUSB backend is used so no kernel patching is needed.

On a 2 GB Pi add swap first:

```bash
sudo fallocate -l 2G /swapfile && sudo chmod 600 /swapfile
sudo mkswap /swapfile && sudo swapon /swapfile
```

Dependencies and build:

```bash
sudo apt install -y git cmake build-essential libssl-dev libusb-1.0-0-dev \
    libudev-dev pkg-config python3-dev
cd ~
git clone --depth 1 --branch v2.55.1 https://github.com/IntelRealSense/librealsense.git
cd librealsense
./scripts/setup_udev_rules.sh
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DFORCE_RSUSB_BACKEND=ON \
    -DBUILD_PYTHON_BINDINGS=ON -DPYTHON_EXECUTABLE=/usr/bin/python3 \
    -DBUILD_TOOLS=ON -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF
make -j2
sudo make install
sudo ldconfig
```

Unplug and re-plug the camera after `setup_udev_rules.sh` so the new rules apply.

### 5.3 Make Python find pyrealsense2

```bash
python3 -c "import pyrealsense2 as rs; print(rs.__file__)"
```

If that fails with `No module named pyrealsense2`, locate the module and add its folder to `PYTHONPATH`:

```bash
find /usr/local -name "pyrealsense2*.so"
echo 'export PYTHONPATH=$PYTHONPATH:/usr/local/lib' >> ~/.bashrc     # use the folder printed above
source ~/.bashrc
```

### 5.4 Verify the camera

```bash
rs-enumerate-devices -s
```

This lists the D415 with its serial number, firmware version and USB type, which must read **3.x**. If you need to update old firmware, `rs-fw-update -l` shows the current version; update only from a laptop with Intel's tools if the SDK warns that the firmware is too old.

After building the ROS package (section 10) there is also a dedicated check:

```bash
ros2 run hand_arm_control camera_check
```

It prints the camera details, streams aligned colour + depth for 5 s, shows the median depth in the image centre (hold your hand there and it should read 0.4–1.0 m) and the achieved FPS.

### 5.5 What the hand tracker does with the camera

`hand_tracker` opens colour and depth at 640×480, 30 FPS, sets the D415 *High Density* depth preset, aligns depth to the colour image, and smooths depth with the spatial, temporal and hole-filling filters. MediaPipe finds the hand in the colour image; the palm centre (wrist + four knuckles) is taken, depth is the median of a 9×9 patch around it, and the pixel is deprojected with the **colour** camera intrinsics into a 3D point in metres. It warns at start-up if the camera is on USB 2. Relevant parameters in `config/arm_params.yaml`:

| Parameter | Default | Purpose |
|---|---|---|
| `serial_no` | `''` | Pick one camera if several are connected |
| `width`, `height`, `fps` | 640, 480, 30 | Stream size; lower only if FPS is poor |
| `depth_filters` | true | Spatial + temporal + hole filling on depth |
| `high_density_preset` | true | Fewer depth holes on hands |
| `use_palm_center` | true | Palm centre instead of all 21 landmarks (stays on the hand, better depth) |
| `model_complexity` | 0 | Lightest MediaPipe model, needed for usable FPS on a Pi 4 |
| `show_image` | false | Video window (only with a desktop session) |

## 6. Install MediaPipe

```bash
python3 -m pip install --user "numpy<2" mediapipe==0.10.14
python3 -c "import mediapipe as mp; print(mp.__version__, hasattr(mp.solutions, 'hands'))"
```

If pip reports no matching distribution for that version on your Pi, run `python3 -m pip install --user "numpy<2" mediapipe` and repeat the check (it must print `True`).

## 7. Get the workspace onto the Pi

Option A — copy the zip (from a laptop: `scp hand_arm_ws.zip rajat@<pi-ip>:~`), then on the Pi:

```bash
cd ~ && unzip hand_arm_ws.zip
```

Option B — create it by hand:

```bash
mkdir -p ~/hand_arm_ws/{firmware/Task5_ROS,udev}
mkdir -p ~/hand_arm_ws/src/hand_arm_control/{hand_arm_control,resource,config,launch,urdf}
cd ~/hand_arm_ws/src/hand_arm_control
touch resource/hand_arm_control hand_arm_control/__init__.py
nano package.xml              # paste, Ctrl+O, Enter, Ctrl+X; repeat for every file in the tree
```

## 8. Serial port permissions and a fixed device name

```bash
sudo usermod -aG dialout $USER
lsusb                                   # note the Arduino's ID, e.g. 2341:0042
sudo cp ~/hand_arm_ws/udev/99-hand-arm.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Log out and back in, re-plug the Mega and check `ls -l /dev/arduino_mega`. If your `lsusb` ID is not in the rules file, add a line with your IDs. If a CH340 clone appears and then disappears, run `sudo apt remove brltty` (it grabs that chip on Ubuntu 22.04).

## 9. Flash the Arduino firmware (one time)

The `.ino` file, its folder, and the two library files must sit together, and the folder name must match the `.ino` name:

```bash
cp /path/to/RMCS2303drive.h /path/to/RMCS2303drive.cpp ~/hand_arm_ws/firmware/Task5_ROS/
```

Open `Task5_ROS.ino` and check the constants against your original `Task_5.ino`: slave IDs, CPR values, `INP_CONTROL_MODE`, gains, LPR, acceleration, speeds and joint limits. Keep your own values wherever they differ.

Flash from the Pi with arduino-cli:

```bash
curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR=$HOME/.local/bin sh
export PATH=$PATH:$HOME/.local/bin
arduino-cli core update-index
arduino-cli core install arduino:avr
cd ~/hand_arm_ws/firmware
arduino-cli compile --fqbn arduino:avr:mega Task5_ROS
arduino-cli upload -p /dev/arduino_mega --fqbn arduino:avr:mega Task5_ROS
```

(Or open the folder in the Arduino IDE on a laptop, select *Arduino Mega or Mega 2560*, and upload.) Nothing that touches the port (serial monitor, miniterm, `serial_bridge`) may be running during upload.

**Zero reference:** the drivers count from where the motors are when they power up. Put the arm in its home pose (both joints at 0° as defined in your kinematics) before switching the motor supply on.

## 10. Build the ROS 2 package

```bash
cd ~/hand_arm_ws
colcon build --symlink-install
source install/setup.bash
echo "source ~/hand_arm_ws/install/setup.bash" >> ~/.bashrc
```

## 11. Bring it up step by step

Do these in order. Each step proves one layer before the next one is added. Use small joint angles first.

**Step A — firmware alone (no ROS):**

```bash
python3 -m serial.tools.miniterm /dev/arduino_mega 115200
```

You should see `F,...` lines every 100 ms. Type `P` + Enter → `READY`. Type `J,10,0` → base moves 10°. `S` holds, `H` returns to zero. Exit with Ctrl+].

**Step B — serial bridge:**

```bash
ros2 run hand_arm_control serial_bridge --ros-args --params-file ~/hand_arm_ws/src/hand_arm_control/config/arm_params.yaml
```

In a second terminal:

```bash
ros2 topic echo /joint_states
ros2 topic pub --once /arm/joint_command sensor_msgs/msg/JointState "{name: [joint1, joint2], position: [0.17, 0.0]}"
ros2 service call /arm/home std_srvs/srv/Trigger
```

**Step C — controller with typed targets (camera off):**

```bash
ros2 launch hand_arm_control bringup.launch.py camera:=false
ros2 service call /arm/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic pub --once /arm/target geometry_msgs/msg/Point "{x: -0.0349, y: 0.1349, z: -0.0707}"
ros2 topic pub --once /arm/target geometry_msgs/msg/Point "{x: 0.10, y: 0.12, z: 0.0}"
```

Targets must lie on the 15.62 cm sphere (metres in ROS). `ros2 topic echo /arm/tip` shows where the tip actually is, computed from encoder feedback with the FK.

**Step D — camera alone:**

```bash
ros2 run hand_arm_control camera_check
ros2 run hand_arm_control hand_tracker --ros-args --params-file ~/hand_arm_ws/src/hand_arm_control/config/arm_params.yaml -p show_image:=true
```

`show_image:=true` only works on the Pi desktop (or over `ssh -X`). In a second terminal:

```bash
ros2 topic echo /hand/position     # x right, y down, z forward, metres
ros2 topic hz /hand/position       # expect roughly 10–25 Hz on a Pi 4
```

Camera frame: move your hand right and x increases, up and y decreases, toward the camera and z decreases. These numbers are relative to the camera, so they change when the arm moves; the base-frame values on `/hand/position_base` (printed by `arm_controller`) are the ones that stay fixed for a still hand.

**Step E — full system:**

```bash
ros2 launch hand_arm_control bringup.launch.py
ros2 service call /arm/enable std_srvs/srv/SetBool "{data: true}"
```

Move your hand slowly in front of the camera. To stop:

```bash
ros2 service call /arm/enable std_srvs/srv/SetBool "{data: false}"   # stop following the hand
ros2 service call /arm/hold std_srvs/srv/SetBool "{data: true}"      # bridge ignores commands, arm holds
ros2 service call /arm/hold std_srvs/srv/SetBool "{data: false}"     # accept commands again
```

Tracking always starts **disabled**; when enabled, it starts from the encoder feedback so the arm never jumps, and the first hand it sees sets the neutral height.

**Optional RViz view** (Pi desktop): `ros2 launch hand_arm_control bringup.launch.py rsp:=true`, then `rviz2`, fixed frame `world`, add *RobotModel* with description topic `/robot_description`.

## 12. Calibration and tuning (`config/arm_params.yaml`)

**Home pose and encoder zero.** The drives take the power-on position as zero, and the kinematics assume zero means θ1 = θ2 = 0, i.e. link 1 pointing along +y and link 2 **horizontal**, perpendicular to link 1 (tip at X = 10, Y = 12, Z = 0 cm, the "home" point of Appendix 5). Always bring the arm to this pose before switching the motor supply on, and send `ros2 service call /arm/home std_srvs/srv/Trigger` and wait before switching it off.

**Direction and offset check.** With tracking disabled run `ros2 topic pub --once /arm/joint_command sensor_msgs/msg/JointState "{name: [joint1, joint2], position: [0.0, -0.35]}"` (θ2 = −20°). The tip must rise (Z = −L2·sinθ2 > 0). If it drops, set `joint_sign: [1.0, -1.0]` on the bridge. Repeat with joint1 = +0.35: seen from above the arm must turn counter-clockwise. If your physical home has link 2 **vertical up** instead of horizontal, that pose is θ2 = −90°, so set `joint_offset_deg: [0.0, 90.0]` (motor angle = sign·θ + offset) and widen `LINK_MIN_DEG/LINK_MAX_DEG` in the firmware to 0…180.

**Camera mount.** See section 1b: measure `camera_mount_xyz`, set `camera_mount_rpy_deg`, run the "hand still, arm moves" test.

**Tracking behaviour.**

1. `height_gain: 0.5` (only in `height_pan` mode) means 20 cm of hand height change moves the tip 10 cm (Z is clamped to ±L2).
2. The arm aims the camera at the hand, so there is no pan or tilt gain. If a joint turns the wrong way, flip its `joint_sign` on the bridge after checking the direction test.
3. In `look_at` mode `height_gain` is not used. `max_joint_speed_deg`, `filter_alpha` (1.0 = no smoothing) and `deadband_deg` trade responsiveness for smoothness. The base gearbox is slow (10 rpm ≈ 60°/s), keep `max_joint_speed_deg` at 30 or below.
4. `max_feedback_gap` is how far (seconds) the nearest encoder reading may be from the image time before a frame is skipped.
5. With `--symlink-install` a YAML change only needs a relaunch.

**Why the arm now follows the *latest* hand position.** The old sketch waited inside a loop until the motors arrived, so later hand positions were ignored. The new firmware never waits: each `J` line simply replaces the previous target, the controller sends the newest one at 10 Hz, and its speed limit keeps each step to a few degrees so every step finishes quickly. Quick test of the drive itself (Step A, terminal): send `J,40,0`, then within a second `J,-40,0`. The base must reverse immediately. If it finishes the first move before reversing, the RMCS-2303 ignores new targets while moving; tell me and the firmware will be changed to send smaller steps.

