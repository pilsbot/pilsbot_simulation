# pilsbot_simulation

Pilsbot in **Gazebo Fortress**, driven by the robot's own stack. `sim.launch.py` starts `gz sim` with a world (flat ground, or [citysim](https://github.com/pilsbot/citysim)'s city), spawns the robot from `robot_description`, bridges `/clock` and the cameras to ROS (images through `ros_gz_image`, so each has a compressed transport beside it), publishes the robot's GNSS fix and IMU with realistic errors (`/fix`, `/imu/data`), and starts `pilsbot_bringup`'s `pilsbot.launch.py` with `hardware:=gazebo use_sim_time:=true`. That is the same launch code as on the robot: robot_state_publisher, the spawners (`--inactive`) and the hardware activator, teleop and foxglove_bridge. The controller manager runs inside Gazebo's `gz_ros2_control` plugin and loads the real `acker_diff_controller.yaml` with the robot profile's geometry. The steering pivot is free, so the robot steers passively by the difference in front wheel speeds, as on the robot. Lighting is not started.

Gazebo Classic is not supported.

## Requirements

Gazebo Fortress with `ros-humble-ros-gz` and `ros-humble-image-transport-plugins` (apt), the `gz_ros2_control` plugin from the Pilsbot fork [pilsbot/gz_ros2_control](https://github.com/pilsbot/gz_ros2_control) (its `humble` branch), and the Humble Pilsbot stack (`pilsbot_bringup`, `pilsbot_hw_ros`, `pils_control`, `pilsbot_description`, `teleop_acker_joy`) with `citysim` (its `humble` branch). The workspace's `src/desktop.repos` pins the fork; its build shadows the apt package `ros-humble-gz-ros2-control`, which stays installed for the fork's build dependencies. Don't run the sim on the apt plugin: 0.7.21 waits forever for `robot_description` when robot_state_publisher's answer is lost, and the sim start hangs at random (pilsbot/pilsbot_simulation#26; the [workspace README](https://github.com/pilsbot/pilsbot_vscode_ws/tree/humble#simulation) shows which plugin a running sim loaded). `colcon build --packages-up-to pilsbot_simulation` builds the Pilsbot packages it needs, `pilsbot_driver`, `citysim` and `gz_ros2_control` included.

## Run

```
ros2 launch pilsbot_simulation sim.launch.py              # with the Gazebo GUI
ros2 launch pilsbot_simulation sim.launch.py gui:=false   # server only, cameras render headless
ros2 launch pilsbot_simulation sim.launch.py cameras:=false   # no camera sensors: faster, for control work
ros2 launch pilsbot_simulation sim.launch.py world:=citysim   # the city, the robot on a road
```

Stop it with Ctrl-C, or with a signal to the `ros2 launch` process alone (`kill <pid>`, systemd): Gazebo runs as `exec`, so it gets launch's signal and stops with the rest.

The controllers become active a few seconds of sim time after the launch (the hardware activator's period). The sim usually runs below real time with the cameras on, so this takes longer on the wall clock.

| argument | default | |
|---|---|---|
| `world` | `flat` | `flat`, `citysim`, `citysim_block` or a path to an SDF file (see [Worlds](#worlds)) |
| `gui` | `true` | `false`: no GUI, `gz sim -s --headless-rendering` |
| `robot_profile` | `pilsbot` | profile name shipped with `pilsbot_description`, or a path |
| `x`, `y`, `z`, `yaw` | the world's spawn point | spawn pose [m, rad]; each one given overrides the world's value alone |
| `cameras` | `true` | `false`: no camera sensors in the URDF (passed through bringup to xacro), no camera topics; nothing renders |
| `color_camera_rate` | `15` | update rate [Hz] of the colour cameras (OAK colour, CSI): `15` or `30`, the robot's (see below) |
| `sensor_seed` | `0` | seed of the GNSS and IMU errors, a non-negative integer; fixed, so every run has the same errors (see [GNSS and IMU](#gnss-and-imu)) |
| `sensor_errors` | `true` | `false`: `/fix` and `/imu/data` without the errors, for debugging |

Arguments of `pilsbot_bringup` and the driver launch files pass through, e.g. `foxglove:=false` or `joystick_device_name:=...`.

### Worlds

| `world` | SDF | spawn point (`x`, `y`, `z`, `yaw`) | |
|---|---|---|---|
| `flat` (default) | `worlds/flat.sdf` | `0`, `0`, `0.02`, `0` | flat ground: tests and control work; nothing to hit within 20 m of the spawn point, two boxes for the cameras beyond |
| `citysim` | citysim's `worlds/simple_city.sdf` | `-35`, `-1.8`, `5.03`, `0` | the full city: streets, houses, trees, parked cars, walking people |
| `citysim_block` | citysim's `worlds/simple_city_block.sdf` | `-35`, `-1.8`, `5.03`, `0` | a block of the city around the spawn road, for perception and mapping |
| a path, e.g. `/home/me/my.sdf` | that file | `0`, `0`, `0.02`, `0` | a value with a `/` or ending in `.sdf` or `.world`; a bare file name is looked up on Gazebo's resource path |

All three worlds sit at the sim's site origin, **Bremen Marktplatz** (53.0758 N, 8.8072 E, elevation 0; `<spherical_coordinates>`): the world frame is ENU there, x east, y north. They load Gazebo's NavSat and IMU systems for the robot's GNSS and IMU sensors. A world given as a path needs both, and its own `<spherical_coordinates>`, for `/fix` and `/imu/data`.

Any other name fails the launch with the list of names. In both citysim worlds the robot spawns on `road_x_3` in the right lane, heading along the road (+x), 2 cm above the street (street level is 5.01 m).

citysim is slower than the flat world: with the cameras on, the full city runs at about 0.2 of real time on a laptop, the block at about 0.23; the controllers become active within about a minute of the launch (35–70 s measured in the full city). `cameras:=false` makes either faster when no images are needed.

**The colour cameras run at 15 Hz in the sim**, half the robot's 30 fps; `color_camera_rate:=30` gives the robot's rate. Each step at which a sensor is due waits for the render thread, so the number of render ticks costs more than the size of the images: at 15 Hz the colour cameras render on the mono and depth cameras' ticks (15 Hz), half as many as before. Full city, headless, 4 ms physics step, mean of 2 runs on a desktop (GTX 1080):

| cameras | RTF |
|---|---|
| all, colour at 30 Hz | 0.68 |
| all, colour at 15 Hz (default) | 0.90 |
| all, colour at 20 Hz, mono and depth at 10 Hz | 0.87 |
| without the colour cameras | 0.95 |
| without the stereo pair and depth | 0.89 |
| `cameras:=false` | 1.0 (single run) |

Through the argument (2 more runs each): 0.85 with the default 15 Hz, 0.66 with `color_camera_rate:=30`. The mono and depth cameras stay at the robot's 15 Hz, so `pilsbot_navigation`'s stereo pairing (0.03 s, half their frame period) is unchanged.

**First launch of citysim:** its 54 external models (buildings, trees, cars, street furniture) come from [Gazebo Fuel](https://app.gazebosim.org/OpenRobotics) and are downloaded to `~/.ignition/fuel` on first use: about 110 MB, two minutes, during which Gazebo shows no world yet and the robot is not spawned. Later launches load from that cache (about 20 s for the full city). Without a network, the models are not in the cache and the city cannot load.

### With a gamepad

Plug in the gamepad before the launch. Teleop is the robot's: `joy_node` picks the gamepad and `teleop_acker_joy` its mapping from the robot profile; override them with `joystick_device_id:=`, `joystick_device_name:=` or `joystick_conf:=` (a mapping file in `pilsbot_driver/config`). It sends `AckermannDriveStamped` to `/pilsbot_velocity_controller/cmd_vel`.

Without a gamepad, publish a command (it times out after 0.5 s, hence the rate):

```
ros2 topic pub -r 20 /pilsbot_velocity_controller/cmd_vel ackermann_msgs/msg/AckermannDriveStamped \
  "{drive: {speed: 0.4, steering_angle: 0.3, steering_angle_velocity: 1.0}}"
```

`steering_angle_velocity` is the steering authority (the gamepad sends 1.0); at 0 the steering loop is passive.

### Foxglove

foxglove_bridge runs on port 8765 as on the robot (read-only by default). Open `ws://localhost:8765` in Foxglove and use `pilsbot_bringup`'s layout.

## Topics and frames

The same as on the robot: `odom` → `base_footprint` from the controller, `/joint_states`, `/tf` from robot_state_publisher. Gazebo to ROS only: `/clock`, `camera_info` and the noise-free GNSS and IMU through `parameter_bridge` (`config/bridge.yaml`), the images through `ros_gz_image`'s `image_bridge` (image_transport). `/fix` and `/imu/data` come from `scripts/gnss_imu_relay.py` ([GNSS and IMU](#gnss-and-imu)).

| ROS topic | frame | |
|---|---|---|
| `/clock` | | sim time |
| `/camera/color/image_raw` (+ `/compressed`), `/camera/color/camera_info` | `oak_rgb_camera_optical_frame` | OAK colour, rgb8 1280×720 |
| `/camera/left/image_rect`, `/camera/right/image_rect` (+ `/compressed`, `camera_info`) | `oak_{left,right}_camera_optical_frame` | OAK mono, mono8 640×400 |
| `/camera/stereo/depth` (+ `/compressedDepth`), `/camera/stereo/camera_info` | `oak_left_camera_optical_frame` | OAK depth, 32FC1 in m (the robot: 16UC1 in mm) |
| `/front_camera/image_raw` (+ `/compressed`), `/front_camera/camera_info` | `front_camera_optical_frame` | CSI front camera, rgb8 1280×720, no distortion |
| `/fix` | `gps` | GNSS (u-blox M8 on the robot), `sensor_msgs/NavSatFix`, 1 Hz, with M8-like error (see below) |
| `/imu/data` | `imu_link` | IMU (BNO085 on the robot), `sensor_msgs/Imu`, 100 Hz, reliable, with BNO085-like error |
| `/gz/navsat`, `/gz/imu` | | Gazebo's noise-free GNSS and IMU, the relay's inputs (sim only) |

Each image has raw and exactly one compressed transport (`sim.launch.py` sets image_transport's `enable_pub_plugins`):
- `compressed` on the colour, mono and CSI images. The robot's OAK-D has the same three `/compressed` topics; its CSI camera publishes every installed image_transport plugin, so the sim leaves out `theora` and `compressedDepth` there.
- `compressedDepth` on depth: JPEG/PNG cannot carry the sim's 32FC1 (`/camera/stereo/depth/compressed` would log an error per frame). The robot has no compressed depth topic.

Not bridged: Gazebo's own depth point cloud. Its data are in the sensor link's x-forward convention while its header names the optical frame (pilsbot/pilsbot_simulation#4); point clouds come from `depth_image_proc` or `stereo_image_proc` on the topics above.

Stereo baseline: Fortress puts P[3] = −fx·0.0375 (half the OAK-D baseline) into the left, right and depth `camera_info`, and `stereo_image_proc` would compute half the depth. `parameter_bridge` puts those three on `/gz/camera/...`, and `scripts/camera_info_relay.py` (sim only) publishes them under the names above with left and depth P[3] = 0 and right P[3] = −fx·B, B from tf (0.075 m in the URDF). The right `camera_info` appears once tf is there.

### GNSS and IMU

Fortress's NavSat and IMU sensors (`pilsbot_description`) run without noise: Gazebo would apply the NavSat noise in degrees (gz-sensors#325), and the bridged fix has covariance 0 of type UNKNOWN. `parameter_bridge` puts them on `/gz/navsat` and `/gz/imu`, and `scripts/gnss_imu_relay.py` (sim only, like the camera_info relay) adds the robot's sensor errors and publishes `/fix` and `/imu/data` with the robot drivers' names, frames and QoS (`nmea_navsat_driver`, `bno08x_driver`). Stamps stay; one message out per message in. Values agreed after the M3 localisation spike (pilsbot/pilsbot_simulation#19, #21):

| | error | published covariance | source |
|---|---|---|---|
| `/fix` horizontal | first-order Gauss-Markov drift σ 2.10 m per axis, correlation time 120 s, plus white jitter 0.30 m: σ 2.12 m per axis | 4.5 m² per axis (`COVARIANCE_TYPE_DIAGONAL_KNOWN`) | u-blox NEO-M8 data sheet UBX-15031086 R14, table 1: 2.5 m CEP (GPS + GLONASS) → σ = 2.5 / 1.1774 |
| `/fix` vertical | twice the horizontal | 18 m² | none in the data sheet; `nmea_navsat_driver` also assumes 2× |
| angular velocity | white 0.01 rad/s per sample, plus a constant bias of ±1.45e-4 rad/s per axis (0.5°/min) | 2.93e-3 (3.1°/s)² | CEVA BNO08X data sheet 1000-3927 v1.17, fig. 6-14 |
| linear acceleration | white 0.05 m/s² | 0.09 (0.3 m/s²)² | same |
| orientation | yaw drifts with the gyro bias (0.5°/min), as the game rotation vector's | roll, pitch 1.90e-3 (2.5°)², yaw 9.87 (π², no heading reference) | same |

- `/fix`: `STATUS_FIX`, service GPS | GLONASS. Measured over 2 h of a standing robot (the spike): CEP 2.24 m, 95 % within 5.07 m; consecutive fixes differ by 0.5 m.
- `/imu/data`: the orientation stays relative to the spawn pose (Fortress's default), like the BNO085's game rotation vector, which has no magnetometer.
- The angular velocity covariance is the data sheet's dynamic accuracy, which includes scale errors in fast turns: larger than the sim's noise on purpose.
- GNSS and IMU errors come from separate random streams of `sensor_seed`: the same seed gives the same errors, and the GNSS error does not depend on how many IMU messages came first. Tests rely on the fixed default.
- **Switching the errors off** for debugging: `sensor_errors:=false` publishes Gazebo's exact values on `/fix` and `/imu/data`, in the same frames and with the same covariances. `/gz/navsat` and `/gz/imu` always carry the exact values. The relay's model parameters (`gnss.sigma_drift`, `gnss.tau`, `gnss.sigma_jitter`, `gnss.vertical_factor`, `imu.gyro_sigma`, `imu.gyro_bias`, `imu.accel_sigma`, the published variances) are read-only ROS parameters: `ros2 param dump /gnss_imu_relay` lists them.
- Cost: with the cameras off the relay (Python, at 100 Hz) lowered the real-time factor from 0.95 to 0.88 in the spike.

### Odometry

The controller's odometry starts at the front pivot's position, not at `base_footprint`'s spawn pose (as on the robot).

Known limit of the sim: starting or stopping with the steering at 1 rad or more makes the wheels slip, and odometry then loses tens of degrees of yaw. Steady driving at those angles tracks.

**A collision looks like a steering runaway** (pilsbot/pilsbot_simulation#22): when the chassis hits something, it stops dead while the driven front axle keeps going, jackknifes about the pivot towards an end stop and the wheels spin on. `/odom` then reports 0.5 to 1 m/s and its yaw runs away by hundreds of degrees while the robot stands. In the M3 spike this was the flat world's camera box 12 m ahead of the spawn point; without an obstacle, steering changes of up to 0.6 rad at 0.4 to 1.5 m/s settle within 0.007 rad of their command within 2 s, and the odometry's yaw stays within 1° of ground truth over a full circle. When the steering leaves its command while driving, look at the ground truth (or the Gazebo GUI) for a contact first. The same mechanics apply to the robot, and nothing detects the stall yet (pilsbot/pils_control#13).

While the steering moves, `/odom`'s yaw rate is off by up to the steering rate: 0.75 rad/s at most, rms 0.24 rad/s in the first 0.5 s after a step at 1 rad/s, against rms 0.007 rad/s once the steering has settled. The controller (pils_control) adds the steering angle's rate at once but the front axle's yaw rate from the wheels as a rolling mean over 10 cycles (pilsbot/pils_control#8). `/odom`'s pose is not affected; a filter that fuses the yaw rate (the M3 localisation, sigma 0.01 rad/s) sees the error, on the robot too. Integrated, as such a filter does, the rolling mean only delays the rate: after each steering change the heading lags by 0.09 to 0.12 s times the change of the chassis' yaw rate (up to 4.8° for a reversal from −0.3 to +0.3 rad at 0.8 m/s), and entering and leaving a turn cancel. Over the drive tests' routes it stayed within 2.9°, and ended 1.1° (flat, 710° turned through) and 0.2° (citysim_block, 408°) off. Taking the steering rate over the same rolling window, as pils_control#8 proposes, would remove the spikes but not this lag.

## Tests

```
colcon test --packages-select pilsbot_simulation
```

Unit tests without Gazebo: the launch descriptions, the bridges against the URDF's sensors, the worlds' origin and systems, the flat world's free area around the spawn point (nested models count, an `<include>` fails until it is resolved), the launch tests' ground-truth helper and route checks (`test_route_checks.py`: against a kinematic stand-in for the sim, a robot that tracks passes every check, a collision fails the steering, distance, yaw and yaw-rate checks, and a robot that never drives fails each with the phase's timeout), and both relays (`test_gnss_imu_relay.py` checks the error statistics over a synthetic day with a fixed seed: σ per axis, CEP, correlation time, jitter, bias and drift; and that the node applies the models' errors per axis, east to longitude and north to latitude, with the yaw drifting in the bias's direction).

The launch tests run the simulation headless and take up to a few minutes each. After each launch has ended, no process of the run may be left (the run has its own `IGN_PARTITION`).

- `test_sim_gnss_imu.launch.py` (`cameras:=false`): `/fix` and `/imu/data` come from the relay alone, in `gps` and `imu_link`, with the agreed covariances, at 1 Hz and 100 Hz in sim time; Gazebo's noise-free fix is the antenna's ground-truth position at Bremen Marktplatz (x east, y north; ground truth is `/world/<world>/dynamic_pose/info` bridged as `tf2_msgs/TFMessage` and stamped with the sim time on arrival by `GroundTruth` in `test/sim_test_support.py`); `/fix` and `/imu/data` lie within the M8's and the BNO085's error of Gazebo's values, and the yaw drifts at the seed's gyro bias.
- `test_sim_drive.launch.py` (`cameras:=false`): both controllers become active, a forward command moves `odom` forward, and a steering command turns `steering_axle_joint`. Then a route with steering changes at speed (`test/route_checks.py`): the commands that ran away in the M3 spike (−0.3 rad at 0.8 m/s out of a straight at 1 m/s, −0.15 at 1 m/s, 0 → −0.111 at 1 m/s, +0.3 → 0 at 0.4 m/s), slaloms at 1 and 1.5 m/s and a reversal from −0.3 to +0.3 at 0.8 m/s. The steering joint is within 0.02 rad of its command from 2 s after each change on and never goes further than 0.05 rad beyond the largest command (no end stop); per phase the chassis' true path matches the odometry's (a collision stops one but not the other), and the odometry's yaw matches ground truth's per phase and over the whole route, there within 1° plus 1 % of the yaw turned through; once the steering has settled, `/odom`'s yaw rate matches Gazebo's noise-free `/gz/imu` (rms 0.015, at most 0.06 rad/s), and integrated, as the localisation does, it stays within 0.2 s of lag times the true yaw rate plus the route's yaw tolerance (pilsbot/pils_control#8); the route stays within the flat world's free 20 m (`test_worlds.py` checks the world). The tolerances leave about twice the measured errors.
- `test_sim_citysim.launch.py` (`world:=citysim_block cameras:=false`), **opt-in**: runs only with `PILSBOT_CITYSIM_TESTS=1`, since it needs citysim's Fuel models (downloaded on its first run). The GNSS and IMU checks of `test_sim_gnss_imu.launch.py` pass in `citysim_block` too; the robot stands on the street at its spawn point once the controllers are up, and drives 1 m along the road without leaving its lane. Then the route checks of `test_sim_drive.launch.py` on the street: a reversal from −0.3 to +0.3 rad at 0.8 m/s on the main road, the spike's left turn at −0.111 rad and 1 m/s into the north-south street, steering changes at 1 m/s and +0.3 → 0 at 0.4 m/s there, all with the robot's whole width between the sidewalks and on the street's level. `colcon test --packages-select pilsbot_simulation --ctest-args -L citysim` with `PILSBOT_CITYSIM_TESTS=1` runs it alone.
- `test_sim_cameras.launch.py`, run twice: with `cameras:=true` every image topic, its compressed transport and its `camera_info` publish in the camera's optical frame, the stereo pair carries the baseline, and neither Gazebo's point cloud nor depth `/compressed` exists; with `cameras:=false` no camera topic exists.

They skip themselves when Gazebo Fortress, `ros_gz` (`ros_gz_sim`, `ros_gz_bridge`, `ros_gz_image`) or `gz_ros2_control` is missing, or with `PILSBOT_SKIP_GAZEBO_TESTS=1`; `colcon test --packages-select pilsbot_simulation --ctest-args -LE gazebo` leaves them out.

Mapping (rtabmap) is `pilsbot_navigation`'s `mapping.launch.py` (pilsbot/pilsbot_navigation#2, not written yet); the old `rtabmap_test.launch.py` is gone.
