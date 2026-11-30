# pilsbot_description
Contains the urdf and xacro description files for the Pilsbot model, plus the corresponding meshes.

## xacro arguments

`pilsbot.urdf.xacro` needs `hardware`, there is no default:

- `hardware:=real` selects the robot's `pilsbot_driver/PilsbotDriver` with the serial ports and steering calibration from the robot profile.
- `hardware:=gazebo` selects `gz_ros2_control/GazeboSimSystem` (Gazebo Fortress) and adds the `<gazebo>` block from `pilsbot.gazebo.urdf.xacro`: the `gz_ros2_control` system plugin, wheel friction, the OAK and CSI camera sensors, and the GNSS (NavSat) and IMU sensors (their gz topic names are listed in that file). It also needs `controller_overrides:=<params file>` with the robot profile's controller geometry and `use_sim_time`, which `pilsbot_driver`'s `pilsbot.launch.py` writes; the plugin loads `pilsbot_control/config/<controller_config>` and then that file.

The `real` URDF has no `<gazebo>` element. Gazebo Classic is not supported.

An empty or other value stops xacro with an error naming the argument and the allowed values.

`cameras:=true|false` (default `true`) matters only with `hardware:=gazebo`: `false` leaves the five camera sensors out of the `<gazebo>` block, so nothing is rendered; the `gz_ros2_control` plugin, the GNSS and IMU sensors and everything else stay. The `real` URDF is the same either way. The check is case-sensitive, but xacro turns `True` and `False` into the same booleans, strips spaces around the value, and treats an empty value (`cameras:=`) as no value, so these mean `true`, `false` and the default. Other values (`TRUE`, `1`, `yes`, …) stop xacro.

`color_camera_rate:=15|30` (default `30`, the robot's) matters only with `hardware:=gazebo`: the update rate of the two colour sensors, the OAK's colour camera and the CSI camera. At 15 they render on the same ticks as the mono and depth cameras (15 Hz), which makes the sim faster; `pilsbot_simulation`'s `sim.launch.py` defaults to 15 (its README has the numbers). Other values stop xacro.

The CSI camera's images are in `front_camera_optical_frame` (REP 103 optical frame under `front_camera_link`: z forward, x right, y down), on the robot and in the sim. The sim's CSI sensor is 1280×720 at 30 fps (`color_camera_rate`) with the field of view of the robot's calibration (`jetson_camera` `camera_info/camera.yaml`, scaled to 1280×720) and no distortion: Fortress's ogre2 does not render lens distortion, so its `camera_info` says D = 0 to match its pinhole images.

The GNSS antenna is `gps` (`nmea_navsat_driver`'s default frame, so `/fix` in old bags matches) and the BNO085 IMU near the rear axle is `imu_link`, both fixed to `base_link` in both URDFs. Their poses are placeholders (`TODO: measure`) until the robot is measured. With `hardware:=gazebo`, a Fortress `navsat` sensor on `gps` (gz topic `navsat`, 1 Hz) and an `imu` sensor on `imu_link` (gz topic `imu`, 100 Hz) are noise-free; `pilsbot_simulation`'s relay adds the M8's and BNO085's errors and publishes `/fix` and `/imu/data`. The IMU has no `<orientation_reference_frame>`, so its orientation is relative to the robot's pose at spawn, like the BNO085's game rotation vector. The world needs `<spherical_coordinates>` and the NavSat and Imu systems. The relay, the bridge and a world with these come with pilsbot/pilsbot_simulation#21; until that is merged, the two sensors publish nothing.

```
xacro $(ros2 pkg prefix --share pilsbot_description)/urdf/pilsbot.urdf.xacro hardware:=real
```

`robot_profile` picks the profile file (default: `profiles/pilsbot.yaml`).
