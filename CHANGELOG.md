# Changelog

All notable changes to this project are documented here. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the project uses [Semantic Versioning](https://semver.org/spec/v2.0.0.html): before 1.0, a minor version may break configs or the module API.

## [0.20.0] - 2026-12-08

### Added

- `--newest-first` and `--server-memory-limit`, with `--serve`: send viewers that join late the newest data first, so they show the live data at once, and set how much history the server keeps for them (1 GiB by default).

## [0.19.0] - 2026-12-08

### Added

- `scalars` and `bar_chart` fields can go through an array of messages, e.g. `markers.pose.position.x` on a `MarkerArray`, giving a value per element. `scalars` names each element's series after a field of the element with `names_field`, e.g. `markers.ns`.

## [0.18.0] - 2026-11-05

### Added

- `joint_states` plots joints' positions, velocities or efforts, with `plot` and `plot_entity_path`, each joint as a series of its own. Plots do not need the robot model.
- `joint_states` takes `prefer`, setting which source logs a joint that also arrives on `/tf`: `tf`, `joint_states` or `both`. A joint whose preferred source stops sending it is moved by the other a second later.
- `auto.joint_states`: `topics`, the `JointState` topics to show, and the `prefer` and `plot` their `joint_states` modules get. It cannot be combined with a module mapped to `JointState` in `auto.modules`, which would replace it.

### Changed

- A joint on both `/tf` and a `JointState` topic is logged from `/tf` only by default, not from both, which made the viewer sluggish with robot_state_publisher at high rates. Set `prefer: both` for the old behaviour.
- Discovered `JointState` topics are shown with one `joint_states` module, plotting only position by default, not with `joint_states` and `scalars`. Set `auto.joint_states.plot` to plot velocity and effort too.
- The config models and `load_config` are in `ros_rerun_bridge.config`. `ModuleConfig` and `QoSConfig` can still be imported from `ros_rerun_bridge.base`.

## [0.17.1] - 2026-11-05

### Added

- Published on PyPI: install with `uv tool install --python-preference only-system ros-rerun-bridge` or `pipx install ros-rerun-bridge`. A tag `v*` builds and publishes a release once CI passes.
- `ros-rerun-bridge` warns when it runs in the system Python, where its NumPy 2 can break other ROS nodes, and says what to do when it cannot import `rclpy`: source ROS, or install it for the distro's Python.

### Changed

- The README's links are absolute, so they work on PyPI too.

## [0.17.0] - 2026-11-05

### Added

- Automatic discovery, with `--auto` or `auto: true`. The bridge also shows the topics a config does not list, as they appear, picking a built-in module for each by its message type, and QoS that works with its publishers.
- Discovered topics follow the ROS graph. A topic is removed when a few scans in a row find no publisher for it, and comes back with a new one. Latched topics are never removed. Stale data is cleared when a topic is removed, except for TF, plots and logs. A topic is shown again with a new module if its type changes, and subscribed again if its publishers' QoS changes.
- `auto` settings: `include` and `exclude` topic patterns; `frames`, setting how TF frames are drawn (as axes, without names, by default); `scan_period` and `stale_scans`, setting how often the bridge looks and when a topic is removed; `never_stale`, for topics never removed; and `modules`, naming the module, built-in or your own, to show a message type's topics with.
- Discovered `JointState` topics move the robot model, on the same entity as `/tf`, with or without robot_state_publisher, and plot each joint's position, velocity and effort.
- `--global-frame`, overriding the config's `global_frame`.
- `docs/LIMITATIONS.md`, listing known limitations and what to do instead.
- Modules have a `close()`, which releases their subscription and any other ROS resources, and a `clear()`, which clears what they drew.

### Changed

- `--config` is optional with `--auto`, and so is a config's `modules`.
- `joint_states` warns once, rather than every 5 seconds, while it has no robot model.
- The builder subscribes a module only once it is fully built, so no message reaches a half-built module. A module constructed without the builder no longer subscribes by itself.

## [0.16.1] - 2026-11-04

### Added

- ROS 2 Lyrical support. CI tests on Jazzy and Lyrical.

### Changed

- Depends on `empy` and `lark`: from Lyrical, every ROS message class imports them.

## [0.16.0] - 2026-10-30

### Added

- `scalars` takes a `names_field`, naming an array's elements from a string array in the message, e.g. a `JointState`'s `name`. Each element is plotted as a series of its own, found by its name, so several publishers on one topic, such as `/joint_states`, no longer mix their values in one series.

### Removed

- `scalars`'s `colours` param: Rerun gives each series a colour of its own.

## [0.15.0] - 2026-10-30

### Added

- `camera_info` takes an `image_plane_distance`, setting how far in front of the camera images are drawn in 3D.

### Changed

- The perception example draws its image plane through its 3D detections.

## [0.14.0] - 2026-10-30

### Added

- `MESH_RESOURCE` markers, loading Collada, glTF, OBJ, PLY and STL meshes from `package://` and `file://` paths, scaled by the marker and coloured by it or by their own materials.
- The markers example ends its cycle with a Collada mesh.

## [0.13.0] - 2026-10-30

### Added

- `detections_2d` and `detections_3d` modules, drawing `vision_msgs` detection boxes labelled with their class, tracking id and score, and coloured by class.

### Changed

- The segmentation example is now the perception example, with 2D and 3D detections too.
- The README opens with a config and the command to run it, as a config is all the bridge needs.

## [0.12.0] - 2026-10-28

### Added

- `segmentation_image` module, drawing segmentation masks over their camera image, with class names and colours.
- A segmentation example.

## [0.11.1] - 2026-10-28

### Changed

- Every module's config, its `params` and fields included, is checked before a viewer opens. A config error stops the bridge with its message, naming the module, instead of a traceback.
- An error handling a message says where it was raised.

### Fixed

- compressedDepth images from ROS 2 Humble, whose format names no codec, are read as PNG.
- An unstamped `msg_type` for `pose`, e.g. `Pose`, is an error when the bridge starts, instead of on every message.
- A new robot model replaces the old one's geometry, instead of being drawn over it.
- Organised point clouds with padded rows keep every point, and a cloud without colours no longer keeps an earlier cloud's.
- An empty particle cloud clears the particles, and weight fading starts from the configured colour's alpha.
- `states` and `diagnostics` show messages arriving late, e.g. from a replayed bag, in their place, which were left out as unchanged.
- A compressed image with an empty `format` is read as JPEG, as `sensor_msgs/CompressedImage` defines.
- A line strip marker keeps its per-point colours.
- `params` given to a module that takes none are an error.

## [0.11.0] - 2026-10-28

### Added

- `rosout` module, showing ROS log entries in Rerun's text log view, per logger.
- `diagnostics` module, showing each diagnostic status's level as states over time, and its messages as text logs.
- A logs and diagnostics example.
- The README covers recording, and viewing ROS bags through the bridge or in Rerun directly.

## [0.10.0] - 2026-10-28

### Added

- `pose` module, drawing a pose as axes, and its position covariance as an ellipsoid for `PoseWithCovarianceStamped` and `Odometry`.
- `pose_array` module, drawing an arrow per pose.
- `wrench` module, drawing force and torque arrows.
- A geometry example: a robot's pose with covariance, guesses at it, and a force-torque sensor.

### Changed

- A `module` path that does not name a `TopicToComponentModule` subclass is an error when the bridge starts.

## [0.9.0] - 2026-10-28

### Added

- `axis_length` and `frame_names` params for `tf` and `joint_states`, drawing each frame's axes and name, as rviz's TF display does. Each frame is drawn on its own entity under `frames`, so the viewer can show or hide each one.

### Changed

- The mobile robot and robot arm examples show their frames as named axes, and the MoveIt example its link frames as axes.

## [0.8.0] - 2026-10-28

### Added

- `depth_image` module, for 16UC1 and 32FC1 depth images, drawn as point clouds through the camera's pinhole.
- `compressed_depth_image` module, for compressedDepth images in PNG (16UC1) and RVL.

### Changed

- The camera example is now an RGB-D camera: its colour and aligned depth images show the same rippling surface.

## [0.7.0] - 2026-10-28

### Added

- `states` module, showing a field of any message type as discrete states over time, with labels and colours per value.
- A states example: a robot's mode and a warning light.

## [0.6.0] - 2026-10-28

### Added

- `bar_chart` module, drawing an array field of any message type as bars, e.g. joint efforts.

### Changed

- The robot arm example also shows its joint positions as bars.

## [0.5.0] - 2026-10-28

### Added

- `variance` and `unit` params for `scalars`: a value's uncertainty, drawn as a band, and its unit, using Rerun's measurements.

### Changed

- The range sensor example plots its readings with their uncertainty.
- The robot arm example's gripper fingers touch when closed.

## [0.4.0] - 2026-10-27

### Added

- Series style params for `scalars`: lines or points, names, colours, line width and interpolation (e.g. steps), and marker shape and size.
- `examples/`: runnable examples, each a config, a viewer layout and a publisher of made-up data, for a robot arm, a mobile robot, a camera, a point cloud, a range sensor, markers and plot styles.

### Changed

- The example configs moved from `example_configs/` to `examples/nav2_turtlebot3/` and `examples/moveit_panda/`.

### Fixed

- Colour params (`scalars`, `range`, `particle_cloud`) reject channels outside 0-255, which Rerun would otherwise wrap round.

## [0.3.0] - 2026-10-27

### Removed

- `odometry` module: `scalars` plots the same velocities, and any other field. Replace `module: odometry` with `module: scalars`, `msg_type: nav_msgs.msg.Odometry` and `params: { fields: [twist.twist.linear.x, twist.twist.angular.z] }`. The plots move from `<entity_path>/vel` and `<entity_path>/ang_vel` to `<entity_path>/twist/twist/linear/x` and `<entity_path>/twist/twist/angular/z`.

## [0.2.0] - 2026-10-27

### Added

- `scalars` module, plotting numeric fields of any message type as time series.

## [0.1.1] - 2026-10-27

### Fixed

- A marker changing type, or deleted and re-added with the same stamp, was not drawn.
- `TRIANGLE_LIST` markers were not drawn.
- A marker changing to an unsupported type, such as `MESH_RESOURCE`, kept showing its old shape.

## [0.1.0] - 2026-10-27

Requires Rerun 0.40 (pinned), and therefore NumPy 2: run the bridge in its own environment, e.g. with `uv run` (see `docs/INSTALLATION.md`).

### Added

- `tf` module, logging TF as relations between named frames. Every other module places its data in its message's `header.frame_id`, as rviz does.
- `compressed_image`, `marker_array`, `range` and `occupancy_grid` modules.
- `blueprint:` config option, to open the viewer with a saved layout.
- `--allow-origin` option, so web viewers on other machines can connect with `--serve`. With `--serve`, the bridge prints how to connect.
- `auto` point cloud colour mode, the new default: the `rgb` field if the cloud has one, otherwise no colour.
- Mimic joints follow the joint they mimic in `joint_states`.
- `intrinsics` parameter of `camera_info`, to show rectified images with the projection matrix `P`.
- `uv run` and `uv tool install` support, with the Rerun viewer found in the bridge's own environment.
- Test suite, CI, MIT licence, and documentation in `docs/`.

### Changed

- `robot_description` uses Rerun's URDF importer: link geometry is placed in each link's frame and moves with TF or `joint_states`. Collada meshes are scaled by their declared unit, and collision geometry is no longer logged.
- `image` and `camera_info` no longer need OpenCV, `cv_bridge` or `image_geometry`. Images are shown in 3D through the camera's pinhole.
- `qos` config entries are validated: invalid values and unknown keys are errors.
- The config, including its blueprint path, is validated before a viewer opens.
- Built-in modules are only imported when a config uses them, so a missing optional dependency only affects its module.
- `global_frame` sets the frame the default 3D view is rendered in.
- Errors while handling a message are logged with their type, and never stop the bridge.
- `--serve --headless` no longer opens a browser.
- Requires Python 3.12 or later.

### Removed

- `tf_paths` module parameter: configure the `tf` module instead.
- `link_scales` parameter of `robot_description`: Collada units are now applied automatically.
- `encoding_override` parameter of `image`: Rerun displays every supported encoding natively.
- The placeholder box logged at `<global_frame>/box`.

### Fixed

- Messages without a stamp were logged at the time of an unrelated earlier message; they are now logged at the time they are received.
- Topics were handled one at a time, despite the multi-threaded executor.
- Point cloud colours were misaligned when a cloud had NaN points, and had red and blue swapped.
- Laser scans were drawn as one zigzag line instead of one line per ray.
- `particle_cloud` failed in its default `points` mode.
- `CUBE_LIST` and `SPHERE_LIST` markers drew only their first shape.
- The bridge exited with an error, and could lose recorded data, on Ctrl+C.

## [0.0.1] - 2025-11-03

First version: a config-driven bridge with `image`, `camera_info`, `laserscan`, `pointcloud2`, `particle_cloud`, `odometry`, `robot_description` and `joint_states` modules.

[0.20.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.19.0...v0.20.0
[0.19.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.18.0...v0.19.0
[0.18.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.17.1...v0.18.0
[0.17.1]: https://github.com/justagist/ros_rerun_bridge/compare/v0.17.0...v0.17.1
[0.17.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.16.1...v0.17.0
[0.16.1]: https://github.com/justagist/ros_rerun_bridge/compare/v0.16.0...v0.16.1
[0.16.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.15.0...v0.16.0
[0.15.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.14.0...v0.15.0
[0.14.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.13.0...v0.14.0
[0.13.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.12.0...v0.13.0
[0.12.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.11.1...v0.12.0
[0.11.1]: https://github.com/justagist/ros_rerun_bridge/compare/v0.11.0...v0.11.1
[0.11.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.10.0...v0.11.0
[0.10.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.9.0...v0.10.0
[0.9.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.8.0...v0.9.0
[0.8.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.7.0...v0.8.0
[0.7.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.6.0...v0.7.0
[0.6.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.5.0...v0.6.0
[0.5.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.4.0...v0.5.0
[0.4.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.3.0...v0.4.0
[0.3.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.2.0...v0.3.0
[0.2.0]: https://github.com/justagist/ros_rerun_bridge/compare/v0.1.1...v0.2.0
[0.1.1]: https://github.com/justagist/ros_rerun_bridge/compare/v0.1.0...v0.1.1
[0.1.0]: https://github.com/justagist/ros_rerun_bridge/compare/c6298dd...v0.1.0
[0.0.1]: https://github.com/justagist/ros_rerun_bridge/tree/c6298dd
