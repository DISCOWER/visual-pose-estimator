# Known issues and limitations

What to be aware of before you trust the numbers, and what is still open.

## Frames and signs

The frames are defined in [`NODES.md`](NODES.md#frames-and-naming).

- **omega is FRD-signed.** 

  The front ends output the frame-to-frame motion in
  an FRD-style chaser frame (x forward, y right, z down), but the map and the
  chaser odometry are ENU / FLU. Compared with FLU, omega y and z have the
  opposite sign. This is why `eval_node.target_omega` is `-0.3` for the sim
  target spinning at `-0.3` rad/s. Check the sign once against `/estimation/omega`
  before comparing numbers.
- **The attitude is relative.** 

  It is chained from frame-to-frame
  registration and starts at identity when tracking starts, so it drifts.
  `target_pose_abs` combines it with the ENU chaser attitude, so its
  orientation mixes both conventions. Position and omega are absolute. The
  mission planner uses only position and omega.


## Position

- **Map-frame outputs depend on mocap.** 

  They are the camera measurement
  chained onto the chaser's odometry (mocap via PX4). `range_bearing` places
  the target in the map with the chaser's pose (`target_position_abs`), and
  gtsam / EKF use the same pose for the target's map position and attitude. So
  any error in the chaser's pose shows up in these outputs. The relative
  measurements don't use the chaser's pose at all: `target_pose_rel` (front
  end), `/estimation/range_bearing` (camera frame) and `omega_rodrigues`.
- **gtsam's position is not estimated in its graph.** 

  The graph uses `target_position_abs` only to anchor the first pose; after
  that its position follows the registration translation and drifts (in sim,
  metres within a minute). So `gtsam_back_end` publishes `target_position_abs`
  as the position of `target_pose_abs`, next to the graph's attitude: the two
  are not one joint estimate. omega and the attitude are unaffected. The proper
  fix is to add `target_position_abs` to the graph as a position factor every
  frame, as the EKF already uses it as a measurement every frame.
- **The target centre is approximate.** 

  Position = centroid of the visible
  surface, pushed back by `target_half_extent` along the viewing direction.

## Timing

- **Camera clocks.** 

  Camera stamps are device time (seconds since the camera
  booted), not ROS time. The Femto Bolt can use host time
  (`stamp_source:=host`), the OAK-D cannot. The estimators only use differences
  between stamps, so this is consistent within one camera.

