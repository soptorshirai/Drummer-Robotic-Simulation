# Unitree drummer code map

This guide follows the current ROS 2 implementation from the beat schedule to the stick-tip solver and the joint positions published for RViz. See [Kinematics.drawio](Kinematics.drawio) for the flow diagrams and [Kinematics.md](Kinematics.md) for the broader design notes.

## File tree

```text
drummer/
├── Kinematics.drawio                 Editable sequencing and IK diagrams
├── Kinematics.md                     Kinematics design notes
├── KinematicsFileTree.md             This guide
├── ProjectPlan.md                    Project scope and milestones
├── README.md                         Repository overview and usage
├── g1_description/                   G1 robot description package and meshes
│   └── urdf/g1_29dof.urdf             Robot joints, limits, stick frames, and geometry
├── drum_kit/                         Drum kit description and geometry
│   └── drum_kit.urdf                  Default kit loaded by the launch file
├── wide_drum_kit.urdf                 Alternate kit description
├── rviz/                             Visualization settings
│   └── viewurdfplus.rviz              Default RViz configuration
└── unitree_drummer/                   ROS 2 package root
    ├── README.md                      Package overview
    ├── package.xml                    ROS package metadata and dependencies
    ├── setup.cfg                      Places Python executables where ros2 run can find them
    ├── setup.py                       Installs modules, launch/config files, and the drummer executable
    ├── resource/                      ROS package index resources
    │   └── unitree_drummer            Marker used to discover the installed package
    ├── config/                        Example input data
    │   └── test_groove.json           Example 60 BPM chart with times, targets, and priorities
    ├── launch/                        ROS startup configuration
    │   └── drummer.launch.py         Loads the models and starts playback and visualization
    └── unitree_drummer/                Importable Python package
        ├── __init__.py                Python package marker
        ├── kinematics.py              Combines the primary and secondary tasks into one IK step
        ├── KinematicChain.py          Parses URDF chains and computes poses and Jacobians
        ├── primary_task/              Generates and tracks a selected stick-tip reference
        │   ├── __init__.py            Subpackage marker
        │   ├── approach_trajectory_primarytask.py
        │   └── tip_position_primarytask.py
        ├── secondary_task/            Computes posture and self-repulsion motion
        │   ├── __init__.py            Subpackage marker
        │   ├── comfortable_pose_secondarytask.py
        │   └── self_repulsion_secondarytask.py
        ├── sequencing/                Defines drum targets and assigns an arm to each beat
        │   ├── __init__.py            Subpackage marker
        │   ├── drum_targets_sequencing.py
        │   ├── choose_arm_sequencing.py
        │   └── assign_arms_sequencing.py
        └── utils_ros/                  ROS playback and shared math helpers
            ├── __init__.py            Subpackage marker
            ├── trajectory_node.py    Plans, samples, and publishes the joint positions
            ├── TrajectoryUtils.py    Position and velocity interpolation
            └── TransformHelpers.py   Vectors, rotations, transforms, and ROS conversions
```

## How a beat becomes joint positions

1. **Launch.** The launch file gives the scaled G1 URDF to the robot state publisher and the drummer node. The node selects the waist and both arms as the active joints and initializes a seated pose.
2. **Assign arms once at startup.** For each entry in the node's `BEAT_LINE`, the planner simulates both arms approaching the drum's hover point with the same IK solver used in playback. It skips the beat if both fail. On acceptance, it carries the simulated hover joint command and the scheduled recovery end into the next assignment. The installed `test_groove.json` is an example fixture. The node currently reads its hard-coded beat line.
3. **Generate a reference at each tick.** Once a subscriber connects, playback samples a cubic approach to hover, a 0.15 s downstroke to contact, or a 0.20 s recovery to hover. After the final stroke, it holds the last hover. Each sample provides one arm, a desired tip position, and a desired tip velocity.
4. **Solve the primary task.** Forward kinematics gives the current tip position `p` and position Jacobian `J`. The solver adds feed-forward velocity to proportional position feedback, caps the Cartesian speed, and maps it to joint velocity with damped least squares.
5. **Apply the secondary tasks.** The solver adds posture correction to weighted self-repulsion. It projects that result through `I - Jinv @ J` before adding it to the primary velocity. Damping makes this projection approximate, so secondary motion can affect tip tracking.
6. **Publish.** The solver integrates the combined velocity with a 10 ms step and clamps positions to the URDF limits. The node merges the updated active joints into the full seated pose and publishes `JointState` on `joint_states`. Joint velocity limits are checked during candidate approach simulation. The playback IK update clamps joint positions.

## Kinematics

### [kinematics.py](unitree_drummer/unitree_drummer/kinematics.py)

All target positions and velocities are expressed in the pelvis frame. Every chain uses the same active-joint order, so a Jacobian has three rows per linear or angular component and one column per active joint. Joints outside that chain have zero columns. The two stick-tip chains share the waist joints, and each has its own arm joints.

| Function | What it does |
| --- | --- |
| `DrummerKinematics.__init__` | Builds the joint-name index, both tip chains, repulsion chains, and comfortable pose. Reads URDF position and velocity limits and sets the solver gains. |
| `make_chain(frame)` | Builds a chain from `pelvis` to the given frame, using the shared joint order. |
| `move_tip(target_position, previous, arm, dt, target_velocity)` | Forms `q` from the previous joint command, solves primary and secondary velocities, integrates and clamps the result, then returns a new joint-name-to-position map. |
| `tip_position(previous, arm)` | Evaluates the selected tip's current position from the joint command. Playback uses it to start each approach from the current tip. |
| `arm_cost(...)` | Delegates one candidate approach simulation to the sequencing module. |
| `choose_arm(...)` | Delegates arm comparison to the sequencing module. |

```text
v       = cap_speed(v_desired + lam * (p_desired - p_current))
Jinv    = J.T @ inverse(J @ J.T + gamma^2 * I)
qdot1   = Jinv @ v
qdot2   = c * repulsion + lam2 * (q_goal - q)
N       = I - Jinv @ J
q_next  = clip(q + dt * (qdot1 + N @ qdot2), q_min, q_max)
```

### [KinematicChain.py](unitree_drummer/unitree_drummer/KinematicChain.py)

| Function or type | What it does |
| --- | --- |
| `info(node, string)` | Logs a chain message if a ROS node is supplied. |
| `error(node, string)` | Logs an error when a node is supplied, then raises `ValueError`. |
| `read_HTML(node)` | Waits for URDF XML on `/robot_description` using a temporary subscriber. Its nested `callback(msg)` saves the message text. The drummer normally supplies the XML directly. |
| `parse_HTML(node, html, baseframe, tipframe)` | Walks parent joints from tip to base, normalizes moving axes, and returns the transforms in base-to-tip order. The argument named `html` contains URDF XML. |
| `JointType` | Defines fixed, revolute (including continuous URDF joints), and linear (prismatic) steps. |
| `URDFStep.__init__` | Stores a joint's name, type, fixed origin transform, local axis, and a slot for its active-joint index. |
| `URDFStep.__repr__` and `URDFStep.__str__` | Produce a compact summary and a detailed multiline description, respectively. |
| `KinematicChain.__init__` | Parses the chain, maps moving joints to Jacobian columns, and optionally checks the expected joint list. |
| `KinematicChain.report()` | Logs the full chain step by step. |
| `KinematicChain.fkin(q)` | Composes URDF origins and joint motions, returning `(position, rotation, Jv, Jw)` in the base frame. A revolute joint contributes `axis × (tip - joint_origin)` to `Jv` and its axis to `Jw`. A linear joint contributes its axis to `Jv`. |

## Primary tasks

| File | Function | What it does |
| --- | --- | --- |
| `approach_trajectory_primarytask.py` | `approach_duration(window)` | Clamps the available approach time to 0–1 s. |
| `approach_trajectory_primarytask.py` | `approach_trajectory_primarytask(t, window, p_start, p_hover)` | Samples a cubic with zero endpoint velocities. Returns hover and zero velocity once the approach ends or when its duration is zero. |
| `tip_position_primarytask.py` | `tip_position_primarytask(chain, q, target_position, lam, max_tip_speed, gamma, target_velocity)` | Evaluates the selected tip's linear Jacobian and returns `(qdot1, J, Jinv)`. An omitted target velocity is treated as zero. The solver tracks three position coordinates. |

The approach function generates the reference. The tip position function tracks that reference or any other position/velocity sample supplied by playback, including the strike and recovery.

## Secondary tasks

| File | Function | What it does |
| --- | --- | --- |
| `comfortable_pose_secondarytask.py` | `comfortable_pose(active_joints, joint_indices)` | Builds a mostly zero joint target. The left/right shoulder rolls are +0.35/−0.35 rad, and both elbows are set to 0.30 rad. |
| `comfortable_pose_secondarytask.py` | `comfortable_pose_secondarytask(q, q_goal, lam2)` | Computes proportional joint velocity toward the comfortable pose. |
| `self_repulsion_secondarytask.py` | `arm_points(arm_chains, q)` | Samples the elbow-to-wrist, wrist-to-stick, and stick-to-tip segments, interpolating both position and linear Jacobian. Includes the tip. |
| `self_repulsion_secondarytask.py` | `torso_points(torso_chain, q)` | Samples three points along the torso's local Z axis. Uses torso rotation and the angular Jacobian to account for the point offsets. |
| `self_repulsion_secondarytask.py` | `self_repulsion_secondarytask(arm_chains, torso_chain, q)` | Compares point pairs across arms and between each arm and the torso. Within 0.16 m (arm–arm) or 0.21 m (arm–torso), maps a distance-based repulsion through the transpose of the relative point Jacobian and adds the contributions. |

The repulsion acts on sampled points and enters the solver as a soft motion preference.

## Sequencing

| File | Function or data | What it does |
| --- | --- | --- |
| `drum_targets_sequencing.py` | `DrumTarget`, `DRUM_TARGETS` | Defines an immutable contact/hover pair and the pelvis-frame lookup for seven drumheads. Hover sits 5 cm along the drumhead's local +Z. Coordinates are baked in for the default kit height. |
| `choose_arm_sequencing.py` | `crossover(kinematics, q)` | Measures how far the right tip has moved left of the left tip along pelvis Y. |
| `choose_arm_sequencing.py` | `arm_cost(kinematics, target_position, previous, arm, dt, window)` | Simulates one approach with repeated `move_tip` calls. Scores initial tip distance, total joint travel, worst Jacobian conditioning, and worst crossover. A final error over 15 mm or a simulated joint speed above its URDF limit yields infinite cost. Returns cost, terms, diagnostics, and the final simulated command. |
| `choose_arm_sequencing.py` | `choose_arm_sequencing(kinematics, target_position, previous, dt, window)` | Scores both arms from the same state and returns the cheapest feasible arm with both sets of diagnostics. Returns `None` for the arm when neither cost is finite. |
| `assign_arms_sequencing.py` | `assign_arms_sequencing(kinematics, beats, start_command, downstroke_s, recovery_s, dt)` | Processes beats in time order. Computes the free window before each downstroke, carries forward only accepted beats, and returns the assigned `(time, drum, arm)` tuples plus a log for every input beat. |

The scheduler models one strike at a time. The feasibility simulation ends at hover, while playback also samples contact and recovery. Changing the launch argument `kit_z` moves the displayed kit relative to the pelvis. The baked-in target coordinates still refer to the default placement.

## ROS startup and playback

| File | Function | What it does |
| --- | --- | --- |
| `drummer.launch.py` | `scaled_g1_description(path, scale)` | Validates the scale and scales URDF geometry and positional offsets for the G1 model. |
| `drummer.launch.py` | `scale_dimensions(dimensions, scale)` | Scales the space-separated numbers in a URDF attribute. |
| `drummer.launch.py` | `kit_robot_description(path)` | Loads the kit URDF and resolves relative mesh references to absolute file URIs. |
| `drummer.launch.py` | `simulation_nodes(context)` | Resolves launch settings and creates the two state publishers, the pelvis-to-kit static transform, the drummer, and optional RViz. |
| `drummer.launch.py` | `generate_launch_description()` | Declares the arguments and schedules `simulation_nodes` to run with the resolved context. |
| `trajectory_node.py` | `TrajectoryNode.__init__` | Validates drum names and stroke timing, builds the models and seated state, assigns arms, and starts the publisher and 100 Hz timer. |
| `trajectory_node.py` | `TrajectoryNode.scheduled_target(elapsed, previous)` | Selects and samples the approach, downstroke, recovery, or final hover. Caches the current tip at the start of each approach. |
| `trajectory_node.py` | `TrajectoryNode.update()` | Starts the clock when a subscriber connects. On each tick with a playable schedule, samples the reference and advances the active joints. Publishes the full posture each tick. |
| `trajectory_node.py` | `format_plan_entry(entry)` | Formats one beat's assignment or skip and both arms' diagnostics. The nested `arm_summary(arm)` formats one candidate's cost, terms, hover error, and peak velocity ratio. |
| `trajectory_node.py` | `main(args=None)` | Initializes ROS, spins the node, and cleans up on shutdown. It is the entry point registered by `setup.py`. |

## Shared utility functions

### [TrajectoryUtils.py](unitree_drummer/unitree_drummer/utils_ros/TrajectoryUtils.py)

All six functions return position and velocity at the sampled time.

| Function | What it does |
| --- | --- |
| `hold(p0)` | Returns a stationary position. |
| `interpolate(t, T, p0, pf)` | Samples a linear move at constant velocity. |
| `goto(t, T, p0, pf)` | Samples a cubic move with zero endpoint velocities. Used by the approach, downstroke, and recovery. |
| `spline(t, T, p0, pf, v0, vf)` | Samples a cubic with specified endpoint positions and velocities. |
| `goto5(t, T, p0, pf)` | Samples a quintic with zero endpoint velocities and accelerations. |
| `spline5(t, T, p0, pf, v0, vf, a0, af)` | Samples a quintic with specified endpoint positions, velocities, and accelerations. |

### [TransformHelpers.py](unitree_drummer/unitree_drummer/utils_ros/TransformHelpers.py)

| Functions | What they do |
| --- | --- |
| `cross(a, b)`, `crossmat(a)` | Compute a cross product and construct the skew matrix satisfying `crossmat(a) @ b = cross(a, b)`. |
| `pzero()`, `pxyz(x, y, z)` | Create a zero position or a position from components. |
| `nx()`, `ny()`, `nz()`, `nxyz(x, y, z)` | Create X, Y, and Z unit axes or an axis vector from the given components. |
| `vzero()`, `vxyz(x, y, z)` | Create zero velocity or a velocity vector from components. |
| `Reye()`, `Rotx(alpha)`, `Roty(alpha)`, `Rotz(alpha)`, `Rotn(n, alpha)` | Build the identity rotation and rotations about X, Y, Z, or a supplied axis. |
| `pmid(p0, p1)`, `Rmid(R0, R1)` | Compute the midpoint of two positions or orientations. |
| `pinter(p0, p1, s)`, `vinter(p0, p1, sdot)` | Compute a linearly interpolated position and its velocity from the interpolation fraction or rate. |
| `Rinter(R0, R1, s)`, `winter(R0, R1, sdot)` | Interpolate along the relative rotation axis and compute the associated angular velocity, respectively. |
| `ep(pd, p)`, `eR(Rd, R)` | Compute the desired-minus-current position and a rotation error vector built from the orientations' corresponding axes. |
| `Teye()`, `T_from_Rp(R, p)`, `p_from_T(T)`, `R_from_T(T)` | Create the identity or a 4×4 rigid transform and extract its position or rotation. |
| `quateye()`, `quat_from_xyzw(x, y, z, w)` | Create the identity quaternion and a quaternion from components in XYZW order. |
| `quat_from_R(R)`, `R_from_quat(quat)` | Convert between a rotation matrix and an XYZW quaternion. |
| `axisangle_from_R(R)`, `R_from_RPY(roll, pitch, yaw)` | Extract a rotation axis and angle or build a rotation from roll, pitch, and yaw. |
| `p_from_URDF_xyz(xyz)`, `R_from_URDF_rpy(rpy)`, `T_from_URDF_origin(origin)`, `n_from_URDF_axis(axis)` | Convert URDF position, orientation, origin, and axis fields to NumPy representations. |
| `p_from_Point(point)`, `p_from_Vector3(vector3)` | Extract XYZ arrays from ROS point and vector messages. |
| `quat_from_Quaternion(quaternion)`, `R_from_Quaternion(quaternion)` | Convert a ROS quaternion message to an XYZW array or a rotation matrix. |
| `T_from_Pose(pose)`, `T_from_Transform(transform)` | Build rigid transforms from ROS pose and transform messages. |
| `Point_from_p(p)`, `Vector3_from_v(v)` | Build ROS point and vector messages from arrays. |
| `Quaternion_from_quat(quat)`, `Quaternion_from_R(R)` | Build ROS quaternion messages from an XYZW array or a rotation matrix. |
| `Pose_from_Rp(R, p)`, `Pose_from_T(T)` | Build ROS pose messages from rotation and position or a rigid transform. |
| `Transform_from_Rp(R, p)`, `Transform_from_T(T)` | Build ROS transform messages from rotation and position or a rigid transform. |
| `Twist_from_vw(v, w)` | Build a ROS twist message from linear and angular velocity vectors. |
