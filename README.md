# Scan 'N Plan Workshop

Framework for developing and operating simple Scan 'N Plan applications in which a robot:
- Executes a scan path with a depth camera
- Reconstructs the surface of the objects observed by the camera
- Plans a tool path on the reconstructed surface
- Plans robot motions to execute the tool path
- Executes the process path

## Core Packages

- **snp_application** - Contains a GUI application `Qt` widget, behavior tree plugins, and behavior tree configuration files
- **snp_motion_execution** - Contains files to simulate robotic motion
- **snp_motion_planning** - Contains a planning server based on `tesseract` for generating freespace and process motions; contains custom `tesseract` inverse kinematics plugins, planning task plugins, and planner profiles
- **snp_msgs** - Contains ROS message and service definitions generating tool paths and motion plans, and executing robot trajectories
- **snp_scanning** - Contains files to convert a YAML file into a robot scan path and to simulate `industrial_reconstruction`
- **snp_tpp** - Contains custom tool path planning GUI widgets and source code for the region of interest selection mesh modifier and SNP-specific raster tool path planner 

## Build Setup

1. Install the source dependencies after cloning this repository into a `colcon` workspace
    ```bash
    cd <snp_workspace>
    vcs import --shallow --debug src < src/scan_n_plan_workshop/dependencies_tesseract.repos
    vcs import --shallow --debug src < src/scan_n_plan_workshop/dependencies.repos
    # Source the ROS distro before running rosdep
    source /opt/ros/<distro>/setup.bash
    rosdep install --from-paths src --ignore-src -r -y
    ```

    > Note: some `rosdep` dependencies specified by `tesseract` may be not resolved, but it is generally okay to ignore these if building with the command specified below.

## Build
Build the repository with the following command (including a few CMake arguments to ignore modules of `tesseract` that are not needed)

```bash
colcon build --cmake-args -DTESSERACT_BUILD_FCL=OFF -DBUILD_RENDERING=OFF
```

## Application-specific Implementations
This repository provides a framework for operating a Scan 'N Plan application.
Several complete Scan 'N Plan applications based on this repository can be found in the following repositories:

- [Automate 2022](https://github.com/ros-industrial-consortium/snp_automate_2022)
- [Automate 2023](https://github.com/ros-industrial-consortium/snp_automate_2023)
- [Robotic Blending Milestone 5](https://github.com/ros-industrial-consortium/snp_blending)

## SAM XL Modifications/Additions

### Motion planning service for contact motions

Served on `/generate_contact_motion_plan` by default.

Type: [`snp_msgs/srv/GenerateContactMotionPlan`](snp_msgs/srv/GenerateContactMotionPlan.srv)

Planning with this service returns a motion plan similar to `/generate_motion_plan`, but with the following modifications:

- Does not move back to the initial position at the end of the motion
- Adds a waypoint to the approach segment "above the surface". The offset must be specified in `pre_contact_offset` (in tool frame)
- Adds a waypoint to the departure segment "above the surface". The offset must be specified in `post_contact_offset` ( in tool frame)
- Allows for planning from any state by specifying `from_state`. If empty, plans from current state.

The service still returns 3 segments: `approach`, `process` and `departure`.

### Publishing environment is optional

Environment updates can be published over `/tf` by setting the `publish_tf` parameter to `true` (`false` by default).

### Reachability check service

Served on `/check_reachability` by `snp_reachability_node` in the `snp_reachability` package.

Type: [`snp_msgs/srv/CheckReachability`](snp_msgs/srv/CheckReachability.srv)

Reports how many reachable IK solutions each requested pose has. The node mirrors the planning server's environment, so the planning server must be running.

- Poses can be given in any static environment link. Other frames are looked up in TF, which must also contain the environment's root link.
- **Collisions are not checked yet.** Every pose with an IK solution is reported as `REACHABLE_IN_COLLISION`.

| Parameter | Default | Description |
|---|---|---|
| `tool_axis_sampling` | `true` | Also try each pose rotated about the TCP Z axis, in 10 degree steps |
| `tf_timeout` | `0.5` | Maximum time to wait for a TF lookup, in seconds |
