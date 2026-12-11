# BURT — Rehabilitation Robot Motion Planning

**RViz / MoveIt simulation of a physical-therapy arm and a human forearm target.** This project explores robot modeling, articulated-body visualization, inverse kinematics, and trajectory planning for a robotic forearm support.

The repository preserves the original **ROS 1 / MoveIt 1** planning workspace. Later joint geometry and IK experiments are included separately and have **not** been merged into the main workspace.

## Project highlights

- URDF robot/human models, mesh assets, and MoveIt planning configuration.
- RViz visualization with a selectable human-arm pose and a robot motion-planning group.
- One-shot arm-to-forearm targeting via `armsync4.py`.
- Supplemental design iterations on the cradle, joint-axis geometry, and cuff alignment.

## Requirements

- A **ROS 1** environment with Catkin, RViz, and MoveIt 1 (for example, ROS Noetic on a compatible Ubuntu installation).
- Python dependencies available through the ROS 1/MoveIt installation.
- Gazebo Classic / `gazebo_ros` only for the optional historical Gazebo launch files.

**Compatibility:** This is *not* a ROS 2 Jazzy or MoveIt 2 workspace. It uses `catkin_make` and `roslaunch`. The ROS 2/Gazebo and iPhone AR prototypes developed subsequently are separate work.

## Build and run the RViz demo

From this repository's root (which contains `src/`):

```bash
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
roslaunch jt2package burt_demo.launch
```

In RViz, select the **Human** planning group, choose the **`<random valid>`** goal state, and use **Plan & Execute** to move the human arm. In a second terminal, source the same ROS environment and workspace, then run:

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
python3 "$(rospack find jt2package)/scripts/armsync4.py"
```

The script issues a **single** synchronization/planning attempt, not continuous human tracking. Choose another human pose and rerun it to repeat. An alternative entry point is `roslaunch MoveIt3 demo.launch`.

## Repository layout

| Path | Contents |
| --- | --- |
| `src/jt2package/` | Main URDFs, meshes, visualization and launch files, synchronization script. |
| `src/MoveIt3/` | MoveIt planning groups, joint limits, kinematics and launch configuration. |
| `supplemental_ik/` | Later experimental targeting/alignment scripts; not automatically wired into the demo. |
| `supplemental_geometry/` | Later cradle and joint-axis iterations; not merged into `src/`. |
| `archive/` | Historical project files kept outside the active Catkin source tree. |
| `CLEANUP_MANIFEST.md` | Provenance and workspace-recovery details. |

## Limitations and status

The recovered Catkin workspace has been **statically inspected**, but this packaged copy has not been re-tested in a live ROS 1/MoveIt installation. The historical Gazebo controllers and supplemental geometry are not presented as integrated or validated. This is a simulation/research demonstration, **not a clinical or patient-ready rehabilitation system**.

## License and attribution

No open-source license is included by default. Review third-party CAD/assets and choose a license before inviting reuse or contributions.
