# Cleanup manifest — source ZIPs to clean Catkin workspace

## Retained for active ROS 1 work

**`jt2package`**: `combined2.urdf` remains the MoveIt source model; `combined3.urdf`, `humanarm3.urdf`, `jtefgazeboc.urdf`, all four corresponding Gazebo launchers, `armsync4.py`, `roboview3.rviz`, `world/sit.world`, seven referenced STL meshes, and package metadata.

**`MoveIt3`**: original MoveIt generated config and launches, including `demo.launch`, `demo_gazebo.launch`, `move_group.launch`, the SRDF and kinematics/planning configurations, fake and Gazebo controller placeholders, and Setup Assistant configuration. The three unused alternative model files listed below moved to archive.

## Archived (preserved; outside `src/`)

### jt2package

- All 26 files previously in `SOURCEASNEEDED/` (their existing legacy status is preserved).
- Older or currently unreferenced models: `combined.urdf`, `geometryuni.urdf`, `geosimpuni2.urdf`, `jtgazt.urdf`, and `jtefgazeboc.xacro`.
- Old scripts: `armpos.py`, `armpos2.py` (pose-inspection diagnostics, kept as references).
- Experimental `gsgs2.launch` (double-defines `robot_description`; would not run as a reliable combined Gazebo/MoveIt launch).
- Old documents: `ReadMe.txt`, `UpdatedReadMe.txt`, `jointtester2.pdf`, original placeholder `README.md`.
- Five unreferenced `Shelled Model full system ...` STL assets (stand/pillar and four wheel files).

### MoveIt3

- `config/gazebo_jointtester2.urdf`
- `config/gazebo_cylinder_base_robot.urdf`
- `config/jointtester2.srdf`

These three files are not referenced by the active generated launch chain; they appear to be historical model/configuration variants. They have been preserved for future review.

## Small infrastructure edits (not changes to robotics behavior)

1. Organized `jt2package` Gazebo launchers under `launch/`, the primary Python script under `scripts/`, the RViz layout under `rviz/`.
2. Updated four historical Gazebo launchers to load URDFs via `$(find jt2package)/...` instead of a fragile `src/jt2package/...` path; updated the RViz config path in the same files.
3. Added `jt2package/launch/burt_demo.launch` to include the already-working MoveIt RViz demo entry point without Gazebo.
4. Added documentation. `MoveIt3` generated planning and controller launch/configuration contents were kept unchanged.

**Intentionally unchanged:** `combined2.urdf`, `combined3.urdf`, other model URDFs, the MoveIt SRDF, kinematics and joint limits, `armsync4.py`, and collision settings.

The original input ZIPs are separate and remain available. No runtime execution against ROS, MoveIt or Gazebo was possible in this environment.
