# jt2package — BURT model + tracking

Active model: `combined2.urdf` (original, unchanged). The Python entry point is `scripts/armsync4.py` (unchanged).

- `launch/burt_demo.launch`: starts the MoveIt fake-controller + RViz demonstration.
- `launch/geosimpgaz.launch`: historical simplified Gazebo model, **not** MoveIt-controlled.
- `launch/intgaz.launch`: historical detailed STL-mesh Gazebo model.
- `launch/humanarm.launch`: human-only Gazebo model.
- `launch/gsgs.launch`: alternative combined model Gazebo spawn.
- `rviz/roboview3.rviz`: old saved RViz view.
- `meshes/`: seven STL files actually referenced by the detailed BURT URDF.

Geometry, joint limits, SRDF collision settings and wrist/cuff orientation code are left **exactly as supplied**. Older experiments live in `../../archive/jt2package/` and are not in the ROS package path.
