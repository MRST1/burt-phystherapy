# BURT cradle split v4 — slanted collar seam

**Corrected:** The earlier v1–v3 cuts used X=constant planes through a bent arm. This split follows the existing circular lip where the narrow, bent tube enters the wider distal cuff beneath the return clip.

The actual seam is identifiable in the source STL as 37 sharp mesh edges on a shared plane, with a maximum planarity error of **0.000025 mm**. The plane center in millimeter CAD coordinates is **334.531932109 972.566104373 70.508929485 mm** and its normal is **0.940716208 0.059885445 -0.333866363**. This is a tilted plane, approximately 20 degrees away from a constant-X plane.

## Contents
- `jt2package/meshes_stl/joint3right1_fixed.STL` — main arm, up to the shoulder
- `jt2package/meshes_stl/joint3right1_rotating.STL` — complete wider collar, clip and cuff-end hardware
- `jt2package/burt_stl.urdf` and `jt2package/combined2_stl.urdf`
- A visual comparison preview in `previews/cradle_split_preview_v4.png`

The `cradle_tube_adj` joint now pivots at the measured collar center, along the collar axis. The `palm_disc` and visual-mesh origins compensate for the new joint position. **All other joint definitions including J1/J2 are identical to v3**. The neutral geometry is unchanged.

## Install in Ubuntu
Stop the RViz demo, then run:

```bash
cd ~/burt_ws/src/jt2package
cp burt_stl.urdf burt_stl_before_v4.urdf
cp combined2_stl.urdf combined2_stl_before_v4.urdf
unzip -o ~/Downloads/BURT_cradle_split_v4.zip 'jt2package/*' -d ~/burt_ws/src
source ~/burt_ws/devel/setup.bash
roslaunch jt2package burt_stl_preview.launch
```

Test `cradle_tube_adj` at 0 and ±0.2 rad in RViz. No rebuild required for this URDF-only/mesh-only change.

## Limitations
The split parts have open cut edges and should **not** be used as physical collision meshes in Gazebo. Use simplified collision primitives and validated inertia parameters for a physics simulation. The plane follows the original triangulated seam, but the physical joint-bearing mechanics remain an approximation without the engineering CAD.
