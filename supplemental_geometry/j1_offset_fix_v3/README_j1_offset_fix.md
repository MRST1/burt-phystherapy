# BURT STL j1 corrected pivot (v3)

This corrects the mistake in the previous v2 patch. **j1 remains a horizontal pitch/rocking joint**, as it was in v1. The problem was its pivot point, not its axis.

## Mechanical interpretation

- `shelledbase.STL` contains concentric semicircular side contours. A fit to these arcs suggests a center near **CAD X=692.19, Y=621.39, Z=692.27 mm**. We use this as a *provisional* position for the unseen internal drive wheel.
- The previous j1 origin was CAD X=692.19, Y=732.97, Z=712.11 mm, up near `joint1-1.STL`.
- The new pivot is about **111.6 mm lower** in the original CAD vertical direction, plus a **19.8 mm horizontal adjustment** in CAD Z to match the housing arcs.
- Both URDFs restore the original horizontal ROS **+X** joint rotation axis.
- The `joint1-1.STL` visual origin and the child `j2` joint origin are compensated so the **neutral assembly (j1 = 0) looks exactly the same as before**. But when j1 moves, the moving arm now rocks about the lower wheel center instead of about the connector's own center.
- No other joints, limits, STLs, MoveIt planning groups, or human geometry are changed.

**Caveat:** the internal wheel is not provided as a separate STL. Its center is inferred from the concentric curved surfaces in `shelledbase.STL`, rather than measured from the physical drive mechanism. Treat this as a well-supported geometric approximation and verify motion using the j1 slider.

## Install in Ubuntu (works over v1 or v2 of the STL assembly)

```bash
cd ~/burt_ws/src/jt2package
cp burt_stl.urdf burt_stl_before_j1_v3.urdf
cp combined2_stl.urdf combined2_stl_before_j1_v3.urdf
unzip -o ~/Downloads/BURT_j1_offset_fix_v3.zip -d ~/burt_ws/src
```

Then restart robot-only preview:

```bash
source ~/burt_ws/devel/setup.bash
roslaunch jt2package burt_stl_preview.launch
```

Move j1 through a modest range at first (e.g. -0.2 to +0.2 rad), verifying that the connector follows the curvature of the shelled-base housing and that `joint2-1.STL` rocks along with it. No recompilation necessary.

After that, test the combined model:

```bash
roslaunch jt2package burt_stl_demo.launch
```

## New URDF j1 origin (relative to `housing_link`)

`xyz="0.000000 0.000130 0.031390"`  `axis xyz="1.000000 0.000000 0.000000"`

Mesh and j2 offsets are compensated. The CAD geometry is unchanged at zero pose.
