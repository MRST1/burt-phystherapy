# BURT STL J2 axis/center correction (v4)

## Diagnosis
`joint1-1.STL` and `joint2-1.STL` have a matching circular bearing surface, but it is **tilted approximately 10.2 degrees**, not horizontal. The v3 URDF rotates `j2` about vertical ROS +Z. That makes the circular bearing surface sweep through a wobble/levering motion when yawed, although it matches at zero.

Both STL files contain points on the same CAD plane (coordinates in millimeters):

`CAD Y = 870.831 - 0.179388 * CAD Z`

The estimated circular bearing center is `CAD (692.190, 742.772, 713.856) mm`. That puts the normal axis into the center of the shared contact circle.

## Correction
- `j2` axis: **old** `0 0 1`; **new** `0 -0.176572 0.984288` (ROS coordinates; negative Y means tilted toward that side).
- `j2` origin: **old** `0 -0.019840 0.131270`; **new** `0 -0.021586 0.121382`, relative to `turner1`.
- Compensated `canadarm` mesh origin and `j3` joint origin to preserve the exact geometry at all-zero joint positions.
- Did **not** modify `j1`, downstream joint axes/ranges, STL files, human, or cuff.

A geometry-only check shows the j2 mating ring remains coplanar under the corrected axis at angles +/-0.96 rad, unlike the vertical-axis model. ROS/RViz motion and physical mechanism still require visual confirmation.

## Install (over v3)
```bash
cd ~/burt_ws/src/jt2package
cp burt_stl.urdf burt_stl_before_j2_v4.urdf
cp combined2_stl.urdf combined2_stl_before_j2_v4.urdf
unzip -o ~/Downloads/BURT_j2_axis_fix_v4.zip -d ~/burt_ws/src
source ~/burt_ws/devel/setup.bash
roslaunch jt2package burt_stl_preview.launch
```

Vary `j2` around the neutral joint position and examine the disc/ring from the side. It should rotate on its inclined bearing without prying away. Restart RViz to reload changes. No build needed for these URDF edits.
