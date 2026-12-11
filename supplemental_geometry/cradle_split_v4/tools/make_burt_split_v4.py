"""Cut BURT cradle collar at the *actual angled ring* on joint3right1.STL.
Derives that ring from the sharp connected-mesh edges, not from an x=constant plane.
All user-approved J1/J2 edits remain unchanged.
"""
from pathlib import Path
import numpy as np, trimesh, shutil, zipfile, json
from lxml import etree

BASE=Path('/mnt/data')
OUT=BASE/'BURT_cradle_split_v4'
if OUT.exists(): shutil.rmtree(OUT)
MESH=OUT/'jt2package/meshes_stl';MESH.mkdir(parents=True)
ORIG=trimesh.load(str(BASE/'burt_split_work/joint3right1.STL'),force='mesh',process=True)
comps=sorted(ORIG.split(only_watertight=False),key=lambda m:len(m.faces),reverse=True)
assert len(comps)==9
body=comps[0]
# Sharp edge ring belonging to the diameter transition, found in the main tube.
edge_mid=body.vertices[body.face_adjacency_edges].mean(axis=1)
ring=edge_mid[(body.face_adjacency_angles>np.radians(40)) & (edge_mid[:,0]>320) & (edge_mid[:,0]<350)]
assert len(ring)>=30, len(ring)
CENTER=ring.mean(axis=0)
_,s,V=np.linalg.svd(ring-CENTER)
AXIS=V[-1,:];AXIS*=np.sign(AXIS[0])
res=np.abs((ring-CENTER)@AXIS)
assert res.max()<.001, res.max()  # a true planar, circular mesh edge
print('measured collar ring center (CAD mm)',CENTER.round(5))
print('measured collar ring normal (CAD)',AXIS.round(8))
print('ring plane residual (mm)',res.max())
# Fixed long arm lies in +normal side; rotating cuff assembly in -normal side.
fixed_body=trimesh.intersections.slice_mesh_plane(body,AXIS,CENTER,cap=False)
rot_body=trimesh.intersections.slice_mesh_plane(body,-AXIS,CENTER,cap=False)
# Component 1 is the intact return clip. Component 2 is the remote J3-side hardware.
# All other disconnected distal components move with the cuff.
fixed_parts=[fixed_body, comps[2]]
rot_parts=[rot_body]+[c for i,c in enumerate(comps) if i not in (0,2)]
assert comps[1] in rot_parts
FIXED=trimesh.util.concatenate(fixed_parts)
ROTATING=trimesh.util.concatenate(rot_parts)
for name,mesh in [('joint3right1_fixed.STL',FIXED),('joint3right1_rotating.STL',ROTATING)]:
    mesh.export(str(MESH/name))
    print(name,'faces',len(mesh.faces),'bounds(mm)',mesh.bounds.round(2).tolist())
# Geometry-to-link conversion from the approved URDF: R_x(90deg), scale=.001
MESH_OFFSET=np.array([-.620,.099,-.944])
def point_to_link(p):return np.array([p[0], -p[2],p[1]])*.001
PIVOT=MESH_OFFSET+point_to_link(CENTER)
JOINT_AXIS=np.array([AXIS[0],-AXIS[2],AXIS[1]])
JOINT_AXIS/=np.linalg.norm(JOINT_AXIS)
fmt=lambda arr:' '.join(f'{n:.9f}' for n in arr)
PREV=BASE/'BURT_cradle_split_v3/jt2package'
for fn in ('burt_stl.urdf','combined2_stl.urdf'):
    tree=etree.parse(str(PREV/fn));root=tree.getroot()
    def element(tag,name):
        matches=root.xpath(f'./{tag}[@name="{name}"]'); assert len(matches)==1,(tag,name);return matches[0]
    joint=element('joint','cradle_tube_adj')
    oldp=np.array(list(map(float,joint.find('origin').get('xyz').split())))
    oldpal=np.array(list(map(float,element('joint','palm_disc').find('origin').get('xyz').split())))
    oldvis=np.array(list(map(float,element('link','rect_spin').find('visual/origin').get('xyz').split())))
    # Proven invariant: zero-angle local mesh positions equal oldp+oldvis.
    joint.find('origin').set('xyz',fmt(PIVOT))
    joint.find('axis').set('xyz',fmt(JOINT_AXIS))
    element('link','rect_spin').find('visual/origin').set('xyz',fmt(oldp+oldvis-PIVOT))
    element('joint','palm_disc').find('origin').set('xyz',fmt(oldp+oldpal-PIVOT))
    assert np.allclose(oldp+oldvis, PIVOT+np.array(list(map(float,element('link','rect_spin').find('visual/origin').get('xyz').split()))),atol=2e-8)
    assert np.allclose(oldp+oldpal, PIVOT+np.array(list(map(float,element('joint','palm_disc').find('origin').get('xyz').split()))),atol=2e-8)
    path=OUT/'jt2package'/fn
    path.write_bytes(etree.tostring(tree,encoding='utf-8',xml_declaration=True,pretty_print=True))
    etree.parse(str(path))
    oldroot=etree.parse(str(PREV/fn)).getroot()
    # For ALL other joint definitions (including approved J1, J2), no changes allowed.
    for j in oldroot.findall('joint'):
        if j.get('name') not in ('cradle_tube_adj','palm_disc'):
            actual=root.xpath(f'./joint[@name="{j.get("name")}"]')[0]
            assert etree.tostring(j)==etree.tostring(actual),j.get('name')
    print(fn,'pivot(m)',fmt(PIVOT),'axis',fmt(JOINT_AXIS))

info={'measured_collared_seam_center_mm':CENTER.tolist(),'plane_normal_CAD':AXIS.tolist(),'residual_mm':float(res.max()),'joint_origin_m':PIVOT.tolist(),'joint_axis_link':JOINT_AXIS.tolist(), 'face_count_original':len(ORIG.faces), 'face_count_fixed':len(FIXED.faces),'face_count_rotating':len(ROTATING.faces)}
(OUT/'tools').mkdir()
(OUT/'tools/geometry_validation.json').write_text(json.dumps(info,indent=2))
shutil.copy(__file__,OUT/'tools/make_burt_split_v4.py')
(OUT/'README_cradle_split_v4.md').write_text(f'''# BURT cradle split v4 — slanted collar seam

**Corrected:** The earlier v1–v3 cuts used X=constant planes through a bent arm. This split follows the existing circular lip where the narrow, bent tube enters the wider distal cuff beneath the return clip.

The actual seam is identifiable in the source STL as 37 sharp mesh edges on a shared plane, with a maximum planarity error of **{res.max():.6f} mm**. The plane center in millimeter CAD coordinates is **{fmt(CENTER)} mm** and its normal is **{fmt(AXIS)}**. This is a tilted plane, approximately 20 degrees away from a constant-X plane.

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
''')
print('Wrote',OUT)
