# DRV-0706 non-arm rover description

`rover_base.urdf` and `meshes/` are the portable visual/kinematic asset. The
meshes come from the Autodesk Inventor export of `DRV-0706.iam`: chassis,
suspension at the exported pose, mast and deck equipment, and four steerable
wheel groups. No arm geometry, arm controls, or hardware plugins are included.

- Each corner has a vertical steer joint and a lateral roll joint. The
  exported assemblies were rotated about their estimated steer axes to give
  straight-ahead wheels at zero. Only one of the two overlapping tire
  visuals is kept per corner; rolling plates follow the corresponding tires.
- Tire contact uses cylinders rather than CAD tread. The central chassis uses
  a fitted box. Four cylinders and eight oriented boxes fit the suspension
  housings and diagonal pieces in the CAD export. They leave the belly and
  suspension gaps open. The mast has no collision geometry.
- The CAD-derived steer-pivot grid is approximately 783 × 783 mm. The
  retained tire mesh measures about 293 mm diameter × 114 mm wide. All URDF
  lengths are in metres; the root origin is at floor height under the steer
  grid. Forward is defined toward Inventor +X, left toward −Z, up toward +Y.
- The suspension is fixed at the exported pose. Each steering axis is centered
  on the corresponding 85 mm suspension bearing seat, rather than the detached
  actuator-stack origin. Wheel centers share the steering axes in XY; their CAD
  floor contact height is preserved. The gray couplers are simulation-only
  visuals across the missing interface in the export. They clear the tire
  envelope and add no collision geometry. No Inventor parts or mates changed.
- The arm mount aligns the 0596 flange and yaw axis with the round-ended deck
  slot. See the [station mount notes](../../operator-station/README.md#drv-0706-geometry).
  Verify the real mount assembly and mass properties before hardware use.
- Display meshes are welded on a 0.1 mm grid; named catalogue fasteners and
  redundant/degenerate triangles were omitted. Materials are simplified.
  Retain ownership and sharing restrictions of the original team CAD.

## Use

Keep the relative URDF and OBJ paths together for standalone viewers. For
ROS 2, place this directory in a colcon workspace's `src/` and build
`rover_base_description`; the installed URDF uses package URIs. Use a separate
simulation namespace or ROS domain. The operator station loads these visual meshes directly and uses rover_base.json in both motion models. This is not a dynamics-ready MuJoCo vehicle.

To regenerate with NumPy and the same Inventor export:

    python convert_drv0706.py /path/to/DRV-0706.glb .

`geometry_report.json` records the source hash and the triangle counts.
