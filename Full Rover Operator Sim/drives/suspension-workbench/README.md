# Suspension workbench

Compare changes to the suspension geometry and spring settings with the interactive wheel-travel model. From the repository root, run:

```sh
python -m http.server 8765 --bind 127.0.0.1 --directory "Full Rover Operator Sim/drives"
```

Open [the workbench](http://127.0.0.1:8765/suspension-workbench/) in a browser with WebGL 2.

- Drag the wheel or scrub a plot to inspect a pose. Change the load, spring, or shock mounts and compare with the pinned baseline.
- Select **Lower eye +10 mm** to compare a mount change at the same load. Download the sweep as CSV to analyze it separately.
- Select **Drive sim mesh** to inspect the fixed Inventor export. The workbench loads the existing [suspension mesh](../rover_base_description/meshes/suspension.obj) and [bearing locations](../rover_base_description/rover_base.json).

The moving linkage uses the planar `Suspension 26-27` notebook geometry. Its original equation implies 25.4 mm of installed preload. The starting load of 120 N is an example. The model computes wheel force from shock force and the motion ratio. Animated rover CAD requires measured pivot axes, upright joint centers, and shock-eye centers.

With Node.js, run the model and mesh checks from the repository root:

```sh
node --test "Full Rover Operator Sim/drives/suspension-workbench/workbench.test.mjs"
```
