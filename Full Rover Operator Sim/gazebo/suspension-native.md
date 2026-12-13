# Optional physical suspension

`compose_model.py <output> --dynamic --suspension-profile suspension_workbench.example.json`
adds four vertical wheel-travel joints at the DRV-0706 CAD steering seats.
The existing steering/roll IDs, arm and gripper controls, and approximate rover
total mass stay unchanged. At each Gazebo physics step, a C++ system applies
the spring and signed damper force to each joint. The model uses the
front-left DRV-0686 four-bar linkage from the MATLAB-style workbench, mirrored
for the other corners. It uses cubic interpolation of eye length versus
wheel bump and derives motion ratio from the same interpolant.

In the Chrome station, launch with `--mdrs-suspension`, stop the rover,
and open **Drive → Suspension setup**. Set spring rate (N/mm), preload (mm),
and compression and rebound damping (N·s/m). **Apply setup** updates all four
shocks together in Gazebo without restarting. **Restore baseline** returns
to the launch profile. Changes are session-only; tire properties and travel
limits still come from the launch profile.

The compliant profile also limits changes in commanded tire speed during
normal driving. This avoids pitching the chassis with an instantaneous
speed step. A stale command or explicit stop still sends zero immediately.

**Drive / Reset position** stops drive input briefly and returns the rover to
its launch position and heading. It keeps the world and current shock settings.

The example is a starting point, not a calibrated ride setting. It includes
10 N/mm shock spring rate, 19.21 mm preload, 400/650 N·s/m compression/rebound
damping, and a 190/132 mm shock travel envelope. Positive wheel bump shortens
the shock. Native tire deflection adds the workbench's 24 kN/m and 65 N·s/m
vertical contact proxy under each steering group. A rigid terrain mesh still
cannot predict sand sinkage or tire slip on deformable soil.

This reduced-order model preserves CAD wheel centers and real contact forces;
it does not reproduce camber change, toe/scrub, or the full rotating suspension
mesh over travel. In Chrome, the CAD control arms pivot, the upright follows the
measured wheel travel, and the displayed shock rod and spring use eye length
from the same workbench curve. These visuals do not change the force model.
Housing collision moves with each carrier. The diagonal
collision pieces remain at their measured exported positions.

Set up Gazebo Harmonic via the ROS 2 Jazzy environment before composing.
Only the optional path uses a C++ compiler, `pkg-config`, and the installed
`gz-sim8`/`gz-plugin2` development files. It builds the shared object inside
the chosen output folder, not into the repository or system. Keep that
folder until the simulation exits.
