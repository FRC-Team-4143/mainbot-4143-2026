# Models
- model.glb -> Drive Train + Hopper + Shooter
- model_0.glb -> Intake
- model_1.glb -> Hood
- model_2.glb -> Hopper Walls

# Using it
1. In Advantage Scope, set the custom assets folder to `layouts/adscope/assets` in this project.
2. On the 3D Field, add `Mechanism3dViz/BasePose` as a robot and choose `2026 MARS/WARS Championship`.
3. Add `Mechanism3dViz/ChampsComponents` under it as a component. It holds all three moving parts in the order above.

# Where it came from
The Championship robot's Onshape assembly ("Top Bot", December 2026), exported as URDF and converted with
[cad2ascope](https://github.com/FRC1076/cad2ascope). The raised hopper stage is left out. The pivot points in
`config.json` and in `Mechanism3dViz.java` must match.
