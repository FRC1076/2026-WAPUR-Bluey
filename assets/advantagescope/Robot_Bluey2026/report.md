# Robot model update: main_assembly

Built from `export.zip` by cad2ascope 0.1.0.

## Cameras

First build, so there is nothing to compare cameras against yet.

## Moving components

| File | Joint | Type | Signal | Rides on | Triangles |
| --- | --- | --- | --- | --- | --- |
| model_0.glb | `j_elevator` | prismatic | elevator | base | 61,583 |

Model: 296,622 triangles (budget 300,000), 13.3 MB. Frozen joints: 26.

## Warnings (5)

- Onshape cut 85 closed loop(s) of mates to export a tree (joints named *_loop_closure). Parts held together only through a cut will not move together. If a mechanism comes apart when it moves, fasten all but one joint of its loop in the export configuration (PLAN §4 C4).
- 26 joints can move in Onshape but are frozen where they were exported, because they are not j_ mates (for example slider_2, slider_1, ball_2, ball_2_1). That is expected for mates you do not animate. The full list is in manifest.json under frozen_joints.
- 32 part(s) still have default names (part_10, part_10_1, part_11, part_11_1, part_13 ...). Give them clear names in Onshape so reports are readable.
- The PhotonVision calibration folder 'assets/photonvision' does not exist, so every camera uses the fallback resolution and field of view. Fix cameras.photonvision_calibrations in the config.
- Camera driver_cam rides on j_elevator. AdvantageScope's camera view is fixed to the robot, so it shows the view at the exported position only. The generated code still moves it with the mechanism.
