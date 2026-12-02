# How To Visualize the Robot CAD and Field AdvantageScope
1. Open AdvantageScope.
2. Select App > Show Assets Folder.
3. Copy all three folders in assets/advantagescope in this repo into the that assets folder.
4. Set the fields to be the WAPUR field model:
    - Open a new AdvantageScope tab of type 2D Field or 3D Field.
        - Note: the field type does not carry from 2D into 3D or vice versa.
    - Open the dropdown and select "WAPUR 2025".
5. Visualize the robot:
    - Open a new tab of type 3D Field in AdvantageScope.
    - Drag in a robot pose under RealOutputs/DriveSubsystem/Pose.
    - Then, drag RealOutputs/Superstructure/Visualizer/ComponentPoses onto the pose you just dragged out. If done correctly, ComponentPoses should be nested under the full robot's pose if done corectly.
    - If it isn't already, right click the ComponentPoses object, and change type to Component.