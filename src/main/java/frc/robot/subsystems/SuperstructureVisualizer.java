// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.elevator.ElevatorSubsystem;

/**
 * Logs the poses of the robot's moving parts so the AdvantageScope 3D model ("Bluey (WAPUR 2026)")
 * animates with the real (or simulated) mechanisms.
 *
 * <p>In AdvantageScope's 3D field tab, add the robot and set its "Component poses" source to
 * {@code Superstructure/Visualizer/ComponentPoses}. The array order has to match the components in
 * the model's config.json, so if the model is re-exported with more moving parts, add them to
 * {@link #getComponentPoses()} in the same order as the "components" list in the new config.
 *
 * <p>Poses are robot-relative. A pose of {@code new Pose3d()} means "this part is where it was in the
 * exported CAD", so the elevator pose is just the translation from its bottom position.
 *
 * <p>This is a subsystem (like the visualizer in the 2025 robot code it is based on, it does not
 * require any commands) so that its periodic keeps running while disabled and is not cancelled by
 * {@code CommandScheduler.cancelAll()} in test mode.
 */
public class SuperstructureVisualizer extends SubsystemBase {
    // ---- Values from the cad2ascope export (manifest.json, component 0, joint "j_elevator") ----

    /** Direction the elevator joint slides along, in robot coordinates. A joint value of 0 is the exported (bottom) position. */
    private static final Translation3d kElevatorAxis = new Translation3d(0.0, 0.0, -1.0);
    /** The model's travel limit in meters. The joint value runs from -kElevatorTravelMeters to 0 along the axis above. */
    private static final double kElevatorTravelMeters = 1.6256;

    /** Where the driver camera is in the robot, with the elevator at its exported (bottom) position. It rides on the elevator. */
    private static final Pose3d kDriverCamHomePose = new Pose3d(
        2.147e-06, 0.335244877, 0.463320248,
        new Rotation3d(0.0, Units.degreesToRadians(15.0), Units.degreesToRadians(90.0))
    );

    private final ElevatorSubsystem m_elevator;

    public SuperstructureVisualizer(ElevatorSubsystem elevator) {
        this.m_elevator = elevator;
    }

    /** How far the elevator carriage has moved up from the bottom, in meters. Clamped to what the model can show. */
    private double getElevatorExtensionMeters() {
        return MathUtil.clamp(m_elevator.getPosition(), 0.0, kElevatorTravelMeters);
    }

    /**
     * How far the elevator has moved from its exported position, as a robot-relative offset.
     * Extending the elevator is a negative joint value along the (downward pointing) joint axis,
     * which moves the carriage up.
     */
    private Translation3d getElevatorOffset() {
        double jointValue = -getElevatorExtensionMeters();
        return kElevatorAxis.times(jointValue);
    }

    /** Poses of every moving part of the model, in the same order as the components in its config.json */
    private Pose3d[] getComponentPoses() {
        return new Pose3d[] {
            new Pose3d(getElevatorOffset(), new Rotation3d()) // component 0: j_elevator
        };
    }

    /** Where the driver camera is right now. It moves up and down with the elevator. */
    private Pose3d getDriverCamPose() {
        return new Pose3d(
            kDriverCamHomePose.getTranslation().plus(getElevatorOffset()),
            kDriverCamHomePose.getRotation()
        );
    }

    @Override
    public void periodic() {
        Logger.recordOutput("Superstructure/Visualizer/ComponentPoses", getComponentPoses());
        Logger.recordOutput("Superstructure/Visualizer/DriverCamPose", getDriverCamPose());
    }
}
