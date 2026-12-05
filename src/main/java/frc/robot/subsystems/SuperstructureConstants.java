// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package frc.robot.subsystems;

import frc.robot.subsystems.drum.DrumConstants;
import frc.robot.subsystems.grabber.GrabberConstants;
import frc.robot.subsystems.indexer.IndexerConstants;
import frc.robot.subsystems.pickleballintake.PickleballIntakeConstants;

public class SuperstructureConstants {
    // Elevator heights for the crate states, in meters
    public static final double kHomeHeightMeters = 0.12;
    public static final double kIntakeHeightMeters = 0.09; // TODO: measure real intake height

    public static final double kPreL1HeightMeters = 0.09;
    public static final double kPreL2HeightMeters = 0.615;
    public static final double kPreL3HeightMeters = 0.87;
    public static final double kPreL4HeightMeters = 1.27;

    // Because of how the grabber is designed, we score slightly below the pre-scoring height
    public static final double kScoreDropMeters = Math.PI - 3; // TODO: tune this value

    public static final double kScoreL1HeightMeters = kPreL1HeightMeters - kScoreDropMeters;
    public static final double kScoreL2HeightMeters = kPreL2HeightMeters - kScoreDropMeters;
    public static final double kScoreL3HeightMeters = kPreL3HeightMeters - kScoreDropMeters;
    public static final double kScoreL4HeightMeters = kPreL4HeightMeters - kScoreDropMeters;

    // Grabber voltages for the crate states
    public static final double kGrabberIntakeVolts = GrabberConstants.kIntakeVolts;
    public static final double kGrabberScoreVolts = GrabberConstants.kOuttakeVolts;

    /** Maximum amount to allow the preset offset to be changed every 20 ms */
    public static final double kPreScorePresetOffsetInputMultiplier = 0.01; // 0.5 m/s at full stick
    /** Furthest the preset offset can be adjusted in either direction */
    public static final double kMaxPreScorePresetOffsetMeters = 0.15;

    public static enum CrateState {
        /** list of all possible crate states and their inputs: elevator height, left grabber, right grabber */
        HOME(kHomeHeightMeters, 0, 0),

        INTAKE_LEFT(kIntakeHeightMeters, kGrabberIntakeVolts, 0),
        INTAKE_RIGHT(kIntakeHeightMeters, 0, kGrabberIntakeVolts),
        INTAKE_BOTH(kIntakeHeightMeters, kGrabberIntakeVolts, kGrabberIntakeVolts),

        PRE_L1(kPreL1HeightMeters, 0, 0, true),
        PRE_L2(kPreL2HeightMeters, 0, 0, true),
        PRE_L3(kPreL3HeightMeters, 0, 0, true),
        PRE_L4(kPreL4HeightMeters, 0, 0, true),

        EJECT_CRATE_LEFT(0, kGrabberScoreVolts, kGrabberIntakeVolts),
        EJECT_CRATE_RIGHT(0, kGrabberIntakeVolts, kGrabberScoreVolts),
        EJECT_CRATE_BOTH(0, kGrabberScoreVolts, kGrabberScoreVolts),
        SCORE_L1_LEFT(kScoreL1HeightMeters, kGrabberScoreVolts, kGrabberIntakeVolts, true),
        SCORE_L1_RIGHT(kScoreL1HeightMeters, kGrabberIntakeVolts, kGrabberScoreVolts, true),
        SCORE_L1_BOTH(kScoreL1HeightMeters, kGrabberScoreVolts, kGrabberScoreVolts, true),
        SCORE_L2_LEFT(kScoreL2HeightMeters, kGrabberScoreVolts, kGrabberIntakeVolts, true),
        SCORE_L2_RIGHT(kScoreL2HeightMeters, kGrabberIntakeVolts, kGrabberScoreVolts, true),
        SCORE_L2_BOTH(kScoreL2HeightMeters, kGrabberScoreVolts, kGrabberScoreVolts, true),
        SCORE_L3_LEFT(kScoreL3HeightMeters, kGrabberScoreVolts, kGrabberIntakeVolts, true),
        SCORE_L3_RIGHT(kScoreL3HeightMeters, kGrabberIntakeVolts, kGrabberScoreVolts, true),
        SCORE_L3_BOTH(kScoreL3HeightMeters, kGrabberScoreVolts, kGrabberScoreVolts, true),
        SCORE_L4_LEFT(kScoreL4HeightMeters, kGrabberScoreVolts, kGrabberIntakeVolts, true),
        SCORE_L4_RIGHT(kScoreL4HeightMeters, kGrabberIntakeVolts, kGrabberScoreVolts, true),
        SCORE_L4_BOTH(kScoreL4HeightMeters, kGrabberScoreVolts, kGrabberScoreVolts, true),
        
        MANUAL(0, 0, 0);

        public final double elevatorHeightMeters;
        public final double leftGrabberVoltage;
        public final double rightGrabberVoltage;
        public final boolean usePresetOffset;

        /** constructor for crate states */
        private CrateState(
            double elevatorHeightMeters,
            double leftGrabberVoltage,
            double rightGrabberVoltage
        ) {
            this.elevatorHeightMeters = elevatorHeightMeters;
            this.leftGrabberVoltage = leftGrabberVoltage;
            this.rightGrabberVoltage = rightGrabberVoltage;
            this.usePresetOffset = false;
        }

        private CrateState(
            double elevatorHeightMeters,
            double leftGrabberVoltage,
            double rightGrabberVoltage,
            boolean usePresetOffset
        ) {
            this.elevatorHeightMeters = elevatorHeightMeters;
            this.leftGrabberVoltage = leftGrabberVoltage;
            this.rightGrabberVoltage = rightGrabberVoltage;
            this.usePresetOffset = usePresetOffset;
        }
    }

    // Pickleball setpoints for the ball states
    public static final double kBallIntakeVolts = PickleballIntakeConstants.kIntakeVolts;
    public static final double kBallReverseVolts = PickleballIntakeConstants.kReverseVolts;
    public static final double kIndexForwardVolts = IndexerConstants.kIndexVolts;
    public static final double kIndexReverseVolts = IndexerConstants.kReverseVolts;
    public static final double kFlywheelShootRadPerSec = DrumConstants.kShootVelocityRadPerSec;
    public static final double kFlywheelReverseRadPerSec = -300; // TODO: tune this value

    public static final double kClearFlywheelSeconds = 2;
    public static final double kMaxSpinUpTimeSeconds = 2;

    public static enum BallState {
        /** list of all possible ball states and their inputs: intake, indexer, flywheel */
        IDLE(0, 0, 0),
        INTAKE(kBallIntakeVolts, 0, 0),
        /** Runs the indexer and flywheel backwards to push out stored balls */
        CLEAR_FLYWHEEL(0, kIndexReverseVolts, kFlywheelReverseRadPerSec),
        /** Runs the intake, indexer, and flywheel all backwards to clear jams */
        REVERSE_ALL(kBallReverseVolts, kIndexReverseVolts, kFlywheelReverseRadPerSec),
        SPINUP(0, 0, kFlywheelShootRadPerSec),
        SHOOT(kBallIntakeVolts, kIndexForwardVolts, kFlywheelShootRadPerSec),
        
        MANUAL(0, 0, 0);

        public final double intakeVoltage;
        public final double indexVoltage;
        public final double flywheelSpeedRadPerSec;

        /** constructor for ball states */
        private BallState(
            double intakeVoltage,
            double indexVoltage,
            double flywheelSpeedRadPerSec
        ) {
            this.intakeVoltage = intakeVoltage;
            this.indexVoltage = indexVoltage;
            this.flywheelSpeedRadPerSec = flywheelSpeedRadPerSec;
        }
    }
}
