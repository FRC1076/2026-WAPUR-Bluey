// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package frc.robot.subsystems;

import java.util.Map;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.littletonrobotics.junction.AutoLogOutput;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.SuperstructureConstants.BallState;
import frc.robot.subsystems.SuperstructureConstants.CrateState;
import frc.robot.subsystems.drum.DrumSubsystem;
import frc.robot.subsystems.elevator.ElevatorSubsystem;
import frc.robot.subsystems.grabber.left.LeftGrabberSubsystem;
import frc.robot.subsystems.grabber.right.RightGrabberSubsystem;
import frc.robot.subsystems.indexer.IndexerSubsystem;
import frc.robot.subsystems.pickleballintake.PickleballIntakeSubsystem;
import lib.extendedcommands.SelectWithFallbackCommandFactory;

public class Superstructure {
    public class MutableSuperState {
        private CrateState crateState = CrateState.HOME;
        private BallState ballState = BallState.IDLE;

        /** Returns the crate state. */
        public CrateState getCrateState() {
            return crateState;
        }

        /** Returns the crate state as a string */
        @AutoLogOutput(key = "SuperState/CrateState")
        public String getCrateStateString() {
            return crateState.toString();
        }

        /** Sets the crate state
         *  (note: this does not actually affect the physical robot, it only
         *   affects the variable in the code)
         */
        public void setCrateState(CrateState newCrateState) {
            crateState = newCrateState;
        }

        /** Returns the ball state. */
        public BallState getBallState() {
            return ballState;
        }

        /** Returns the ball state as a string */
        @AutoLogOutput(key = "SuperState/BallState")
        public String getBallStateString() {
            return ballState.toString();
        }

        /** Sets the ball state
         *  (note: this does not actually affect the physical robot, it only
         *   affects the variable in the code)
         */
        public void setBallState(BallState newBallState) {
            ballState = newBallState;
        }
    }

    private final ElevatorSubsystem m_elevator;
    private final LeftGrabberSubsystem m_leftGrabber;
    private final RightGrabberSubsystem m_rightGrabber;

    private final PickleballIntakeSubsystem m_pickleballIntake;
    private final IndexerSubsystem m_indexer;
    private final DrumSubsystem m_flywheel;

    private final MutableSuperState m_superState;
    private final SuperstructureCommandFactory m_commandFactory;

    private double preScorePresetOffset;

    public Superstructure(
        ElevatorSubsystem elevator,
        LeftGrabberSubsystem leftGrabber,
        RightGrabberSubsystem rightGrabber,
        PickleballIntakeSubsystem pickleballIntake,
        IndexerSubsystem indexer,
        DrumSubsystem flywheel
    ) {
        this.m_elevator = elevator;
        this.m_leftGrabber = leftGrabber;
        this.m_rightGrabber = rightGrabber;
        this.m_pickleballIntake = pickleballIntake;
        this.m_indexer = indexer;
        this.m_flywheel = flywheel;

        this.m_superState = new MutableSuperState();
        this.m_commandFactory = new SuperstructureCommandFactory(this);

        preScorePresetOffset = 0;
    }

    public MutableSuperState getSuperState() {
        return m_superState;
    }

    /** Get the Command factory */
    public SuperstructureCommandFactory getCommandFactory() {
        return m_commandFactory;
    }

    @AutoLogOutput
    public double getPreScorePresetOffset() {
        return preScorePresetOffset;
    }

    public void setPreScorePresetOffset(double newOffset) {
        preScorePresetOffset = MathUtil.clamp(
            newOffset,
            -SuperstructureConstants.kMaxPreScorePresetOffsetMeters,
            SuperstructureConstants.kMaxPreScorePresetOffsetMeters
        );
    }

    /**
     * If the current crate state uses the preset offset, re-sends the elevator to
     * that state's height plus the current offset.
     */
    private void reapplyPresetOffset() {
        CrateState state = m_superState.getCrateState();
        if (state.usePresetOffset) {
            m_elevator.setTargetMeters(state.elevatorHeightMeters + preScorePresetOffset);
        }
    }

    /**
     * While running, changes the preset offset by the supplied amount every loop
     * and moves the elevator to match.
     * Does not require the elevator, so it doesn't interrupt preset commands; it only
     * moves the elevator while the crate state uses the preset offset.
     */
    public Command adjustPresetOffset(DoubleSupplier metersPerLoop) {
        return Commands.run(() -> {
            setPreScorePresetOffset(preScorePresetOffset + metersPerLoop.getAsDouble());
            reapplyPresetOffset();
        });
    }

    /** Sets the preset offset back to 0 and moves the elevator to match */
    public Command resetPresetOffset() {
        return Commands.runOnce(() -> {
            setPreScorePresetOffset(0);
            reapplyPresetOffset();
        });
    }

    /** Sets the crate state in the Super State. Does not affect the physical robot. */
    public Command setCrateState(CrateState state) {
        return Commands.runOnce(() -> m_superState.setCrateState(state));
    }

    /** Sets the ball state in the Super State. Does not affect the physical robot. */
    public Command setBallState(BallState state) {
        return Commands.runOnce(() -> m_superState.setBallState(state));
    }

    /** Set the crate state in Super State to manual. */
    public Command manualCrateState() {
        return setCrateState(CrateState.MANUAL);
    }

    /** Set the crate state in Super State to manual. */
    public Command manualBallState() {
        return setBallState(BallState.MANUAL);
    }

    /**
     * Cuts power to every mechanism and resets the super state to HOME / IDLE.
     * Phoenix 6 keeps re-sending the last request, so without this a mechanism
     * that was running when the robot was disabled starts again on enable.
     * Call from disabledInit (it is not a command, so it works while disabled).
     */
    public void stopAll() {
        m_elevator.stopNow();
        m_leftGrabber.stopNow();
        m_rightGrabber.stopNow();
        m_pickleballIntake.stopNow();
        m_indexer.stopNow();
        m_flywheel.stopNow();

        m_superState.setCrateState(CrateState.HOME);
        m_superState.setBallState(BallState.IDLE);
    }

    /** Call when the robot is enabled, so the elevator's target starts where it actually is. */
    public void onEnable() {
        m_elevator.setTargetToCurrentPosition();
    }

    /** Apply the passed in state to the elevator and both grabber sides, all at the same time. */
    public Command applyCrateStateAllParallel(CrateState state) {
        return Commands.parallel(
            setCrateState(state),
            m_elevator.applyPosition(
                () -> state.elevatorHeightMeters + (state.usePresetOffset ? preScorePresetOffset : 0)
            ),
            m_leftGrabber.applyVoltage(state.leftGrabberVoltage),
            m_rightGrabber.applyVoltage(state.rightGrabberVoltage)
        );
    }

    /** Apply the passed in state to the grabber only */
    public Command applyCrateStateGrabberOnly(CrateState state) {
        return Commands.parallel(
            setCrateState(state),
            m_leftGrabber.applyVoltage(state.leftGrabberVoltage),
            m_rightGrabber.applyVoltage(state.rightGrabberVoltage)
        );
    }

    /** Apply the passed in state to the pickleball intake, indexer, and flywheel, all at the same time. */
    public Command applyBallStateAllParallel(BallState state) {
        return Commands.parallel(
            setBallState(state),
            m_pickleballIntake.applyVoltage(state.intakeVoltage),
            m_indexer.applyVoltage(state.indexVoltage),
            // Cut power instead of holding zero velocity so the flywheel can stop properly
            state.flywheelSpeedRadPerSec == 0
                ? m_flywheel.stop()
                : m_flywheel.applyVelocity(state.flywheelSpeedRadPerSec)
        );
    }

    /** Public Commands to be used to bind to triggers in RobotContainer */
    public class SuperstructureCommandFactory {
        private final Superstructure m_superstructure;

        private final SelectWithFallbackCommandFactory<CrateState> m_intakeLeftFactory;
        private final SelectWithFallbackCommandFactory<CrateState> m_intakeRightFactory;
        private final SelectWithFallbackCommandFactory<CrateState> m_endIntakeLeftFactory;
        private final SelectWithFallbackCommandFactory<CrateState> m_endIntakeRightFactory;
        private final SelectWithFallbackCommandFactory<CrateState> m_scoreLeftFactory;
        private final SelectWithFallbackCommandFactory<CrateState> m_scoreRightFactory;
        private final SelectWithFallbackCommandFactory<CrateState> m_endScoreLeftFactory;
        private final SelectWithFallbackCommandFactory<CrateState> m_endScoreRightFactory;

        public SuperstructureCommandFactory(Superstructure superstructure) {
            this.m_superstructure = superstructure;

            Supplier<CrateState> crateState = () -> m_superstructure.getSuperState().getCrateState();

            // Intaking one side while the other side is already intaking runs both
            m_intakeLeftFactory = new SelectWithFallbackCommandFactory<>(
                Map.of(
                    CrateState.INTAKE_RIGHT, applyLater(CrateState.INTAKE_BOTH),
                    CrateState.INTAKE_BOTH, applyLater(CrateState.INTAKE_BOTH)
                ),
                applyLater(CrateState.INTAKE_LEFT),
                crateState
            );

            m_intakeRightFactory = new SelectWithFallbackCommandFactory<>(
                Map.of(
                    CrateState.INTAKE_LEFT, applyLater(CrateState.INTAKE_BOTH),
                    CrateState.INTAKE_BOTH, applyLater(CrateState.INTAKE_BOTH)
                ),
                applyLater(CrateState.INTAKE_RIGHT),
                crateState
            );

            // Ending one side leaves the other side intaking
            m_endIntakeLeftFactory = new SelectWithFallbackCommandFactory<>(
                Map.of(
                    CrateState.INTAKE_BOTH, applyLater(CrateState.INTAKE_RIGHT),
                    CrateState.INTAKE_LEFT, applyLater(CrateState.HOME)
                ),
                Commands::none,
                crateState
            );

            m_endIntakeRightFactory = new SelectWithFallbackCommandFactory<>(
                Map.of(
                    CrateState.INTAKE_BOTH, applyLater(CrateState.INTAKE_LEFT),
                    CrateState.INTAKE_RIGHT, applyLater(CrateState.HOME)
                ),
                Commands::none,
                crateState
            );

            // The score states are also keys so that one side can be scored right after
            // the other without leaving the level
            m_scoreLeftFactory = new SelectWithFallbackCommandFactory<>(
                Map.of(
                    CrateState.PRE_L1, applyLater(CrateState.SCORE_L1_LEFT),
                    CrateState.PRE_L2, applyLater(CrateState.SCORE_L2_LEFT),
                    CrateState.PRE_L3, applyLater(CrateState.SCORE_L3_LEFT),
                    CrateState.PRE_L4, applyLater(CrateState.SCORE_L4_LEFT),
                    CrateState.SCORE_L1_RIGHT, applyLater(CrateState.SCORE_L1_BOTH),
                    CrateState.SCORE_L2_RIGHT, applyLater(CrateState.SCORE_L2_BOTH),
                    CrateState.SCORE_L3_RIGHT, applyLater(CrateState.SCORE_L3_BOTH),
                    CrateState.SCORE_L4_RIGHT, applyLater(CrateState.SCORE_L4_BOTH),
                    CrateState.MANUAL, () -> applyCrateStateGrabberOnly(CrateState.EJECT_CRATE_LEFT),
                    CrateState.EJECT_CRATE_RIGHT, () -> applyCrateStateGrabberOnly(CrateState.EJECT_CRATE_BOTH)
                ),
                () -> applyCrateStateGrabberOnly(CrateState.EJECT_CRATE_LEFT),
                crateState
            );

            m_scoreRightFactory = new SelectWithFallbackCommandFactory<>(
                Map.of(
                    CrateState.PRE_L1, applyLater(CrateState.SCORE_L1_RIGHT),
                    CrateState.PRE_L2, applyLater(CrateState.SCORE_L2_RIGHT),
                    CrateState.PRE_L3, applyLater(CrateState.SCORE_L3_RIGHT),
                    CrateState.PRE_L4, applyLater(CrateState.SCORE_L4_RIGHT),
                    CrateState.SCORE_L1_LEFT, applyLater(CrateState.SCORE_L1_BOTH),
                    CrateState.SCORE_L2_LEFT, applyLater(CrateState.SCORE_L2_BOTH),
                    CrateState.SCORE_L3_LEFT, applyLater(CrateState.SCORE_L3_BOTH),
                    CrateState.SCORE_L4_LEFT, applyLater(CrateState.SCORE_L4_BOTH),
                    CrateState.MANUAL, () -> applyCrateStateGrabberOnly(CrateState.EJECT_CRATE_RIGHT),
                    CrateState.EJECT_CRATE_LEFT, () -> applyCrateStateGrabberOnly(CrateState.EJECT_CRATE_BOTH)
                ),
                () -> applyCrateStateGrabberOnly(CrateState.EJECT_CRATE_RIGHT),
                crateState
            );

            m_endScoreLeftFactory = new SelectWithFallbackCommandFactory<>(
                Map.of(
                    CrateState.SCORE_L1_LEFT, applyLater(CrateState.PRE_L1),
                    CrateState.SCORE_L1_BOTH, applyLater(CrateState.SCORE_L1_RIGHT),
                    CrateState.SCORE_L2_LEFT, applyLater(CrateState.PRE_L2),
                    CrateState.SCORE_L2_BOTH, applyLater(CrateState.SCORE_L2_RIGHT),
                    CrateState.SCORE_L3_LEFT, applyLater(CrateState.PRE_L3),
                    CrateState.SCORE_L3_BOTH, applyLater(CrateState.SCORE_L3_RIGHT),
                    CrateState.SCORE_L4_LEFT, applyLater(CrateState.PRE_L4),
                    CrateState.SCORE_L4_BOTH, applyLater(CrateState.SCORE_L4_RIGHT),
                    CrateState.EJECT_CRATE_LEFT, () -> applyCrateStateGrabberOnly(CrateState.HOME),
                    CrateState.EJECT_CRATE_BOTH, () -> applyCrateStateGrabberOnly(CrateState.EJECT_CRATE_RIGHT)
                ),
                Commands::none,
                crateState
            );

            m_endScoreRightFactory = new SelectWithFallbackCommandFactory<>(
                Map.of(
                    CrateState.SCORE_L1_RIGHT, applyLater(CrateState.PRE_L1),
                    CrateState.SCORE_L1_BOTH, applyLater(CrateState.SCORE_L1_LEFT),
                    CrateState.SCORE_L2_RIGHT, applyLater(CrateState.PRE_L2),
                    CrateState.SCORE_L2_BOTH, applyLater(CrateState.SCORE_L2_LEFT),
                    CrateState.SCORE_L3_RIGHT, applyLater(CrateState.PRE_L3),
                    CrateState.SCORE_L3_BOTH, applyLater(CrateState.SCORE_L3_LEFT),
                    CrateState.SCORE_L4_RIGHT, applyLater(CrateState.PRE_L4),
                    CrateState.SCORE_L4_BOTH, applyLater(CrateState.SCORE_L4_LEFT),
                    CrateState.EJECT_CRATE_RIGHT, () -> applyCrateStateGrabberOnly(CrateState.HOME),
                    CrateState.EJECT_CRATE_BOTH, () -> applyCrateStateGrabberOnly(CrateState.EJECT_CRATE_LEFT)
                ),
                Commands::none,
                crateState
            );
        }

        /** Supplies a new command which applies the given crate state */
        private Supplier<Command> applyLater(CrateState state) {
            return () -> m_superstructure.applyCrateStateAllParallel(state);
        }

        /* CRATE COMMANDS */

        /** Lower the elevator and stop both grabber sides */
        public Command homeCrates() {
            return m_superstructure.applyCrateStateAllParallel(CrateState.HOME);
        }

        /** Intake a crate into the left side of the grabber. Intakes both if the right side is intaking. */
        public Command intakeCrateLeft() {
            return m_intakeLeftFactory.buildCommand();
        }

        /** Intake a crate into the right side of the grabber. Intakes both if the left side is intaking. */
        public Command intakeCrateRight() {
            return m_intakeRightFactory.buildCommand();
        }

        /** Intake crates into both sides of the grabber */
        public Command intakeCrateBoth() {
            return m_superstructure.applyCrateStateAllParallel(CrateState.INTAKE_BOTH);
        }

        /** Stop intaking on the left side. The right side keeps going if it was intaking too. */
        public Command endIntakeCrateLeft() {
            return m_endIntakeLeftFactory.buildCommand();
        }

        /** Stop intaking on the right side. The left side keeps going if it was intaking too. */
        public Command endIntakeCrateRight() {
            return m_endIntakeRightFactory.buildCommand();
        }

        public Command preL1() {
            return m_superstructure.applyCrateStateAllParallel(CrateState.PRE_L1);
        }

        public Command preL2() {
            return m_superstructure.applyCrateStateAllParallel(CrateState.PRE_L2);
        }

        public Command preL3() {
            return m_superstructure.applyCrateStateAllParallel(CrateState.PRE_L3);
        }

        public Command preL4() {
            return m_superstructure.applyCrateStateAllParallel(CrateState.PRE_L4);
        }

        /** Score the left side at the current level. Scores L1 if no level is selected. */
        public Command scoreCrateLeft() {
            return m_scoreLeftFactory.buildCommand();
        }

        /** Score the right side at the current level. Scores L1 if no level is selected. */
        public Command scoreCrateRight() {
            return m_scoreRightFactory.buildCommand();
        }

        /** Go back to the pre-scoring state of the current level (left released). Does nothing if not scoring. */
        public Command endScoreLeftCrate() {
            return m_endScoreLeftFactory.buildCommand();
        }

        /** Go back to the pre-scoring state of the current level (right released). Does nothing if not scoring. */
        public Command endScoreRightCrate() {
            return m_endScoreRightFactory.buildCommand();
        }

        /* BALL COMMANDS */

        /** Stop the pickleball intake, indexer, and flywheel */
        public Command idleBalls() {
            return m_superstructure.applyBallStateAllParallel(BallState.IDLE);
        }

        /** Run the pickleball intake only */
        public Command intakeBalls() {
            return m_superstructure.applyBallStateAllParallel(BallState.INTAKE);
        }

        /** Run the indexer and flywheel backwards to clear balls from the flywheel */
        public Command clearBallsFromFlywheel() {
            return m_superstructure.applyBallStateAllParallel(BallState.CLEAR_FLYWHEEL);
        }

        /** Run the pickleball intake, indexer, and flywheel backwards to clear jams. Keeps running until another ball state is applied. */
        public Command reverseAllBallMotors() {
            return m_superstructure.applyBallStateAllParallel(BallState.REVERSE_ALL);
        }

        /** Spin the flywheel up to shooting speed */
        public Command spinUpFlywheel() {
            return m_superstructure.applyBallStateAllParallel(BallState.SPINUP);
        }

        /** Feed balls into the flywheel. Does not wait for the flywheel, so spin up first. */
        public Command shootBalls() {
            return m_superstructure.applyBallStateAllParallel(BallState.SHOOT);
        }

        public Command runPickleballShootSequence() {
            return Commands.sequence(
                clearBallsFromFlywheel(),
                Commands.waitSeconds(SuperstructureConstants.kClearFlywheelSeconds),
                spinUpFlywheel(),
                Commands.waitUntil(() -> m_flywheel.atSetpoint())
                    .withTimeout(SuperstructureConstants.kMaxSpinUpTimeSeconds),
                shootBalls()
            );
        }
    }
}
