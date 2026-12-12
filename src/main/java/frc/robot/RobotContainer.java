// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.CANConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.Constants.SystemConstants;
import frc.robot.Constants.SystemConstants.RobotMode;
import frc.robot.commands.drive.TeleopDriveCommand;
import frc.robot.subsystems.Elastic;
import frc.robot.subsystems.Superstructure;
import frc.robot.subsystems.SuperstructureConstants;
import frc.robot.subsystems.SuperstructureVisualizer;
import frc.robot.subsystems.Superstructure.SuperstructureCommandFactory;
import frc.robot.subsystems.SuperstructureConstants.BallState;
import frc.robot.subsystems.drive.DriveIOHardware;
import frc.robot.subsystems.drive.DriveIOSim;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.drive.TunerConstants;
import frc.robot.subsystems.drive.DriveConstants.DriverControlConstants;
import frc.robot.subsystems.drum.DrumIODisabled;
import frc.robot.subsystems.drum.DrumIOKraken;
import frc.robot.subsystems.drum.DrumSubsystem;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.elevator.ElevatorIOKraken;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.robot.subsystems.elevator.ElevatorSubsystem;
import frc.robot.subsystems.grabber.left.LeftGrabberConstants;
import frc.robot.subsystems.grabber.left.LeftGrabberIODisabled;
import frc.robot.subsystems.grabber.left.LeftGrabberIOKraken;
import frc.robot.subsystems.grabber.left.LeftGrabberSubsystem;
import frc.robot.subsystems.grabber.right.RightGrabberConstants;
import frc.robot.subsystems.grabber.right.RightGrabberIODisabled;
import frc.robot.subsystems.grabber.right.RightGrabberIOKraken;
import frc.robot.subsystems.grabber.right.RightGrabberSubsystem;
import frc.robot.subsystems.indexer.IndexerIODisabled;
import frc.robot.subsystems.indexer.IndexerIOKraken;
import frc.robot.subsystems.indexer.IndexerSubsystem;
import frc.robot.subsystems.pickleballintake.PickleballIntakeIODisabled;
import frc.robot.subsystems.pickleballintake.PickleballIntakeIOKraken;
import frc.robot.subsystems.pickleballintake.PickleballIntakeSubsystem;
import lib.control.DynamicSlewRateLimiter2d;
import lib.hardware.hid.SamuraiPS5Controller;
import lib.hardware.hid.SamuraiXboxController;
import lib.vision.VisionLocalizationSystem;

import com.ctre.phoenix6.CANBus.CANBusStatus;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Threads;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
    // The robot's subsystems and commands are defined here...
    private final DriveSubsystem m_drive;
    private final LeftGrabberSubsystem m_leftGrabber;
    private final RightGrabberSubsystem m_rightGrabber;
    private final ElevatorSubsystem m_elevator;
    private final PickleballIntakeSubsystem m_pickleballIntake;
    private final IndexerSubsystem m_indexer;
    private final DrumSubsystem m_drum;

    private final Superstructure m_superstructure;
    @SuppressWarnings("unused")
    private final SuperstructureVisualizer m_superstructureVisualizer;

    private final VisionLocalizationSystem m_vision;

    private final Elastic m_elastic;

    // Command for the driver
    private final TeleopDriveCommand teleopDriveCommand;
    private final DynamicSlewRateLimiter2d driveSlewRateLimiter;

    // Controllers
    private final SamuraiPS5Controller m_driverController =
        new SamuraiPS5Controller(OIConstants.kDriverControllerPort);
    private final SamuraiXboxController m_operatorController =
        new SamuraiXboxController(OIConstants.kOperatorControllerPort);

    /** The container for the robot. Contains subsystems, OI devices, and commands. */
    public RobotContainer() {
        m_vision = new VisionLocalizationSystem();
        m_elastic = new Elastic();

        if (SystemConstants.kMode == RobotMode.REAL && RobotBase.isReal()) {
            // The robot is real! Use the real IO layers
            m_drive = new DriveSubsystem(
                new DriveIOHardware(TunerConstants.createDrivetrain()),
                m_vision,
                m_elastic
            );
            m_leftGrabber = new LeftGrabberSubsystem(new LeftGrabberIOKraken());
            m_rightGrabber = new RightGrabberSubsystem(new RightGrabberIOKraken());
            m_elevator = new ElevatorSubsystem(new ElevatorIOKraken());
            m_pickleballIntake = new PickleballIntakeSubsystem(new PickleballIntakeIOKraken());
            m_indexer = new IndexerSubsystem(new IndexerIOKraken());
            m_drum = new DrumSubsystem(new DrumIOKraken());
        } else {
            // The robot is not real. Use the disabled or simulation IO layers
            m_drive = new DriveSubsystem(
                new DriveIOSim(TunerConstants.createDrivetrain()),
                m_vision,
                m_elastic
            );
            m_leftGrabber = new LeftGrabberSubsystem(new LeftGrabberIODisabled());
            m_rightGrabber = new RightGrabberSubsystem(new RightGrabberIODisabled());
            m_elevator = new ElevatorSubsystem(new ElevatorIOSim());
            m_pickleballIntake = new PickleballIntakeSubsystem(new PickleballIntakeIODisabled());
            m_indexer = new IndexerSubsystem(new IndexerIODisabled());
            m_drum = new DrumSubsystem(new DrumIODisabled());
        }

        // Create the superstructure that brings all of the mechanisms together
        m_superstructure = new Superstructure(
            m_elevator,
            m_leftGrabber,
            m_rightGrabber,
            m_pickleballIntake,
            m_indexer,
            m_drum
        );

        // Logs the poses that animate the AdvantageScope 3D robot model
        m_superstructureVisualizer = new SuperstructureVisualizer(m_elevator);

        registerNamedCommands();
        m_drive.configureAutoBuilder();

        driveSlewRateLimiter = new DynamicSlewRateLimiter2d(
            // The limiter acts on joystick values (-1 to 1), so convert from m/s/s
            () -> DriverControlConstants.elevatorAccelerationMap.get(m_elevator.getPosition())
                / DriverControlConstants.maxTranslationSpeedMPS,
            0
        );

        teleopDriveCommand = DriverControlConstants.kEnableSlewRateLimiter
            ? new TeleopDriveCommand(
                m_drive,
                () -> driveSlewRateLimiter.calculateY(-m_driverController.getLeftX(), -m_driverController.getLeftY()),
                () -> driveSlewRateLimiter.calculateX(-m_driverController.getLeftX(), -m_driverController.getLeftY()),
                () -> -m_driverController.getRightX()
            )
            : new TeleopDriveCommand(
                m_drive,
                () -> -m_driverController.getLeftY(),
                () -> -m_driverController.getLeftX(),
                () -> -m_driverController.getRightX()
            );

        // Set the alliance color
        setAlliance(m_elastic.getSelectedTeamColor());

        // Configure the trigger bindings
        configureBindings();

        configureDriverBindings();

        configureOperatorBindings();

        configureTestBindings();
    }

    /** Use this method to define bindings that are not tied to a specific controller */
    private void configureBindings() {
        // Update alliance from Elastic
        new Trigger(() -> m_elastic.getSelectedTeamColor() == Alliance.Blue)
            .onTrue(Commands.runOnce(() -> setAlliance(Alliance.Blue)).ignoringDisable(true));
        new Trigger(() -> m_elastic.getSelectedTeamColor() == Alliance.Red)
            .onTrue(Commands.runOnce(() -> setAlliance(Alliance.Red)).ignoringDisable(true));
    }

    /** Bind triggers on driver controller to commands */
    private void configureDriverBindings() {
        m_drive.setDefaultCommand(teleopDriveCommand);
        var commandFactory = m_superstructure.getCommandFactory();

        // Brake: L3 or R3 (held)
        m_driverController.L3().or(m_driverController.R3())
            .whileTrue(teleopDriveCommand.applySwerveBrake());

        // Reset gyro: Options
        m_driverController.options()
            .onTrue(Commands.runOnce(() -> m_drive.resetHeading()));

        // Grabber intake left / right: L2 / R2 (held)
        m_driverController.L2()
            .onTrue(commandFactory.intakeCrateLeft())
            .onFalse(commandFactory.endIntakeCrateLeft());
        m_driverController.R2()
            .onTrue(commandFactory.intakeCrateRight())
            .onFalse(commandFactory.endIntakeCrateRight());

        // Grabber outtake (score) left / right: L1 / R1 (held)
        m_driverController.L1()
            .onTrue(commandFactory.scoreCrateLeft())
            .onFalse(commandFactory.endScoreLeftCrate());
        m_driverController.R1()
            .onTrue(commandFactory.scoreCrateRight())
            .onFalse(commandFactory.endScoreRightCrate());

        // Pickleball shooter: D-pad up (held)
        m_driverController.povUp()
            .onTrue(commandFactory.runPickleballShootSequence())
            .onFalse(commandFactory.idleBalls());

        // Pickleball intake: D-pad down (toggle). Toggles from the actual ball state so it can't get out of sync
        m_driverController.povDown()
            .onTrue(Commands.either(
                commandFactory.idleBalls(),
                commandFactory.intakeBalls(),
                () -> m_superstructure.getSuperState().getBallState() == BallState.INTAKE
            ));

        // Elevator levels 1-4: Cross / Circle / Square / Triangle
        m_driverController.cross().onTrue(commandFactory.preL1());
        m_driverController.circle().onTrue(commandFactory.preL2());
        m_driverController.square().onTrue(commandFactory.preL3());
        m_driverController.triangle().onTrue(commandFactory.preL4());
    }

    /** Bind triggers on operator controller to commands */
    private void configureOperatorBindings() {
        var commandFactory = m_superstructure.getCommandFactory();

        // Run first step in shooting sequence (move balls out of flywheel)
        m_operatorController.povLeft()
            .onTrue(commandFactory.clearBallsFromFlywheel())
            .onFalse(commandFactory.idleBalls());

        // Run second step in shooting sequence (spin up flywheel)
        m_operatorController.povRight()
            .onTrue(commandFactory.spinUpFlywheel())
            .onFalse(commandFactory.idleBalls());

        // Run last step in shooting sequence (shoot!)
        m_operatorController.povUp()
            .onTrue(commandFactory.shootBalls())
            .onFalse(commandFactory.idleBalls());

        // Pickleball intake backwards: D-pad down (held). Reverses the intake, indexer and flywheel together.
        m_operatorController.povDown()
            .onTrue(commandFactory.reverseAllBallMotors())
            .onFalse(commandFactory.idleBalls());

        // Adjust pre-scoring preset offset manually
        m_operatorController.leftActive().and(() -> m_superstructure.getSuperState().getCrateState().usePresetOffset)
            .and(m_operatorController.leftStick().negate())
            .whileTrue(m_superstructure.adjustPresetOffset(
                () -> -1 * m_operatorController.getLeftY() * SuperstructureConstants.kPreScorePresetOffsetInputMultiplier
            ));

        // Reset the preset offset to 0: left stick pressed in
        m_operatorController.leftStick()
            .onTrue(m_superstructure.resetPresetOffset());

        // Elevator increment up: right stick pushed up (stick up is negative Y)
        m_operatorController.rightActive()
            .onTrue(m_superstructure.manualCrateState())
            .whileTrue(m_elevator.runVoltageUnrestricted(() -> (-1 * m_operatorController.getRightY() * ElevatorConstants.kElevatorManualControlVolts) + ElevatorConstants.kG))
            .onFalse(m_elevator.applyVoltage(ElevatorConstants.kG));

        // Re-zero the elevator encoder: Back. Only press with the carriage on the bottom stop!
        m_operatorController.back()
            .onTrue(Commands.parallel(
                m_superstructure.manualCrateState(), 
                m_elevator.zero()
            ));

        // Run right grabber in
        m_operatorController.a()
            .onTrue(m_superstructure.manualCrateState())
            .whileTrue(m_rightGrabber.runVoltage(RightGrabberConstants.kIntakeVolts))
            .onFalse(m_rightGrabber.stop());

        // Run right grabber out
        m_operatorController.b()
            .onTrue(m_superstructure.manualCrateState())
            .whileTrue(m_rightGrabber.runVoltage(-RightGrabberConstants.kIntakeVolts))
            .onFalse(m_rightGrabber.stop());
        
        // Run left grabber in
        m_operatorController.x()
            .onTrue(m_superstructure.manualCrateState())
            .whileTrue(m_leftGrabber.runVoltage(LeftGrabberConstants.kIntakeVolts))
            .onFalse(m_leftGrabber.stop());

        // Run left grabber out
        m_operatorController.y()
            .onTrue(m_superstructure.manualCrateState())
            .whileTrue(m_leftGrabber.runVoltage(-LeftGrabberConstants.kIntakeVolts))
            .onFalse(m_leftGrabber.stop());
    }

    /**
     * Test-mode only bindings on the operator controller, for SysId characterization.
     * Run each routine once, in this order, then load the log into SysId.
     * A / B = quasistatic forward / reverse, X / Y = dynamic forward / reverse.
     * Hold LB to run the drum's routines instead of the elevator's.
     * Releasing the button stops the routine.
     */
    private void configureTestBindings() {
        Trigger test = new Trigger(DriverStation::isTest);
        Trigger drum = m_operatorController.leftBumper();
        Trigger elevator = drum.negate();

        test.and(elevator).and(m_operatorController.a()).whileTrue(m_elevator.sysIdQuasistatic(Direction.kForward));
        test.and(elevator).and(m_operatorController.b()).whileTrue(m_elevator.sysIdQuasistatic(Direction.kReverse));
        test.and(elevator).and(m_operatorController.x()).whileTrue(m_elevator.sysIdDynamic(Direction.kForward));
        test.and(elevator).and(m_operatorController.y()).whileTrue(m_elevator.sysIdDynamic(Direction.kReverse));

        test.and(drum).and(m_operatorController.a()).whileTrue(m_drum.sysIdQuasistatic(Direction.kForward));
        test.and(drum).and(m_operatorController.b()).whileTrue(m_drum.sysIdQuasistatic(Direction.kReverse));
        test.and(drum).and(m_operatorController.x()).whileTrue(m_drum.sysIdDynamic(Direction.kForward));
        test.and(drum).and(m_operatorController.y()).whileTrue(m_drum.sysIdDynamic(Direction.kReverse));
    }

    /** Called from Robot.disabledInit. Stops every mechanism so nothing restarts on enable. */
    public void onDisable() {
        m_superstructure.stopAll();
    }

    /** Called when the robot is enabled (auto, teleop or test) */
    public void onEnable() {
        m_superstructure.onEnable();
    }

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        return m_elastic.getSelectedAutonomousCommand();
    }

    public void registerNamedCommands() {
        SuperstructureCommandFactory commandFactory = m_superstructure.getCommandFactory();
        NamedCommands.registerCommand("Home Crates", commandFactory.homeCrates());
        NamedCommands.registerCommand("Clear Flywheel", commandFactory.clearBallsFromFlywheel());
        NamedCommands.registerCommand("Spin Up Flywheel", commandFactory.spinUpFlywheel());
        NamedCommands.registerCommand("Shoot Balls", commandFactory.shootBalls());
    }

    public CANBusStatus getCANivoreBusStatus() {
        return CANConstants.kCANivoreBus.getStatus();
    }

    /** Command to raise thread priority */
    public static Command threadCommand() {
        return Commands.sequence(
            Commands.waitSeconds(25),
            Commands.runOnce(() -> Threads.setCurrentThreadPriority(true, 1)),
            Commands.print("Main Thread Priority raised to RT1 at " + Timer.getFPGATimestamp())
        ).ignoringDisable(true);
    }

    /** Command to change which alliance we are on */
    public void setAlliance(Alliance newAlliance) {
        m_drive.setAllianceRotation(newAlliance);
    }
}