package frc.robot.subsystems.elevator;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.util.Units;
import frc.robot.Constants.CANConstants;

public class ElevatorConstants {
    public static final int kLeaderID = 33; // TODO: set the real CAN ID
    public static final CANBus kCANBus = CANConstants.kCANivoreBus; // TODO: check if this is on the CANivore or the rio bus

    // voltage
    public static final double kPeakForwardVoltage = 12;
    public static final double kPeakReverseVoltage = -12;

    // values
    public static final InvertedValue kInverted = InvertedValue.CounterClockwise_Positive; // depends on orientation
    public static final NeutralModeValue kNeutralMode = NeutralModeValue.Brake; // Stop the elevator from falling upon disable

    // current limits
    public static final double kSupplyCurrentLimit = 40; // TODO: check these
    public static final double kStatorCurrentLimit = 80;

    // magic motion, in meters of carriage travel
    // Keep these slow until kG and kP are tuned, then raise them
    public static final double kCruiseVelocityMetersPerSec = 999; // TODO: tune
    public static final double kAccelerationMetersPerSec2 = 999; // TODO: tune
    public static final double kJerkMetersPerSec3 = 0; // target jerk (0 = no jerk limit)

    // gains in SI units (volts per meter), TODO: tune these values
    public static final double kP = 40;
    public static final double kI = 0;
    public static final double kD = 1;
    public static final double kS = 0.10;
    public static final double kG = 0.4;
    public static final double kV = 4.33;
    public static final double kA = 0.11;

    // cascade elevator calculations
    public static final double kSensorToMechanismRatio = 5; // TODO: check this value
    public static final double kDrumPitchDiameter = Units.inchesToMeters(1.757); // TODO: check this value
    public static final double kStages = 1; // one stage elevator
    public static final double kMetersPerDrumRotation = kDrumPitchDiameter * Math.PI * kStages;

    // soft limits, in meters
    public static final double kSlackMargin = 0; // leeway in position limits for safety
    // Placeholder kept well under any plausible travel. Level heights above this get clamped to it.
    public static final double kForwardPositionLimit = 2; // TODO: measure the real travel, then set this to (max height - kSlackMargin)
    public static final double kBackwardPositionLimit = kSlackMargin;

    // how far one increment up/down moves the elevator, in meters
    public static final double kIncrementMeters = 0.05; // TODO: tune

    public static final double kElevatorManualControlVolts = 3.0;

    // simulation only (used by ElevatorIOSim)
    // TODO: weigh the real carriage. 5.4 kg is the mass at which kG above exactly cancels gravity for this
    // drum and gearing. (kA above would imply ~14.6 kg, so one of kG / kA needs re-tuning on the real robot.)
    public static final double kSimCarriageMassKg = 5.4;
}
