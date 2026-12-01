// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package frc.robot.subsystems.elevator;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import lib.units.TalonFXUnitConverter;

/**
 * Physics simulation of the elevator: a single Kraken X60 driving a one-stage drum.
 *
 * <p>This runs a real {@link TalonFX} (configured exactly like {@link ElevatorIOKraken}) and feeds its
 * {@link TalonFXSimState} from a WPILib {@link ElevatorSim}. That means MotionMagic, the Slot0 gains,
 * kG and the voltage limits are all executed by the same Phoenix controller code that runs on the robot,
 * so tuning done in sim carries over to the real elevator.
 *
 * <p>Each loop (see {@link #simulationPeriodic()}):
 * <ol>
 *   <li>the TalonFX decides what voltage it wants to put on the motor,</li>
 *   <li>that voltage is limited by the stator current limit,</li>
 *   <li>{@link ElevatorSim} advances the carriage (gravity, back-EMF, hard stops), and</li>
 *   <li>the resulting rotor position / velocity are written back to the TalonFX.</li>
 * </ol>
 *
 * <p>The robot must be <b>enabled</b> in the sim GUI for the TalonFX to output anything.
 */
public class ElevatorIOSim implements ElevatorIO {
    private static final double kLoopPeriodSeconds = 0.020;

    // The physical travel of the carriage. The bottom stop is encoder zero (see ElevatorIO.zero()),
    // and kForwardPositionLimit is "max height - slack margin", so the top stop is that plus the margin.
    private static final double kBottomStopMeters = 0.0;
    private static final double kTopStopMeters = ElevatorConstants.kForwardPositionLimit + ElevatorConstants.kSlackMargin;

    // Meters of carriage travel per radian of drum rotation (includes the cascade stages)
    private static final double kEffectiveDrumRadiusMeters = ElevatorConstants.kMetersPerDrumRotation / (2 * Math.PI);

    // One Kraken X60. VoltageOut and MotionMagicVoltage are not FOC, so this is the non-FOC motor model.
    private final DCMotor m_gearbox = DCMotor.getKrakenX60(1);

    // The same hardware and control setup as ElevatorIOKraken
    private final TalonFX m_motor = new TalonFX(ElevatorConstants.kLeaderID, ElevatorConstants.kCANBus);
    private final TalonFXSimState m_motorSim = m_motor.getSimState();
    private final TalonFXUnitConverter m_unitConverter = new TalonFXUnitConverter(ElevatorConstants.kMetersPerDrumRotation);
    private final MotionMagicVoltage m_positionRequest = new MotionMagicVoltage(0).withSlot(0);
    private final VoltageOut m_voltageRequest = new VoltageOut(0);

    private final StatusSignal<Angle> m_positionSignal;
    private final StatusSignal<AngularVelocity> m_velocitySignal;

    private final ElevatorSim m_elevatorSim;

    // What the motor model did on the last simulated loop
    private double m_appliedVolts = 0;
    private double m_motorCurrentAmps = 0;

    public ElevatorIOSim() {
        // Keep this configuration in sync with ElevatorIOKraken so the sim behaves like the robot
        TalonFXConfiguration config = new TalonFXConfiguration();

        config.Feedback.SensorToMechanismRatio = ElevatorConstants.kSensorToMechanismRatio;
        config.MotorOutput.Inverted = ElevatorConstants.kInverted;
        config.MotorOutput.NeutralMode = ElevatorConstants.kNeutralMode;

        // feedforward (kS and kG are plain volts, so they don't get converted)
        config.Slot0.kS = m_unitConverter.fromSIkS(ElevatorConstants.kS);
        config.Slot0.kV = m_unitConverter.fromSIkV(ElevatorConstants.kV);
        config.Slot0.kA = m_unitConverter.fromSIkA(ElevatorConstants.kA);
        config.Slot0.kG = ElevatorConstants.kG;
        config.Slot0.kP = m_unitConverter.fromSIkP(ElevatorConstants.kP);
        config.Slot0.kI = m_unitConverter.fromSIkI(ElevatorConstants.kI);
        config.Slot0.kD = m_unitConverter.fromSIkD(ElevatorConstants.kD);
        config.Slot0.GravityType = GravityTypeValue.Elevator_Static;

        // voltage and current limits
        config.Voltage.PeakForwardVoltage = ElevatorConstants.kPeakForwardVoltage;
        config.Voltage.PeakReverseVoltage = ElevatorConstants.kPeakReverseVoltage;
        config.CurrentLimits.SupplyCurrentLimit = ElevatorConstants.kSupplyCurrentLimit;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = ElevatorConstants.kStatorCurrentLimit;
        config.CurrentLimits.StatorCurrentLimitEnable = true;

        // soft limits (TalonFX wants drum rotations)
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = m_unitConverter.fromSIPos(ElevatorConstants.kForwardPositionLimit);
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = m_unitConverter.fromSIPos(ElevatorConstants.kBackwardPositionLimit);

        // motion magic settings
        config.MotionMagic.MotionMagicCruiseVelocity = m_unitConverter.fromSIVel(ElevatorConstants.kCruiseVelocityMetersPerSec);
        config.MotionMagic.MotionMagicAcceleration = m_unitConverter.fromSIAccel(ElevatorConstants.kAccelerationMetersPerSec2);
        config.MotionMagic.MotionMagicJerk = m_unitConverter.fromSIJerk(ElevatorConstants.kJerkMetersPerSec3);

        m_motor.getConfigurator().apply(config);

        // CTRE's SimState ignores the user-level Inverted config but respects the mounting orientation.
        // ElevatorConstants.kInverted is chosen so that positive voltage moves the carriage up, so the
        // simulated orientation has to follow it or the carriage would drive the wrong way.
        m_motorSim.Orientation = ElevatorConstants.kInverted == InvertedValue.Clockwise_Positive
            ? ChassisReference.Clockwise_Positive
            : ChassisReference.CounterClockwise_Positive;

        m_positionSignal = m_motor.getPosition();
        m_velocitySignal = m_motor.getVelocity();
        BaseStatusSignal.setUpdateFrequencyForAll(50, m_positionSignal, m_velocitySignal);

        m_elevatorSim = new ElevatorSim(
            m_gearbox,
            ElevatorConstants.kSensorToMechanismRatio, // motor rotations per drum rotation
            ElevatorConstants.kSimCarriageMassKg,
            kEffectiveDrumRadiusMeters,
            kBottomStopMeters,
            kTopStopMeters,
            true, // simulate gravity
            kBottomStopMeters // the carriage starts resting on the bottom stop
        );
    }

    @Override
    public void updateInputs(ElevatorIOInputs inputs) {
        StatusSignal.refreshAll(m_positionSignal, m_velocitySignal);

        inputs.appliedVolts = m_appliedVolts;
        // The motor model's current is signed: positive means the motor is pushing the carriage up
        inputs.currentAmps = m_motorCurrentAmps;
        inputs.statorCurrentAmps = m_motorCurrentAmps;

        // Position and velocity come back through the TalonFX (not straight from ElevatorSim) so that
        // they go through the same unit conversion and zero() offset as on the real robot
        inputs.positionMeters = m_unitConverter.toSIPos(m_positionSignal.getValueAsDouble());
        inputs.velocityMetersPerSecond = m_unitConverter.toSIVel(m_velocitySignal.getValueAsDouble());
    }

    @Override
    public void setPosition(double heightMeters) {
        m_positionRequest.withPosition(m_unitConverter.fromSIPos(heightMeters));
        m_motor.setControl(m_positionRequest);
    }

    @Override
    public void setVoltage(double volts) {
        m_voltageRequest.withOutput(volts);
        m_motor.setControl(m_voltageRequest);
    }

    @Override
    public void stop() {
        setVoltage(0);
    }

    /**
     * Like the real encoder, this only changes what the elevator <i>reads</i>. The simulated carriage
     * doesn't move, so zeroing with the carriage off the bottom stop leaves the reading offset from
     * the true height (see {@code Elevator/Sim/CarriageHeightMeters} in the log).
     */
    @Override
    public void zero() {
        m_motor.setPosition(0);
    }

    @Override
    public void simulationPeriodic() {
        // Power the simulated TalonFX
        m_motorSim.setSupplyVoltage(RobotController.getBatteryVoltage());

        // What the TalonFX's own controller (MotionMagic / VoltageOut) wants on the motor right now
        double requestedVolts = m_motorSim.getMotorVoltage();

        // The TalonFX sim doesn't enforce the stator current limit, so do it here. Motor current is
        // I = (V - speed / Kv) / R, so if the requested voltage would push more current than the limit,
        // cutting the voltage by (excess current * R) gives exactly the limit at the current speed.
        // (This is what keeps a stalled motor from pulling hundreds of amps.)
        double rotorRadPerSec = m_elevatorSim.getVelocityMetersPerSecond()
            / kEffectiveDrumRadiusMeters * ElevatorConstants.kSensorToMechanismRatio;
        double requestedAmps = m_gearbox.getCurrent(rotorRadPerSec, requestedVolts);
        double limitedAmps = MathUtil.clamp(
            requestedAmps,
            -ElevatorConstants.kStatorCurrentLimit,
            ElevatorConstants.kStatorCurrentLimit
        );
        double appliedVolts = requestedVolts - (requestedAmps - limitedAmps) * m_gearbox.rOhms;

        m_appliedVolts = appliedVolts;
        m_motorCurrentAmps = limitedAmps;

        // Advance the carriage (gravity, back-EMF and the hard stops are handled by ElevatorSim)
        m_elevatorSim.setInput(appliedVolts);
        m_elevatorSim.update(kLoopPeriodSeconds);

        // Report the new state to the TalonFX. These are rotor values, so the drum values get
        // multiplied by the sensor-to-mechanism ratio.
        double drumRotations = m_unitConverter.fromSIPos(m_elevatorSim.getPositionMeters());
        double drumRotationsPerSecond = m_unitConverter.fromSIVel(m_elevatorSim.getVelocityMetersPerSecond());
        m_motorSim.setRawRotorPosition(drumRotations * ElevatorConstants.kSensorToMechanismRatio);
        m_motorSim.setRotorVelocity(drumRotationsPerSecond * ElevatorConstants.kSensorToMechanismRatio);

        Logger.recordOutput("Elevator/Sim/CarriageHeightMeters", m_elevatorSim.getPositionMeters());
    }
}
