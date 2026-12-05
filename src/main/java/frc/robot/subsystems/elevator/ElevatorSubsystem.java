package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Volts;

import org.littletonrobotics.junction.Logger;

import java.util.Set;
import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

public class ElevatorSubsystem extends SubsystemBase{
    private final ElevatorIO io;
    private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
    private final SysIdRoutine sysId;

    // The height the elevator was last told to go to
    private double m_targetMeters = ElevatorConstants.kBackwardPositionLimit;

    public ElevatorSubsystem(ElevatorIO io) {
        this.io = io;

        this.sysId = new SysIdRoutine(
            new SysIdRoutine.Config(
            null, Volts.of(1), null,
            (state) -> Logger.recordOutput("Elevator/SysIdState", state.toString())
            ),

            new SysIdRoutine.Mechanism(
                (voltage) -> io.setVoltage(voltage.in(Volts)),
                (log) ->
                    log.motor("Elevator Kraken")
                        .voltage(Volts.of(inputs.appliedVolts))
                        .linearPosition(Meters.of(inputs.positionMeters))
                        .linearVelocity(MetersPerSecond.of(inputs.velocityMetersPerSecond)),
                this
            )
        );
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Elevator", inputs);
        Logger.recordOutput("Elevator/TargetMeters", m_targetMeters);
    }

    @Override
    public void simulationPeriodic() {
        io.simulationPeriodic();
    }

    public double getPosition() {
        return inputs.positionMeters;
    }

    public double getVelocity() {
        return inputs.velocityMetersPerSecond;
    }

    public double getStatorCurrent() {
        return inputs.statorCurrentAmps;
    }

    public Command applyVoltage(double volts) {
        return Commands.runOnce(
            () -> io.setVoltage(volts),
            this
        );
    }

    /** Tells the elevator to go to (and hold) the given height */
    public Command applyPosition(double meters) {
        return Commands.runOnce(() -> setTargetMeters(meters), this);
    }

    /** Sends the elevator to (and holds) the given height right away. Not a command. */
    public void setTargetMeters(double meters) {
        m_targetMeters = MathUtil.clamp(meters, ElevatorConstants.kBackwardPositionLimit, ElevatorConstants.kForwardPositionLimit);
        io.setPosition(m_targetMeters);
    }

    /** Like applyPosition(double), but reads the height each time the command runs */
    public Command applyPosition(DoubleSupplier meters) {
        return Commands.defer(() -> applyPosition(meters.getAsDouble()), Set.of(this));
    }

    /** Moves the elevator target up by one increment */
    public Command incrementUp() {
        return Commands.defer(() -> applyPosition(m_targetMeters + ElevatorConstants.kIncrementMeters), Set.of(this));
    }

    /** Moves the elevator target down by one increment */
    public Command incrementDown() {
        return Commands.defer(() -> applyPosition(m_targetMeters - ElevatorConstants.kIncrementMeters), Set.of(this));
    }

    /** The height the elevator was last told to go to */
    public double getTargetMeters() {
        return m_targetMeters;
    }

    /** Run the motor at the supplied voltage */
    public Command runVoltageUnrestricted(DoubleSupplier volts) {
        return Commands.run(() -> io.setVoltage(volts.getAsDouble()), this);
    }

    public Command stop() {
        return applyVoltage(0);
    }

    /** Cuts power right away. Not a command, so it also works while disabled. */
    public void stopNow() {
        io.stop();
    }

    /** Makes the elevator's target wherever the carriage is now (without moving it) */
    public void setTargetToCurrentPosition() {
        m_targetMeters = inputs.positionMeters;
    }

    /**
     * Re-zeros the encoder. Only use this with the carriage resting on the bottom stop!
     * Works while disabled.
     */
    public Command zero() {
        return Commands.runOnce(
            () -> {
                io.zero();
                io.stop();
                m_targetMeters = 0;
            },
            this
        ).ignoringDisable(true);
    }

    public Command sysIdQuasistatic(Direction direction) {
        return sysId.quasistatic(direction);
    }

    public Command sysIdDynamic(Direction direction) {
        return sysId.dynamic(direction);
    }

}