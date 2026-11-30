package frc.robot.subsystems.elevator;

import org.littletonrobotics.junction.AutoLog;

public interface ElevatorIO {
    @AutoLog
    public static class ElevatorIOInputs {
        public double appliedVolts = 0;
        public double currentAmps = 0;
        public double statorCurrentAmps = 0;
        public double motorTempDegreesC = 0;

        public double positionMeters = 0;
        public double velocityMetersPerSecond = 0;
    }

    public abstract void updateInputs(ElevatorIOInputs inputs);
    public abstract void setVoltage(double volts);
    public abstract void setPosition(double positionMeters);
    public abstract void stop();
    /** Tells the encoder that the carriage is at 0 (the bottom stop) right now */
    public abstract void zero();
    public default void simulationPeriodic() {}

}