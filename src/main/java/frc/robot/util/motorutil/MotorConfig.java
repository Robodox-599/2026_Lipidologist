package frc.robot.util.motorutil;

import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

public record MotorConfig(
    String name,
    int canId,
    String canBus,
    InvertedValue inversion,
    NeutralModeValue neutralMode,
    double gearRatio,
    double statorCurrentLimitAmps,
    double supplyCurrentLimitAmps,
    Double minimumPosition,
    Double maximumPosition,
    double openLoopRampSeconds,
    double closedLoopRampSeconds,
    double kP,
    double kI,
    double kD,
    double kS,
    double kV,
    double kA,
    double kG,
    Double motionMagicCruiseVelocity,
    Double motionMagicAcceleration,
    Double motionMagicJerk,
    FeedbackSensorSourceValue feedbackSource,
    Integer remoteSensorId,
    Double rotorToSensorRatio,
    double momentOfInertia) {

  public MotorConfig {
    if (gearRatio <= 0.0) {
      throw new IllegalArgumentException("gearRatio must be greater than zero");
    }

    if (minimumPosition != null
        && maximumPosition != null
        && minimumPosition > maximumPosition) {
      throw new IllegalArgumentException("minimumPosition cannot exceed maximumPosition");
    }
  }

  public double mechanismToMotorRotations(double mechanismRotations) {
    return mechanismRotations * gearRatio;
  }

  public double motorToMechanismRotations(double motorRotations) {
    return motorRotations / gearRatio;
  }

  public double mechanismToMotorRPS(double mechanismRPS) {
    return mechanismRPS * gearRatio;
  }

  public double motorToMechanismRPS(double motorRPS) {
    return motorRPS / gearRatio;
  }
}