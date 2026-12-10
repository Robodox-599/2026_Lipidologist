package frc.robot.util.motorutil;

import com.ctre.phoenix6.signals.NeutralModeValue;
import dev.doglog.DogLog;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.DoubleSupplier;

public class MotorSubsystem extends SubsystemBase {
  private final MotorConfig config;
  private final MotorIO io;
  private final MotorInputs inputs = new MotorInputs();

  private double positionSetpointRotations = 0.0;
  private double velocitySetpointRPS = 0.0;
  private double positionToleranceRotations = 0.0;

  public MotorSubsystem(MotorConfig config, MotorIO io) {
    super(config.name());
    this.config = config;
    this.io = io;

    setDefaultCommand(dutyCycleCommand(() -> 0.0));
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);

    DogLog.log(config.name() + "/PositionRotations",
        inputs.positionRotations);
    DogLog.log(config.name() + "/VelocityRPS",
        inputs.velocityRPS);
    DogLog.log(config.name() + "/AppliedVolts",
        inputs.appliedVolts);
    DogLog.log(config.name() + "/SupplyCurrentAmps",
        inputs.supplyCurrentAmps);
    DogLog.log(config.name() + "/TorqueCurrentAmps",
        inputs.torqueCurrentAmps);
    DogLog.log(config.name() + "/TemperatureCelsius",
        inputs.temperatureCelsius);
  }

  public MotorInputs getInputs() {
    return inputs;
  }

  public MotorConfig getConfig() {
    return config;
  }

  public MotorIO getIO() {
    return io;
  }

  public double getPositionRotations() {
    return inputs.positionRotations;
  }

  public double getVelocityRPS() {
    return inputs.velocityRPS;
  }

  public double getPositionSetpointRotations() {
    return positionSetpointRotations;
  }

  public double getVelocitySetpointRPS() {
    return velocitySetpointRPS;
  }

  public void setVoltage(double volts) {
    io.setVoltage(MathUtil.clamp(volts, -12.0, 12.0));
  }

  public void setDutyCycle(double dutyCycle) {
    io.setDutyCycle(MathUtil.clamp(dutyCycle, -1.0, 1.0));
  }

  public void setVelocitySetpoint(double mechanismRPS) {
    velocitySetpointRPS = mechanismRPS;
    io.setVelocity(mechanismRPS);
  }

  public void setPositionSetpoint(double mechanismRotations) {
    positionSetpointRotations =
        applyPositionLimits(mechanismRotations);
    io.setPosition(positionSetpointRotations);
  }

  public void setMotionMagicPositionSetpoint(
      double mechanismRotations) {
    positionSetpointRotations =
        applyPositionLimits(mechanismRotations);
    io.setMotionMagicPosition(positionSetpointRotations);
  }

  public void setCurrentPosition(double mechanismRotations) {
    io.setCurrentPosition(mechanismRotations);
    positionSetpointRotations = mechanismRotations;
  }

  public void setNeutralMode(NeutralModeValue neutralMode) {
    io.setNeutralMode(neutralMode);
  }

  public void stop() {
    io.stop();
  }

  public boolean isAtPosition(
      double targetRotations,
      double toleranceRotations) {
    return Math.abs(getPositionRotations() - targetRotations)
        <= toleranceRotations;
  }

  private double applyPositionLimits(double rotations) {
    Double minimum = config.minimumPosition();
    Double maximum = config.maximumPosition();

    if (minimum != null) {
      rotations = Math.max(rotations, minimum);
    }

    if (maximum != null) {
      rotations = Math.min(rotations, maximum);
    }

    return rotations;
  }

  public Command dutyCycleCommand(DoubleSupplier dutyCycle) {
    return runEnd(
        () -> setDutyCycle(dutyCycle.getAsDouble()),
        this::stop);
  }

  public Command voltageCommand(DoubleSupplier voltage) {
    return runEnd(
        () -> setVoltage(voltage.getAsDouble()),
        this::stop);
  }

  public Command velocityCommand(DoubleSupplier velocityRPS) {
    return runEnd(
        () -> setVelocitySetpoint(velocityRPS.getAsDouble()),
        this::stop);
  }

  public Command positionCommand(DoubleSupplier positionRotations) {
    return runEnd(
        () -> setPositionSetpoint(positionRotations.getAsDouble()),
        this::stop);
  }

  public Command motionMagicPositionCommand(
      DoubleSupplier positionRotations) {
    return runEnd(
        () -> setMotionMagicPositionSetpoint(
            positionRotations.getAsDouble()),
        this::stop);
  }

  public Command positionUntilOnTargetCommand(
      DoubleSupplier positionRotations,
      DoubleSupplier toleranceRotations) {
    positionToleranceRotations = toleranceRotations.getAsDouble();

    return positionCommand(positionRotations)
        .until(
            () ->
                isAtPosition(
                    positionRotations.getAsDouble(),
                    toleranceRotations.getAsDouble()));
  }

  public Command setCoastModeCommand() {
    return startEnd(
        () -> setNeutralMode(NeutralModeValue.Coast),
        () -> setNeutralMode(NeutralModeValue.Brake));
  }

  public Command holdPositionCommand() {
    return run(
        () ->
            setPositionSetpoint(
                positionSetpointRotations));
  }

  public Command stopCommand() {
    return runOnce(this::stop);
  }
}
