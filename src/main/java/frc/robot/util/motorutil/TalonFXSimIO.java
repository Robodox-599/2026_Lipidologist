package frc.robot.util.motorutil;

import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class TalonFXSimIO implements MotorIO {
  private final MotorConfig config;
  private final DCMotorSim motorSim;

  private final MotorInputs inputs = new MotorInputs();
  private double appliedVolts = 0.0;

  public TalonFXSimIO(MotorConfig config, DCMotor motor) {
    this.config = config;
    motorSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(
                motor,
                config.momentOfInertia(),
                config.gearRatio()),
            motor);
  }

  @Override
  public void updateInputs(MotorInputs inputs) {
    motorSim.update(0.02);

    inputs.positionRotations =
        motorSim.getAngularPositionRotations()
            / config.gearRatio();
    inputs.velocityRPS =
        motorSim.getAngularVelocityRPM() / 60.0
            / config.gearRatio();
    inputs.appliedVolts = appliedVolts;
    inputs.supplyCurrentAmps = motorSim.getCurrentDrawAmps();
    inputs.torqueCurrentAmps = inputs.supplyCurrentAmps;
    inputs.temperatureCelsius = 25.0;
  }

  @Override
  public void setVoltage(double volts) {
    appliedVolts = Math.max(-12.0, Math.min(12.0, volts));
    motorSim.setInputVoltage(appliedVolts);
  }

  @Override
  public void setDutyCycle(double dutyCycle) {
    setVoltage(dutyCycle * 12.0);
  }

  @Override
  public void setVelocity(double mechanismRPS) {
    motorSim.setAngularVelocity(
        mechanismRPS * 2.0 * Math.PI);
  }

  @Override
  public void setPosition(double mechanismRotations) {
    motorSim.setState(
        mechanismRotations * 2.0 * Math.PI,
        motorSim.getAngularVelocityRadPerSec());
  }

  @Override
  public void setMotionMagicPosition(double mechanismRotations) {
    setPosition(mechanismRotations);
  }

  @Override
  public void setNeutralMode(NeutralModeValue neutralMode) {}

  @Override
  public void setCurrentPosition(double mechanismRotations) {
    motorSim.setState(
        mechanismRotations * 2.0 * Math.PI,
        motorSim.getAngularVelocityRadPerSec());
  }

  @Override
  public void setSoftLimitsEnabled(boolean forward, boolean reverse) {}

  @Override
  public void setHardLimitsEnabled(boolean forward, boolean reverse) {}

  @Override
  public void stop() {
    setVoltage(0.0);
  }
}