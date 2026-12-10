package frc.robot.util.motorutil;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

public class TalonFXMotorIO implements MotorIO {
  private final TalonFX motor;
  private final MotorConfig config;

  private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0.0);
  private final VoltageOut voltageRequest = new VoltageOut(0.0);
  private final VelocityVoltage velocityRequest = new VelocityVoltage(0.0);
  private final PositionVoltage positionRequest = new PositionVoltage(0.0);
  private final MotionMagicVoltage motionMagicRequest = new MotionMagicVoltage(0.0);
  private final NeutralOut neutralRequest = new NeutralOut();

  private final StatusSignal<Angle> position;
  private final StatusSignal<AngularVelocity> velocity;
  private final StatusSignal<Voltage> appliedVolts;
  private final StatusSignal<Current> supplyCurrent;
  private final StatusSignal<Current> torqueCurrent;
  private final StatusSignal<Temperature> temperature;

  public TalonFXMotorIO(MotorConfig config) {
    this.config = config;
    motor = new TalonFX(config.canId(), config.canBus());

    TalonFXConfiguration talonConfig = new TalonFXConfiguration();

    talonConfig.MotorOutput.Inverted = config.inversion();
    talonConfig.MotorOutput.NeutralMode = config.neutralMode();

    talonConfig.CurrentLimits.StatorCurrentLimit =
        config.statorCurrentLimitAmps();
    talonConfig.CurrentLimits.StatorCurrentLimitEnable =
        config.statorCurrentLimitAmps() > 0.0;

    talonConfig.CurrentLimits.SupplyCurrentLimit =
        config.supplyCurrentLimitAmps();
    talonConfig.CurrentLimits.SupplyCurrentLimitEnable =
        config.supplyCurrentLimitAmps() > 0.0;

    talonConfig.OpenLoopRamps.DutyCycleOpenLoopRampPeriod =
        config.openLoopRampSeconds();
    talonConfig.OpenLoopRamps.VoltageOpenLoopRampPeriod =
        config.openLoopRampSeconds();
    talonConfig.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod =
        config.closedLoopRampSeconds();
    talonConfig.ClosedLoopRamps.VoltageClosedLoopRampPeriod =
        config.closedLoopRampSeconds();

    talonConfig.Slot0.kP = config.kP();
    talonConfig.Slot0.kI = config.kI();
    talonConfig.Slot0.kD = config.kD();
    talonConfig.Slot0.kS = config.kS();
    talonConfig.Slot0.kV = config.kV();
    talonConfig.Slot0.kA = config.kA();
    talonConfig.Slot0.kG = config.kG();

    if (config.minimumPosition() != null) {
      talonConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
      talonConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
          config.mechanismToMotorRotations(config.minimumPosition());
    }

    if (config.maximumPosition() != null) {
      talonConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
      talonConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
          config.mechanismToMotorRotations(config.maximumPosition());
    }

    if (config.motionMagicCruiseVelocity() != null) {
      talonConfig.MotionMagic.MotionMagicCruiseVelocity =
          config.mechanismToMotorRPS(config.motionMagicCruiseVelocity());

      if (config.motionMagicAcceleration() != null) {
        talonConfig.MotionMagic.MotionMagicAcceleration =
            config.mechanismToMotorRPS(config.motionMagicAcceleration());
      }

      if (config.motionMagicJerk() != null) {
        talonConfig.MotionMagic.MotionMagicJerk =
            config.mechanismToMotorRPS(config.motionMagicJerk());
      }
    }

    if (config.feedbackSource() != null) {
      talonConfig.Feedback.FeedbackSensorSource = config.feedbackSource();

      if (config.remoteSensorId() != null) {
        talonConfig.Feedback.FeedbackRemoteSensorID = config.remoteSensorId();
      }

      if (config.rotorToSensorRatio() != null) {
        talonConfig.Feedback.RotorToSensorRatio = config.rotorToSensorRatio();
      }
    }

    motor.getConfigurator().apply(talonConfig);

    position = motor.getPosition();
    velocity = motor.getVelocity();
    appliedVolts = motor.getMotorVoltage();
    supplyCurrent = motor.getSupplyCurrent();
    torqueCurrent = motor.getTorqueCurrent();
    temperature = motor.getDeviceTemp();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, position, velocity, appliedVolts, supplyCurrent, torqueCurrent);
    BaseStatusSignal.setUpdateFrequencyForAll(5.0, temperature);

    motor.optimizeBusUtilization();
  }

  @Override
  public void updateInputs(MotorInputs inputs) {
    BaseStatusSignal.refreshAll(
        position,
        velocity,
        appliedVolts,
        supplyCurrent,
        torqueCurrent,
        temperature);

    inputs.positionRotations =
        config.motorToMechanismRotations(position.getValueAsDouble());
    inputs.velocityRPS =
        config.motorToMechanismRPS(velocity.getValueAsDouble());
    inputs.appliedVolts = appliedVolts.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.torqueCurrentAmps = torqueCurrent.getValueAsDouble();
    inputs.temperatureCelsius = temperature.getValueAsDouble();
  }

  @Override
  public void setVoltage(double volts) {
    motor.setControl(voltageRequest.withOutput(volts));
  }

  @Override
  public void setDutyCycle(double dutyCycle) {
    motor.setControl(dutyCycleRequest.withOutput(dutyCycle));
  }

  @Override
  public void setVelocity(double mechanismRPS) {
    motor.setControl(
        velocityRequest.withVelocity(
            config.mechanismToMotorRPS(mechanismRPS)));
  }

  @Override
  public void setPosition(double mechanismRotations) {
    motor.setControl(
        positionRequest.withPosition(
            config.mechanismToMotorRotations(mechanismRotations)));
  }

  @Override
  public void setMotionMagicPosition(double mechanismRotations) {
    motor.setControl(
        motionMagicRequest.withPosition(
            config.mechanismToMotorRotations(mechanismRotations)));
  }

  @Override
  public void setNeutralMode(NeutralModeValue neutralMode) {
    TalonFXConfiguration talonConfig = new TalonFXConfiguration();
    talonConfig.MotorOutput.NeutralMode = neutralMode;
    motor.getConfigurator().apply(talonConfig);
  }

  @Override
  public void setCurrentPosition(double mechanismRotations) {
    motor.setPosition(
        config.mechanismToMotorRotations(mechanismRotations));
  }

  @Override
  public void setSoftLimitsEnabled(boolean forward, boolean reverse) {
    TalonFXConfiguration talonConfig = new TalonFXConfiguration();
    talonConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = forward;
    talonConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = reverse;
    motor.getConfigurator().apply(talonConfig);
  }

  @Override
  public void setHardLimitsEnabled(boolean forward, boolean reverse) {
    // Add hardware-limit behavior here if the motor or device supports it.
  }

  @Override
  public void stop() {
    motor.setControl(neutralRequest);
  }

  public TalonFX getMotor() {
    return motor;
  }
}