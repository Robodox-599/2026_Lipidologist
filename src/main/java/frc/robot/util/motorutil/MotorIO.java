package frc.robot.util.motorutil;

import com.ctre.phoenix6.signals.NeutralModeValue;

public interface MotorIO {
  void updateInputs(MotorInputs inputs);

  void setVoltage(double volts);

  void setDutyCycle(double dutyCycle);

  void setVelocity(double mechanismRPS);

  void setPosition(double mechanismRotations);

  void setMotionMagicPosition(double mechanismRotations);

  void setNeutralMode(NeutralModeValue neutralMode);

  void setCurrentPosition(double mechanismRotations);

  void setSoftLimitsEnabled(boolean forward, boolean reverse);

  void setHardLimitsEnabled(boolean forward, boolean reverse);

  void stop();
}
