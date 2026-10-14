// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.hood;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CanConstants;
import frc.robot.Constants.Hood;

/** Simple hood subsystem with encoder-based position control and soft limits. */
public class HoodSubsystem extends SubsystemBase {
  private final SparkMax motor;
  private final RelativeEncoder encoder;
  private final PIDController pid;

  private double targetAngleDeg = 0.0;

  public HoodSubsystem() {
    motor = new SparkMax(CanConstants.LauncherHoodMotorCanID, MotorType.kBrushless);
    encoder = motor.getEncoder();

    SparkMaxConfig config = new SparkMaxConfig();
    config.idleMode(IdleMode.kBrake).smartCurrentLimit(Hood.kCurrentLimitAmps);
    // Assuming encoder gives motor rotations; convert to hood degrees if you have gearing.
    config.encoder.positionConversionFactor(Hood.kDegreesPerMotorRotation);

  motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    pid = new PIDController(Hood.kP, Hood.kI, Hood.kD);
    pid.setTolerance(Hood.kToleranceDeg);

    // Initialize dashboard
    SmartDashboard.putNumber("Hood/TargetDeg", targetAngleDeg);
  }

  public double getAngleDeg() {
    return encoder.getPosition();
  }

  public void setTargetAngle(double angleDeg) {
    targetAngleDeg = clamp(angleDeg);
    SmartDashboard.putNumber("Hood/TargetDeg", targetAngleDeg);
  }

  public double getTargetAngleDeg() {
    return targetAngleDeg;
  }

  private double clamp(double a) {
    return Math.max(Hood.kMinAngleDeg, Math.min(Hood.kMaxAngleDeg, a));
  }

  public boolean atTarget() {
    return pid.atSetpoint();
  }

  @Override
  public void periodic() {
    double output = pid.calculate(getAngleDeg(), targetAngleDeg);
    // If we're outside soft limits, don't move
    double pos = getAngleDeg();
    if (pos <= Hood.kMinAngleDeg && output < 0) {
      motor.set(0);
      return;
    }
    if (pos >= Hood.kMaxAngleDeg && output > 0) {
      motor.set(0);
      return;
    }
    motor.set(Math.max(-1.0, Math.min(1.0, output)));

    SmartDashboard.putNumber("Hood/AngleDeg", pos);
    SmartDashboard.putBoolean("Hood/AtTarget", atTarget());
  }
}
