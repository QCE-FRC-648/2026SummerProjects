// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.turret;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CanConstants;
import frc.robot.Constants.Turret;

/**
 * Subsystem that controls a rotating turret driven by a single Neo/Spark Max motor through a
 * fixed gear reduction. Position is tracked using the motor's built-in relative encoder, so the
 * turret should be homed to a known angle (typically 0 degrees / robot-forward) at startup.
 */
public class TurretSubsystem extends SubsystemBase
{

  private final SparkMax          rotationMotor;
  private final RelativeEncoder   encoder;
  private final PIDController     pidController;

  private double targetAngleDeg = 0.0;

  public TurretSubsystem()
  {
    rotationMotor = new SparkMax(CanConstants.TurretRotationMotorCanID, MotorType.kBrushless);
    encoder = rotationMotor.getEncoder();

    SparkMaxConfig config = new SparkMaxConfig();
    config.idleMode(IdleMode.kBrake)
          .smartCurrentLimit(Turret.kCurrentLimitAmps);
    // Convert motor rotations <-> turret degrees so encoder.getPosition()/getVelocity() read out
    // directly in turret degrees / degrees-per-second.
    config.encoder
          .positionConversionFactor(360.0 / Turret.kGearRatio)
          .velocityConversionFactor(360.0 / Turret.kGearRatio / 60.0);

    rotationMotor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    pidController = new PIDController(Turret.kP, Turret.kI, Turret.kD);
    pidController.setTolerance(Turret.kToleranceDeg);

    // Assume the turret starts homed to 0 degrees (robot-forward).
    encoder.setPosition(0.0);
  }

  /** @return the current turret angle in degrees, relative to robot-forward. */
  public double getAngleDeg()
  {
    return encoder.getPosition();
  }

  /** @return the current turret angular velocity in degrees per second. */
  public double getVelocityDegPerSec()
  {
    return encoder.getVelocity();
  }

  /**
   * Sets the desired turret angle, clamped to the configured soft limits.
   *
   * @param angleDeg desired angle in degrees, relative to robot-forward.
   */
  public void setTargetAngle(double angleDeg)
  {
    targetAngleDeg = clampAngle(angleDeg);
  }

  /** @return the current commanded target angle in degrees. */
  public double getTargetAngleDeg()
  {
    return targetAngleDeg;
  }

  /** @return true if the turret is within tolerance of its target angle. */
  public boolean atTarget()
  {
    return pidController.atSetpoint();
  }

  private double clampAngle(double angleDeg)
  {
    return Math.max(Turret.kMinAngleDeg, Math.min(Turret.kMaxAngleDeg, angleDeg));
  }

  /** Resets the encoder so the current physical position is considered 0 degrees. */
  public void resetHome()
  {
    encoder.setPosition(0.0);
    targetAngleDeg = 0.0;
  }

  /**
   * Creates a command that rotates the turret to the given angle and holds it there while the
   * command is running.
   */
  public Command goToAngleCommand(double angleDeg)
  {
    return run(() -> setTargetAngle(angleDeg)).withName("Turret.GoToAngle");
  }

  @Override
  public void periodic()
  {
    double currentAngle = getAngleDeg();
    double output = pidController.calculate(currentAngle, targetAngleDeg);

    // Clamp output to the max configured turret speed as a fraction of motor effort.
    double maxOutput = 1.0;
    output = Math.max(-maxOutput, Math.min(maxOutput, output));

    rotationMotor.set(output);

    SmartDashboard.putNumber("Turret/AngleDeg", currentAngle);
    SmartDashboard.putNumber("Turret/TargetDeg", targetAngleDeg);
    SmartDashboard.putNumber("Turret/VelocityDegPerSec", getVelocityDegPerSec());
    SmartDashboard.putBoolean("Turret/AtTarget", atTarget());
  }
}
