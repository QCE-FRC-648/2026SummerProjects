// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.turret;

import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import frc.robot.subsystems.turret.TurretSubsystem;

/**
 * Continuously points the turret at a fixed field-relative point (e.g. the speaker/goal) while
 * the robot drives around. The turret angle is computed each cycle from the robot's current pose
 * (supplied by the drivebase's odometry/vision-fused pose estimate) so it will keep tracking the
 * target as the robot translates and rotates.
 *
 * <p>The commanded turret angle is field angle-to-target minus the robot's heading, converted
 * into the turret's own coordinate frame (0 degrees = robot-forward). The command never finishes
 * on its own; bind it as a default command or cancel it externally.
 */
public class AimTurretAtPoint extends Command
{

  private final TurretSubsystem       turret;
  private final SwerveSubsystem       drivebase;
  private final Supplier<Translation2d> targetSupplier;

  /**
   * @param turret         the turret subsystem to control.
   * @param drivebase      the drivebase, used to read the current robot pose.
   * @param fieldTarget    the fixed field position to aim at (meters, field coordinate frame).
   */
  public AimTurretAtPoint(TurretSubsystem turret, SwerveSubsystem drivebase, Translation2d fieldTarget)
  {
    this(turret, drivebase, () -> fieldTarget);
  }

  /**
   * @param turret         the turret subsystem to control.
   * @param drivebase      the drivebase, used to read the current robot pose.
   * @param targetSupplier supplies the field position to aim at; evaluated every cycle so callers
   *                       can swap targets (e.g. alliance-relative goal) without re-scheduling.
   */
  public AimTurretAtPoint(TurretSubsystem turret, SwerveSubsystem drivebase, Supplier<Translation2d> targetSupplier)
  {
    this.turret = turret;
    this.drivebase = drivebase;
    this.targetSupplier = targetSupplier;
    addRequirements(turret);
  }

  @Override
  public void execute()
  {
    Pose2d robotPose = drivebase.getPose();
    Translation2d target = targetSupplier.get();

    Translation2d delta = target.minus(robotPose.getTranslation());
    Rotation2d fieldAngleToTarget = new Rotation2d(delta.getX(), delta.getY());

    // Convert the field-relative angle to the target into the turret's own frame by subtracting
    // the robot's current heading.
    Rotation2d turretAngle = fieldAngleToTarget.minus(robotPose.getRotation());

    turret.setTargetAngle(turretAngle.getDegrees());
  }

  @Override
  public boolean isFinished()
  {
    // Runs continuously; the caller decides when to cancel/replace this command.
    return false;
  }

  @Override
  public void end(boolean interrupted)
  {
    // Leave the turret holding its last commanded angle; nothing to stop explicitly since
    // TurretSubsystem's periodic() handles motor output based on setTargetAngle().
  }
}
