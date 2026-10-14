// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.OperatorConstants;
import frc.robot.Constants.FieldObjectLocations;
import frc.robot.commands.turret.AimTurretAtPoint;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import frc.robot.subsystems.turret.TurretSubsystem;
import frc.robot.subsystems.hood.HoodSubsystem;
import frc.robot.Constants.OperatorConstants;
import java.io.File;
import swervelib.SwerveInputStream;
import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.PowerDistribution;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a "declarative" paradigm, very
 * little robot logic should actually be handled in the {@link Robot} periodic methods (other than the scheduler calls).
 * Instead, the structure of the robot (including subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer
{

  // Replace with CommandPS4Controller or CommandJoystick if needed
  final         CommandXboxController driverXbox = new CommandXboxController(0);
  final         CommandXboxController operatorXbox = new CommandXboxController(OperatorConstants.OPERATOR_PORT);
  private final SendableChooser<Command> autoChooser;
  
  // The robot's subsystems and commands are defined here...
  private final SwerveSubsystem       drivebase  = new SwerveSubsystem(new File(Filesystem.getDeployDirectory(),
                                                                                "swerve/neo"));
  private final TurretSubsystem       turret     = new TurretSubsystem();
  private final HoodSubsystem         hood       = new HoodSubsystem();

  /**
   * Converts driver input into a field-relative ChassisSpeeds that is controlled by angular velocity.
   */
  SwerveInputStream driveAngularVelocity = SwerveInputStream.of(drivebase.getSwerveDrive(),
                                                                () -> driverXbox.getLeftY() * -1,
                                                                () -> driverXbox.getLeftX() * -1)
                                                            .withControllerRotationAxis(() -> driverXbox.getRightX()* -1)
                                                            .deadband(OperatorConstants.DEADBAND)
                                                            .cubeTranslationControllerAxis(true)
                                                            .cubeRotationControllerAxis(true)
                                                            .scaleTranslation(.8)
                                                            .allianceRelativeControl(true); // Changed to false by CSA JTS 2026-03-20 11:49
								

  /**
   * Clone's the angular velocity input stream and converts it to a fieldRelative input stream.
   */
  SwerveInputStream driveDirectAngle = driveAngularVelocity.copy().withControllerHeadingAxis(driverXbox::getRightX,
                                                                                             driverXbox::getRightY)
                                                           .headingWhile(true);

  /**
   * Clone's the angular velocity input stream and converts it to a robotRelative input stream.
   */
  SwerveInputStream driveRobotOriented = driveAngularVelocity.copy().robotRelative(true)
                                                             .allianceRelativeControl(false);

  SwerveInputStream driveAngularVelocityKeyboard = SwerveInputStream.of(drivebase.getSwerveDrive(),
                                                                        () -> -driverXbox.getLeftY(),
                                                                        () -> -driverXbox.getLeftX())
                                                                    .withControllerRotationAxis(() -> driverXbox.getRawAxis(
                                                                        2))
                                                                    .deadband(OperatorConstants.DEADBAND)
                                                                    .scaleTranslation(0.8)
                                                                    .allianceRelativeControl(true);
  // Derive the heading axis with math!
  SwerveInputStream driveDirectAngleKeyboard     = driveAngularVelocityKeyboard.copy()
                                                                               .withControllerHeadingAxis(() ->
                                                                                                              Math.sin(
                                                                                                                  driverXbox.getRawAxis(
                                                                                                                      2) *
                                                                                                                  Math.PI) *
                                                                                                              (Math.PI *
                                                                                                               2),
                                                                                                          () ->
                                                                                                              Math.cos(
                                                                                                                  driverXbox.getRawAxis(
                                                                                                                      2) *
                                                                                                                  Math.PI) *
                                                                                                              (Math.PI *
                                                                                                               2))
                                                                               .headingWhile(true)
                                                                               .translationHeadingOffset(true)
                                                                               .translationHeadingOffset(Rotation2d.fromDegrees(
                                                                                   0));

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer()
  {
    // Configure the trigger bindings
    configureBindings();
    DriverStation.silenceJoystickConnectionWarning(true);
    NamedCommands.registerCommand("test", Commands.print("I EXIST"));
    DriverStation.silenceJoystickConnectionWarning(true);
    autoChooser = AutoBuilder.buildAutoChooser("Pass The Line Auto");
    SmartDashboard.putData("Auto Mode", autoChooser);
    // Expose configurable manual turret rate on SmartDashboard
    SmartDashboard.putNumber("Turret/ManualMaxRateDegPerSec", frc.robot.Constants.Turret.kManualMaxRateDegPerSec);
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary predicate, or via the
   * named factories in {@link edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for
   * {@link CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller PS4}
   * controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight joysticks}.
   */
  private void configureBindings()
  {
    Command driveFieldOrientedDirectAngle      = drivebase.driveFieldOriented(driveDirectAngle);
    Command driveFieldOrientedAnglularVelocity = drivebase.driveFieldOriented(driveAngularVelocity);
    Command driveRobotOrientedAngularVelocity  = drivebase.driveFieldOriented(driveRobotOriented);
    Command driveSetpointGen = drivebase.driveWithSetpointGeneratorFieldRelative(
        driveDirectAngle);
    Command driveFieldOrientedDirectAngleKeyboard      = drivebase.driveFieldOriented(driveDirectAngleKeyboard);
    Command driveFieldOrientedAnglularVelocityKeyboard = drivebase.driveFieldOriented(driveAngularVelocityKeyboard);
    Command driveSetpointGenKeyboard = drivebase.driveWithSetpointGeneratorFieldRelative(
        driveDirectAngleKeyboard);

    if (RobotBase.isSimulation())
    {
      drivebase.setDefaultCommand(driveFieldOrientedDirectAngleKeyboard);
    } else
    {
      drivebase.setDefaultCommand(driveFieldOrientedAnglularVelocity);
    }

    if (Robot.isSimulation())
    {
      Pose2d target = new Pose2d(new Translation2d(1, 4),
                                 Rotation2d.fromDegrees(90));
      //drivebase.getSwerveDrive().field.getObject("targetPose").setPose(target);
      driveDirectAngleKeyboard.driveToPose(() -> target,
                                           new ProfiledPIDController(5,
                                                                     0,
                                                                     0,
                                                                     new Constraints(5, 2)),
                                           new ProfiledPIDController(5,
                                                                     0,
                                                                     0,
                                                                     new Constraints(Units.degreesToRadians(360),
                                                                                     Units.degreesToRadians(180))
                                           ));
      driverXbox.start().onTrue(new InstantCommand(drivebase::zeroGyroWithAlliance));
      driverXbox.a().onTrue(Commands.runOnce(() -> drivebase.resetOdometry(new Pose2d(3, 3, new Rotation2d()))));
      driverXbox.button(1).whileTrue(drivebase.sysIdDriveMotorCommand());
      driverXbox.button(2).whileTrue(Commands.runEnd(() -> driveDirectAngleKeyboard.driveToPoseEnabled(true),
                                                     () -> driveDirectAngleKeyboard.driveToPoseEnabled(false)));

//      driverXbox.b().whileTrue(
//          drivebase.driveToPose(
//              new Pose2d(new Translation2d(4, 4), Rotation2d.fromDegrees(0)))
//                              );

    }
    if (DriverStation.isTest())
    {
      drivebase.setDefaultCommand(driveFieldOrientedAnglularVelocity); // Overrides drive command above!

      driverXbox.x().whileTrue(Commands.runOnce(drivebase::lock, drivebase).repeatedly());
      driverXbox.y().whileTrue(drivebase.driveToDistanceCommand(1.0, 0.2));
      driverXbox.start().onTrue((Commands.runOnce(drivebase::zeroGyro)));
      driverXbox.back().whileTrue(drivebase.centerModulesCommand());
      driverXbox.leftBumper().onTrue(Commands.none());
      driverXbox.rightBumper().onTrue(Commands.none());
    } else
    {
      driverXbox.a().onTrue((Commands.runOnce(drivebase::zeroGyro)));
      driverXbox.x().onTrue(Commands.runOnce(drivebase::addFakeVisionReading));
      driverXbox.start().whileTrue(Commands.none());
      driverXbox.back().whileTrue(Commands.none());
      driverXbox.leftBumper().whileTrue(Commands.runOnce(drivebase::lock, drivebase).repeatedly());
      driverXbox.rightBumper().onTrue(Commands.none());
    }

    // Aim the turret at the alliance-specific hub while the right trigger is held, tracking the
    // target continuously as the robot moves.
    driverXbox.rightTrigger().whileTrue(new AimTurretAtPoint(turret, drivebase, () ->
        (DriverStation.getAlliance().isPresent()
         && DriverStation.getAlliance().get() == DriverStation.Alliance.Red)
        ? FieldObjectLocations.RED_HUB.pos
        : FieldObjectLocations.BLUE_HUB.pos));

  // Manual turret control: left stick X commands a turret angular rate. We apply deadband and cubic
    // shaping so small stick deflections produce fine control while large deflections spin faster.
  // Read the runtime-tunable manual max rate from SmartDashboard (fallback to constant if missing)
  double maxRateDegPerSec = SmartDashboard.getNumber("Turret/ManualMaxRateDegPerSec", frc.robot.Constants.Turret.kManualMaxRateDegPerSec);
    final double deadband = OperatorConstants.DEADBAND;
    // Track last time to integrate velocity into angle precisely
    final double[] lastTime = {Timer.getFPGATimestamp()};

    // small hold deadband size; inside this, snap to current angle to avoid slow drift
    final double holdDeadband = 0.03;
  Trigger manualTurretTrigger = new Trigger(() -> Math.abs(operatorXbox.getLeftX()) > deadband);
    manualTurretTrigger.whileTrue(
        Commands.run(() -> {
          double now = Timer.getFPGATimestamp();
          double dt = now - lastTime[0];
          if (dt <= 0) {
            dt = 0.02;
          }
          lastTime[0] = now;

          // Read axis and apply scaled cubic shaping for fine control near center
          double raw = operatorXbox.getLeftX();
          // If inside very small hold deadband, snap target to current angle to prevent slow movement
          if (Math.abs(raw) < holdDeadband) {
            turret.setTargetAngle(turret.getAngleDeg());
            return;
          }
          double sign = Math.signum(raw);
          double mag = Math.abs(raw);
          // normalize to 0..1 after deadband
          double norm = MathUtil.applyDeadband(mag, deadband);
          // cubic shaping
          double shaped = Math.pow(norm, 3);
          double cmd = sign * shaped;

          double rateDegPerSec = cmd * maxRateDegPerSec;
          double deltaDeg = rateDegPerSec * dt;
          turret.setTargetAngle(turret.getTargetAngleDeg() + deltaDeg);
        }, turret)
    );

    // Hood manual control: right stick Y up/down adjusts hood angle while held
    // Expose hood manual rate on SmartDashboard
    SmartDashboard.putNumber("Hood/ManualRateDegPerSec", frc.robot.Constants.Hood.kManualRateDegPerSec);
    final double[] lastTimeHood = {Timer.getFPGATimestamp()};
    Trigger manualHoodTrigger = new Trigger(() -> Math.abs(operatorXbox.getRightY()) > OperatorConstants.DEADBAND);
    manualHoodTrigger.whileTrue(Commands.run(() -> {
      double now = Timer.getFPGATimestamp();
      double dt = now - lastTimeHood[0];
      if (dt <= 0) dt = 0.02;
      lastTimeHood[0] = now;

      double raw = -operatorXbox.getRightY(); // up should be positive
      double mag = Math.abs(raw);
      double norm = MathUtil.applyDeadband(mag, OperatorConstants.DEADBAND);
      double shaped = Math.pow(norm, 3);
      double cmd = Math.signum(raw) * shaped;

      double maxHoodRate = SmartDashboard.getNumber("Hood/ManualRateDegPerSec", frc.robot.Constants.Hood.kManualRateDegPerSec);
      double deltaDeg = cmd * maxHoodRate * dt;
      double newTarget = hood.getTargetAngleDeg() + deltaDeg;
      // Clamp before setting; hood subsystem also clamps but guard here
      newTarget = Math.max(frc.robot.Constants.Hood.kMinAngleDeg, Math.min(frc.robot.Constants.Hood.kMaxAngleDeg, newTarget));
      hood.setTargetAngle(newTarget);
    }, hood));

  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
  // This creates a sequence that HOMES first, then runs the PathPlanner Auto
    return new SequentialCommandGroup(
    //get homing sequence
      autoChooser.getSelected()
    );
  }

  public void setMotorBrake(boolean brake)
  {
    drivebase.setMotorBrake(brake);
  }
}
