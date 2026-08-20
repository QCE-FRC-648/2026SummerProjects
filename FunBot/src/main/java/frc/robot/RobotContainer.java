package frc.robot;

import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.PneumaticSubsystem;

public class RobotContainer {
    // 1. Instantiate Subsystems
    private final DriveSubsystem m_driveSubsystem = new DriveSubsystem();
    private final PneumaticSubsystem m_pneumaticSubsystem = new PneumaticSubsystem();

    // 2. Instantiate Controllers
    private final XboxController m_driverController = new XboxController(0);

    public RobotContainer() {
        configureButtonBindings();

        // 3. Set Default Drive Command
        // RunCommand loops continuously. We pass joystick values into tankDrive.
        m_driveSubsystem.setDefaultCommand(
            new RunCommand(
                () -> m_driveSubsystem.tankDrive(
                    -m_driverController.getLeftY(), 
                    -m_driverController.getRightY()
                ),
                m_driveSubsystem
            )
        );
    }

    private void configureButtonBindings() {
        // 4. Create right trigger condition (axis > 0.5)
        new Trigger(() -> m_driverController.getRightTriggerAxis() > 0.5)
            // While trigger is held, set solenoid true. When released, set false.
            .whileTrue(new InstantCommand(() -> m_pneumaticSubsystem.setSolenoid(true), m_pneumaticSubsystem))
            .onFalse(new InstantCommand(() -> m_pneumaticSubsystem.setSolenoid(false), m_pneumaticSubsystem));
    }
}