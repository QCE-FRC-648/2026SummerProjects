package frc.robot.subsystems;

import com.ctre.phoenix.motorcontrol.can.WPI_TalonSRX;
import edu.wpi.first.util.sendable.SendableRegistry;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class DriveSubsystem extends SubsystemBase {
    private final WPI_TalonSRX m_leftMotor = new WPI_TalonSRX(0);
    private final WPI_TalonSRX m_rightMotor = new WPI_TalonSRX(1);
    private final DifferentialDrive m_robotDrive;

    public DriveSubsystem() {
        m_rightMotor.setInverted(true);
        m_robotDrive = new DifferentialDrive(m_leftMotor::set, m_rightMotor::set);

        SendableRegistry.addChild(m_robotDrive, m_leftMotor);
        SendableRegistry.addChild(m_robotDrive, m_rightMotor);
    }

    /**
     * Drives the robot using tank drive controls.
     * @param leftSpeed Speed of left side (-1.0 to 1.0)
     * @param rightSpeed Speed of right side (-1.0 to 1.0)
     */
    public void tankDrive(double leftSpeed, double rightSpeed) {
        m_robotDrive.tankDrive(leftSpeed, rightSpeed);
    }
}