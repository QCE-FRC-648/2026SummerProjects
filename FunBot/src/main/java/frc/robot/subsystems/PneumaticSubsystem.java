package frc.robot.subsystems;

import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj.Solenoid;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class PneumaticSubsystem extends SubsystemBase {
    private final Solenoid m_motorSolenoid = new Solenoid(PneumaticsModuleType.CTREPCM, 0);

    public PneumaticSubsystem() {
        // Solenoid initializes to false automatically
    }

    /**
     * Sets the state of the booster solenoid.
     * @param state true to extend/activate, false to retract/deactivate
     */
    public void setSolenoid(boolean state) {
        m_motorSolenoid.set(state);
    }
}