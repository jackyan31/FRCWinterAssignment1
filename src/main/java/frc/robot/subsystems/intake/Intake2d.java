package frc.robot.subsystems.intake;

import static frc.robot.subsystems.intake.IntakeConstants.*;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color8Bit;

/** A Mechanism2d visualization of the intake rollers. */
public class Intake2d {
    private final String name;
    private final LoggedMechanism2d mechanism;
    private final LoggedMechanismLigament2d rollerTop;
    private final LoggedMechanismLigament2d rollerBottom;

    public Intake2d(String name, Color8Bit color) {
        this.name = name;
        mechanism = new LoggedMechanism2d(VISUAL_CANVAS_WIDTH_m, VISUAL_CANVAS_HEIGHT_m);
        LoggedMechanismRoot2d root = mechanism.getRoot("Intake Pivot", VISUAL_PIVOT_X_m, VISUAL_PIVOT_Y_m);
        
        // Top roller - points upward initially
        rollerTop = root.append(new LoggedMechanismLigament2d(
                "Top Roller", VISUAL_LENGTH_m / 2, 90, VISUAL_LIGAMENT_THICKNESS_px, color));
        
        // Bottom roller - points downward initially (opposite direction)
        rollerBottom = root.append(new LoggedMechanismLigament2d(
                "Bottom Roller", VISUAL_LENGTH_m / 2, -90, VISUAL_LIGAMENT_THICKNESS_px, color));
    }

    public void setRollerAngle(double angleDegrees) {
        // Both rollers spin in opposite directions
        rollerTop.setAngle(angleDegrees);
        rollerBottom.setAngle(-angleDegrees);
    }

    public void periodic() {
        SmartDashboard.putData(name, mechanism);
        Logger.recordOutput(name, mechanism);
    }
}
