package frc.robot.subsystems.hang;

import static frc.robot.subsystems.hang.HangConstants.*;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color8Bit;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

/** A Mechanism2d visualization of a single rotating hang arm. Angles are in degrees. */
public class Hang2d {
    private final String name;
    private final LoggedMechanism2d mechanism;
    private final LoggedMechanismLigament2d hang;

    public Hang2d(String name, Color8Bit color) {
        this(name, VISUAL_LENGTH_m, color);
    }

    public Hang2d(String name, double lengthMeters, Color8Bit color) {
        this.name = name;
        mechanism = new LoggedMechanism2d(VISUAL_CANVAS_WIDTH_m, VISUAL_CANVAS_HEIGHT_m);
        LoggedMechanismRoot2d root = mechanism.getRoot("Hang Pivot", VISUAL_PIVOT_X_m, VISUAL_PIVOT_Y_m);
        hang = root.append(new LoggedMechanismLigament2d(
                "Hang", lengthMeters, STOW_ANGLE_deg, VISUAL_LIGAMENT_THICKNESS_px, color));
    }

    public void setAngle(double angleDegrees) {
        hang.setAngle(angleDegrees);
    }

    public void periodic() {
        SmartDashboard.putData(name, mechanism);
        Logger.recordOutput(name, mechanism);
    }
}