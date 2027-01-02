package frc.robot;

import frc.robot.application.superstructure.SS;
import frc.robot.application.superstructure.SS.Flag;
import frc.robot.devices.controller.OI;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmControls;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.PathingMode;
import frc.robot.subsystems.drive.PathingOverride;
import frc.robot.subsystems.drive.SwerveInput;
import frc.robot.util.Controls;
import frc.robot.util.Util;


public class ControlScheme extends Controls{
    private static final double ROTATION_INPUT_SCALE = 0.5;
    private static final double ARM_MANUAL_THRESHOLD = 0.8;
    private static final int GYRO_ZERO_POV_deg = 270; // Arrow Pad left
    private static final double TRACKING_TRIGGER_THRESHOLD = 0.5;

    private final SS ss;
    private final Drive drive;
    private final Arm arm;
    private final ArmControls armControls;

    public ControlScheme(SS ss, Drive drive) {
        super();
        this.ss = ss;
        this.drive = drive;
        this.arm = Arm.getInstance();
        this.armControls = new ArmControls(arm);
    }

    public void init() {
        drive.setCommand(PathingMode.FIELD_RELATIVE);
        drive.setOverride(PathingOverride.NONE);
        System.out.println("Controls initialized");
    }

    public void update() {
        double x_ = OI.deadband(-OI.DR.getLeftY());
        double y_ = OI.deadband(-OI.DR.getLeftX());
        double w_ = ROTATION_INPUT_SCALE * -Util.sqInput(OI.deadband(OI.DR.getRightX()));
        double throttle = Util.sqInput(
                1.0 - OI.deadband(Math.max(OI.DR.getLeftTriggerAxis(), OI.DR.getRightTriggerAxis())));

        if (OI.DR.getPOV() == GYRO_ZERO_POV_deg) {
            drive.zeroGyro();
        }
        drive.setInput(new SwerveInput(x_, y_, w_, throttle));

        if (OI.DR.getRightTriggerAxis() > TRACKING_TRIGGER_THRESHOLD) {
            drive.setOverride(PathingOverride.TRACKING);
        } else {
            drive.setOverride(PathingOverride.NONE);
        }

        boolean armManual = OI.DR.getRightTriggerAxis() > ARM_MANUAL_THRESHOLD
                || OI.DR.getLeftTriggerAxis() > ARM_MANUAL_THRESHOLD;
        ss.set(Flag.ARM_MANUAL, armManual);
        if (armManual) {
            armControls.update();
        }

        ss.set(Flag.HOME, OI.DR.getBackButton());

        ss.set(Flag.HANG, OI.DR.getStartButton());

        ss.set(Flag.INTAKE, OI.DR.getRightBumperButton());
        ss.set(Flag.RELEASE, OI.DR.getLeftBumperButton());

        ss.set(Flag.SCORE_L1, OI.DR.getAButton());
        ss.set(Flag.SCORE_L2, OI.DR.getBButton());
        ss.set(Flag.SCORE_L3, OI.DR.getXButton());
        ss.set(Flag.SCORE_L4, OI.DR.getYButton());

        ss.set(Flag.MANUAL_UP, OI.DR.getPOV() == 0);
        ss.set(Flag.MANUAL_DOWN, OI.DR.getPOV() == 180);
        
    }
}
