package frc.robot.subsystems.intake;

import com.ctre.phoenix6.signals.MotorAlignmentValue;

import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.devices.motor.MotorConfig.GravityType;
import frc.robot.devices.motor.MotorConfig.MeasurementUnit;

public final class IntakeConstants {
    private IntakeConstants() {}

    public static final int MOTOR_ID = 0;
    public static final int FOLLOWER_ID = 1;
    public static final MotorAlignmentValue FOLLOWER_ALIGNMENT = MotorAlignmentValue.Opposed;
    public static final String CANBUS = "rio";

    public static final int HALL_EFFECT_CHANNEL = 3;
    public static final boolean HALL_INVERTED = true;
    public static final double HALL_DEBOUNCE_s = 0.03;
    public static final DebounceType HALL_DEBOUNCE_TYPE = DebounceType.kBoth;

    public static final boolean INVERTED = true;
    public static final boolean BRAKE = true;
    public static final double SUPPLY_CURRENT_LIMIT_A = 40.0;
    public static final boolean FOC_ENABLED = true;
    public static final double SIM_GEARING = 60.0;
    public static final double SENSOR_TO_MECHANISM_RATIO = SIM_GEARING;
    public static final MeasurementUnit MEASUREMENT_UNIT = MeasurementUnit.ROTATIONS;

    // Phoenix PID/feedforward gains use mechanism rotations and rotations per second.
    // Intake runs open-loop at constant speed (no position control), so all gains are zeroed out.
    public static final double kS = 0.0;
    public static final double kV = 0.0;
    public static final double kA = 0.0;
    public static final double kG = 0.0;
    public static final double kP = 0.0;
    public static final double kI = 0.0;
    public static final double kD = 0.0;
    public static final GravityType GRAVITY_TYPE = GravityType.NONE;

    // Motion Magic profiling is not used by the intake; the rollers run at open-loop speed.
    public static final double MM_CRUISE_VELOCITY_degps = 0.0;
    public static final double MM_ACCELERATION_degps2 = 0.0;
    public static final double MM_JERK_degps3 = 0.0;

    public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX60Foc(2);
    public static final double SIM_MOI_kgm2 = 0.08;

    public static final double IDLE_VOLTS = 0.0;
    public static final double INTAKE_VOLTS = 12.0;
    public static final double RELEASING_VOLTS = -12.0;

    public static final double VISUAL_LENGTH_m = 1.0;
    public static final double VISUAL_CANVAS_WIDTH_m = 4.0;
    public static final double VISUAL_CANVAS_HEIGHT_m = 4.0;
    public static final double VISUAL_PIVOT_X_m = 2.0;
    public static final double VISUAL_PIVOT_Y_m = 2.0;
    public static final double VISUAL_LIGAMENT_THICKNESS_px = 10.0;
    public static final int MEASURED_COLOR_RED = 200;
    public static final int MEASURED_COLOR_GREEN = 0;
    public static final int MEASURED_COLOR_BLUE = 0;
    public static final int SETPOINT_COLOR_RED = 100;
    public static final int SETPOINT_COLOR_GREEN = 100;
    public static final int SETPOINT_COLOR_BLUE = 100;
}