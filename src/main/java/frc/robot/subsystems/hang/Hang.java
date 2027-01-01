package frc.robot.subsystems.hang;

import static frc.robot.subsystems.hang.HangConstants.*;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.devices.motor.Motor;
import frc.robot.devices.motor.MotorConfig;
import frc.robot.subsystems.SubsystemBase;

public class Hang extends SubsystemBase<Hang.Command>{

    public enum Command {
        DISABLED,
        IDLE,
        GO_TO_ANGLE,
        MANUAL
    }

    private enum TravelSubstate {
        MOVING,
        HOLDING
    }

    private static Hang instance;
    private final Motor hangingMotor;
    private final MotorConfig hangingMotorConfig;

    private double targetAngle_deg = STOW_ANGLE_deg;
    private double targetVolts = IDLE_VOLTS;

    private final Hang2d measured2d = new Hang2d(scope() + "/Measured2d",
            new Color8Bit(MEASURED_COLOR_RED, MEASURED_COLOR_GREEN, MEASURED_COLOR_BLUE));
    private final Hang2d setpoint2d = new Hang2d(scope() + "/Setpoint2d",
            new Color8Bit(SETPOINT_COLOR_RED, SETPOINT_COLOR_GREEN, SETPOINT_COLOR_BLUE));

    public static Hang getInstance() {
        if (instance == null) {
            instance = new Hang();
            System.out.println("Hang initialized.");
        }
        return instance;
    }

    public Hang() {
        super("Hang");
        this.hangingMotorConfig = new MotorConfig(MOTOR_ID)
            .withCanbus(CANBUS)
            .withInverted(INVERTED)
            .withBrake(BRAKE)
            .withSupplyCurrentLimit(SUPPLY_CURRENT_LIMIT_A)
            .withFoc(FOC_ENABLED)
            .withSensorToMechanismRatio(SENSOR_TO_MECHANISM_RATIO)

            .withPIDGains(kP, kI, kD, GRAVITY_TYPE)
            .withFFGains(kS, kV, kA, kG)
            .withMotionMagic(MM_CRUISE_VELOCITY_degps, MM_ACCELERATION_degps2, MM_JERK_degps3)
            .withSim(SIM_MOTOR, SIM_GEARING, SIM_MOI_kgm2)
            .withMeasurementUnit(MEASUREMENT_UNIT);

        this.hangingMotor = new Motor("HangMotor", scope(), hangingMotorConfig);

        setCommand(Command.IDLE);
    }

    @Override
    public void inputPeriodic() {
        hangingMotor.readInputs();
    }

    @Override
    public void handle() {
        switch(getCommand()) {
            case DISABLED:
                hangingMotor.stop();
                break;

            case IDLE:
                hangingMotor.setVoltage(IDLE_VOLTS);
                break;

            case GO_TO_ANGLE:
                if (firstLoop()) {
                    setSubstate(TravelSubstate.MOVING);
                }
                switch((TravelSubstate)getSubstate()) {
                    case MOVING:
                        if (atTargetAngle(ANGLE_TOLERANCE_deg)) {
                            setSubstate(TravelSubstate.HOLDING);
                        }
                        hangingMotor.setMotionMagic(targetAngle_deg);
                        break;
                    case HOLDING:
                        if (!atTargetAngle(ANGLE_TOLERANCE_deg)) {
                            setSubstate(TravelSubstate.MOVING);
                        }
                        hangingMotor.setMotionMagic(targetAngle_deg);
                        break;
                }
                break;

            case MANUAL:
                hangingMotor.setVoltage(targetVolts);
                break;
        }
    }

    @Override
    public void outputPeriodic() {
        measured2d.setAngle(getCurrentAngle());
        setpoint2d.setAngle(targetAngle_deg);
        measured2d.periodic();
        setpoint2d.periodic();

        Logger.recordOutput(scope() + "/Angle_deg", getCurrentAngle());
        Logger.recordOutput(scope() + "/TargetAngle_deg", targetAngle_deg);
    }

    public boolean atTargetAngle(double tol) {
        return Math.abs(getCurrentAngle() - targetAngle_deg) < tol;
    }

    public double getCurrentAngle() {
        return hangingMotor.getPosition();
    }

    public void setTargetAngle(double angle_deg) {
        this.targetAngle_deg = angle_deg;
    }

    public void setTargetVolts(double volts) {
        this.targetVolts = volts;
    }

    public void goToVoltsManual(double volts) {
        setTargetVolts(volts);
        setCommand(Command.MANUAL);
    }

    public void goToAngle(double angle_deg) {
        setTargetAngle(angle_deg);
        setCommand(Command.GO_TO_ANGLE);
    }
}
