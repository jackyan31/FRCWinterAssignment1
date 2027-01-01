package frc.robot.subsystems.intake;

import static frc.robot.subsystems.intake.IntakeConstants.*;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.devices.halleffect.HallEffect;
import frc.robot.devices.halleffect.HallEffectConfig;
import frc.robot.devices.motor.Motor;
import frc.robot.devices.motor.MotorConfig;
import frc.robot.subsystems.SubsystemBase;

public class Intake extends SubsystemBase<Intake.Command>{
    
    public enum Command {
        INTAKING,
        HOLDING,
        RELEASING,
        IDLE,
    }

    private static Intake instance;
    private final Motor intakeMotor_2;
    private final MotorConfig intakeMotorConfig;

    private final HallEffect intakeSensor;

    private final Intake2d intake2d;

    public static Intake getInstance() {
        if (instance == null) {
            instance = new Intake();
            System.out.println("Intake initialized.");
        }
        return instance;
    }

    private Intake() {
        super("Intake");
        this.intakeMotorConfig = new MotorConfig(MOTOR_ID)
            .withCanbus(CANBUS)
            .withFollower(FOLLOWER_ID, FOLLOWER_ALIGNMENT)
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

        this.intakeMotor_2 = new Motor("IntakeMotorPai", scope(), intakeMotorConfig);

        setCommand(Command.IDLE);
        
        this.intakeSensor = new HallEffect(
            scope() + "/HallEffect",
            new HallEffectConfig(HALL_EFFECT_CHANNEL)
                    .withInverted(HALL_INVERTED)
                    .withDebounce(HALL_DEBOUNCE_s, HALL_DEBOUNCE_TYPE));

        this.intake2d = new Intake2d(scope() + "/Intake2d",
                new Color8Bit(MEASURED_COLOR_RED, MEASURED_COLOR_GREEN, MEASURED_COLOR_BLUE));
    }

    @Override
    public void inputPeriodic() {
        intakeSensor.readInputs();
        intakeMotor_2.readInputs();
    }

    @Override
    public void handle() {
        switch(getCommand()) {
            case INTAKING:
                intakeMotor_2.setVoltage(INTAKE_VOLTS);
                boolean holding = intakeSensor.get();
                if (holding) {
                    setCommand(Command.HOLDING);
                }
                break;

            case HOLDING:
                intakeMotor_2.stop();
                break;

            case RELEASING:
                intakeMotor_2.setVoltage(RELEASING_VOLTS);
                break;

            case IDLE:
                intakeMotor_2.setVoltage(IDLE_VOLTS);
                break;
        }    
    }

    @Override
    public void outputPeriodic() {
        // Roller angle in degrees comes from the leader motor's position (measurement unit is rotations).
        double rollerAngle_deg = intakeMotor_2.getPosition() * 360.0;
        intake2d.setRollerAngle(rollerAngle_deg);
        intake2d.periodic();

        Logger.recordOutput(scope() + "/IntakeSensor", intakeSensor.get());
        Logger.recordOutput(scope() + "/IntakeMotorVoltage", intakeMotor_2.getVoltage());
        Logger.recordOutput(scope() + "/IntakeMotorVelocity", intakeMotor_2.getVelocity());
    }

    public void intake() {
        if (!hasGamePiece()) {
            setCommand(Command.INTAKING);
        } else {
            setCommand(Command.HOLDING);
        }
    }

    public void release() {
        setCommand(Command.RELEASING);
    }

    public void idle() {
        setCommand(Command.IDLE);
    }

    public boolean hasGamePiece() {
        return intakeSensor.get();
    }
}