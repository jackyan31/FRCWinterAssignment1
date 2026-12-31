package frc.robot.subsystems.intake;

import static frc.robot.subsystems.intake.IntakeConstants.*;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.devices.halleffect.HallEffect;
import frc.robot.devices.halleffect.HallEffectConfig;
import frc.robot.devices.motor.Motor;
import frc.robot.devices.motor.MotorConfig;
import frc.robot.subsystems.SubsystemBase;
import frc.robot.subsystems.arm.Arm;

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
            "Elevator/HallEffect",
            new HallEffectConfig(HALL_EFFECT_CHANNEL)
                    .withInverted(HALL_INVERTED)
                    .withDebounce(HALL_DEBOUNCE_s, HALL_DEBOUNCE_TYPE));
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
                intakeMotor_2.setVelocity(0);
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
        // TODO: do the 2d stuff
        
        Logger.recordOutput(scope() + "/IntakeSensor", intakeSensor.get());
        Logger.recordOutput(scope() + "/IntakeMotorVoltage", intakeMotor_2.getVoltage());
        Logger.recordOutput(scope() + "/IntakeMotorVelocity", intakeMotor_2.getVelocity());
    }
}
 