package frc.robot.application.superstructure;

import frc.robot.subsystems.SubsystemBase;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.Elevator.Level;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.hang.Hang;
import frc.robot.subsystems.hang.HangConstants;

import java.util.EnumSet;

import org.littletonrobotics.junction.Logger;

public class SS extends SubsystemBase<SS.Command> {

    public enum Flag {
        HOME,
        HANG,
        INTAKE,
        RELEASE,
        SCORE_L1,
        SCORE_L2,
        SCORE_L3,
        SCORE_L4,
        MANUAL_UP,
        MANUAL_DOWN,

        //temporary
        SCORE_LOW,
        SCORE_HIGH,
    }

    public enum Command {
        IDLE,
        HOMING,
        STOWING,
        SCORING,
        INTAKING,
        HANGING,
        MANUAL
    }

    private enum Scoring {
        RAISING,
        SETTLING,
        READY,
        RELEASING
    }

    private enum Intaking {
        POSITIONING,
        ACQUIRING,
        HOLDING
    }

    private enum Hanging {
        LATCHING,
        PULLING,
        HOLDING
    }

    private static final double MANUAL_VOLTS = 2.0;
    private static final double SETTLE_TIME_s = 0.2;
    private static final double INTAKE_HEIGHT_m = ElevatorConstants.MIN_HEIGHT_m;

    private static SS instance;

    private final EnumSet<Flag> flags = EnumSet.noneOf(Flag.class);

    private final Elevator elevator;
    private final Drive drive;
    private final Intake intake;
    private final Hang hang;

    private double scoreTarget_m = ElevatorConstants.MIN_HEIGHT_m;

    public static SS getInstance() {
        if (instance == null) {
            instance = new SS();
        }
        return instance;
    }

    private SS() {
        super("Superstructure");
        intake = Intake.getInstance();
        hang = Hang.getInstance();
        elevator = Elevator.getInstance();
        drive = Drive.getInstance();
        setCommand(Command.IDLE);
    }


    public void enable(Flag flag) {
        flags.add(flag);
    }

    public void disable(Flag flag) {
        flags.remove(flag);
    }

    public void set(Flag flag, boolean active) {
        if (active) {
            flags.add(flag);
        } else {
            flags.remove(flag);
        }
    }

    public void toggle(Flag flag) {
        set(flag, !has(flag));
    }

    public boolean has(Flag flag) {
        return flags.contains(flag);
    }

    @Override
    public void inputPeriodic() {
        
    }

    @Override
    public void handle() {
        if (has(Flag.HOME)) {
            setCommand(Command.HOMING);
        } 
        
        
        else if (has(Flag.MANUAL_UP) || has(Flag.MANUAL_DOWN)) {
            setCommand(Command.MANUAL);
        } 

        else if (has(Flag.HANG)) {
            setCommand(Command.HANGING);
        }

else if (has(Flag.INTAKE)) {
            setCommand(Command.INTAKING);
        }
        
        else if (has(Flag.SCORE_HIGH) || has(Flag.SCORE_L4)) {
            setScoreLevel(Level.L4);
        } 
        
        else if (has(Flag.SCORE_L3)) {
            setScoreLevel(Level.L3);
        } 

        else if (has(Flag.SCORE_L2)) {
            setScoreLevel(Level.L2);
        } 
        
        else if (has(Flag.SCORE_LOW) || has(Flag.SCORE_L1)) {
            setScoreLevel(Level.L1);
        } 
        
        else {
            setCommand(Command.STOWING);
        }

        switch (getCommand()) {
            case HOMING:
                intake.idle();

                if (firstLoop()) {
                    elevator.home();
                }

                break;
            case MANUAL:
                intake.idle();
                elevator.manual(has(Flag.MANUAL_UP) ? MANUAL_VOLTS : -MANUAL_VOLTS);
                break;

            case SCORING:
                handleScoring();
                break;

            case INTAKING:
                handleIntaking();
                break;
            
            case HANGING:
                handleHanging();
                break;

            case STOWING:
                intake.idle();
                elevator.trackToHeight(ElevatorConstants.MIN_HEIGHT_m);
                break;

            case IDLE:
                elevator.idle();
                intake.idle();
                break;
        }
    }

    private void handleScoring() {
        if (firstLoop()) {
            setSubstate(Scoring.RAISING);
        }

        if (!finishedHoming()) {
            intake.idle();
            return;
        }

        elevator.trackToHeight(scoreTarget_m);

        switch ((Scoring) getSubstate()) {
            case RAISING:
                intake.idle();
                if (elevator.atTarget(ElevatorConstants.TOLERANCE_m)) {
                    setSubstate(Scoring.SETTLING);   
                }
                break;

            case SETTLING:
                intake.idle();
                if (!elevator.atTarget(ElevatorConstants.TOLERANCE_m)) {
                    setSubstate(Scoring.RAISING);    
                } else if (substateElapsed(SETTLE_TIME_s)) {
                    setSubstate(Scoring.READY);    
                }
                break;

            case READY:
                intake.idle();

                if (!elevator.atTarget(ElevatorConstants.TOLERANCE_m)) {
                    setSubstate(Scoring.RAISING);

                } else if (has(Flag.RELEASE)) {
                    setSubstate(Scoring.RELEASING);
                }
                break;

            //dropping the thingy
            case RELEASING:
                if (!elevator.atTarget(ElevatorConstants.TOLERANCE_m)) {
                    intake.idle();
                    setSubstate(Scoring.RAISING);

                } 
                
                else if (!has(Flag.RELEASE)) {
                    intake.idle();
                    setSubstate(Scoring.READY);

                } 
                
                else {
                    intake.release();
                }
                break;
        }
    }

    private void handleIntaking() {
        if (firstLoop()) {
            setSubstate(Intaking.POSITIONING);
        }

        if (!finishedHoming()) {
            intake.idle();
            return;
        }

        elevator.trackToHeight(INTAKE_HEIGHT_m);

        switch ((Intaking) getSubstate()) {
            case POSITIONING:
            intake.idle(); //waiting for elevator to go down

            if (elevator.atTarget(ElevatorConstants.TOLERANCE_m)) {
                setSubstate(Intaking.ACQUIRING);
            }

            break;

            case ACQUIRING:
            if (!elevator.atTarget(ElevatorConstants.TOLERANCE_m)) {
                intake.idle();
                setSubstate(Intaking.POSITIONING);
            } 
            
            else {
                intake.intake();
                if (intake.hasGamePiece()) {
                    setSubstate(Intaking.HOLDING);
                }
            }

            break;

            case HOLDING:
                intake.idle();
                break;
        }
    
    }


    /**
     * Deep-hang sequence. Assumes a monotonic rotation STOW -> LATCH -> WINCH:
     * LATCHING pivots the arm onto the cage, PULLING winsch the robot up, and
     * HOLDING keeps commanding the winch target so Motion Magic actively holds.
     * Re-entering the command resumes from the substate matching the current
     * arm angle instead of restarting the climb. Releasing the HANG flag stops
     * re-commanding the sequence, but the Hang subsystem keeps holding its last
     * commanded angle.
     */
    private void handleHanging() {
        // Keep the carriage low and the rollers off while climbing.
        elevator.trackToHeight(ElevatorConstants.MIN_HEIGHT_m);
        intake.idle();

        if (firstLoop()) {
            double currentAngle_deg = hang.getCurrentAngle();
            if (currentAngle_deg >= HangConstants.WINCH_ANGLE_deg - HangConstants.ANGLE_TOLERANCE_deg) {
                setSubstate(Hanging.HOLDING);
            } else if (currentAngle_deg >= HangConstants.LATCH_ANGLE_deg - HangConstants.ANGLE_TOLERANCE_deg) {
                setSubstate(Hanging.PULLING);
            } else {
                setSubstate(Hanging.LATCHING);
            }
        }

        switch ((Hanging) getSubstate()) {
            case LATCHING:
                hang.goToAngle(HangConstants.LATCH_ANGLE_deg);
                if (hang.atTargetAngle(HangConstants.ANGLE_TOLERANCE_deg)) {
                    setSubstate(Hanging.PULLING);
                }
                break;

            case PULLING:
                hang.goToAngle(HangConstants.WINCH_ANGLE_deg);
                if (hang.atTargetAngle(HangConstants.ANGLE_TOLERANCE_deg)) {
                    setSubstate(Hanging.HOLDING);
                }
                break;

            case HOLDING:
                hang.goToAngle(HangConstants.WINCH_ANGLE_deg);
                break;
        }
    }

    private void setScoreLevel(Level level) {
        boolean targetChanged;
        targetChanged = (scoreTarget_m != level.height_m);

        scoreTarget_m = level.height_m;
        setCommand(Command.SCORING);

        if (targetChanged) {
            setSubstate(Scoring.RAISING);
        }
    }

    private boolean finishedHoming() {
        return elevator.isZeroed() && elevator.isHomingCorrectly();
    }

    @Override
    public void outputPeriodic() {
        String[] active = flags.stream().map(Enum::name).toArray(String[]::new);
        Logger.recordOutput(scope() + "/Flags", active);
    }
}
