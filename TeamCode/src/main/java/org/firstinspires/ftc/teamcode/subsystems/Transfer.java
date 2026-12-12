package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Transfer, in ordinea prioritatii:
 *   FEEDING     - secventa automata de tragere (ShotController, autonomie)
 *   REVERSING   - X: scoate bilele
 *   SHOOTING    - TeleOp: tracking + R2
 *   ASSIST      - R2 fara tracking / colectare in autonomie (mai lent cu rampa jos: ASSIST_SLOW)
 *   INTAKE      - L2: transferul trage usor bilele cat merge intake-ul
 *   IDLE
 */
public class Transfer {
    public enum State { IDLE, FEEDING, REVERSING, SHOOTING, ASSIST, ASSIST_SLOW, INTAKE }

    private final DcMotorEx motor;
    private boolean feeding = false, reversing = false, shooting = false;
    private boolean assist = false, assistSlow = false, intakeAssist = false;

    public Transfer(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, RobotConfig.TRANSFER);
        motor.setDirection(RobotConfig.dir(RobotConfig.TRANSFER_REVERSED));
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setFeeding(boolean v)      { feeding = v; }
    public void setReversing(boolean v)    { reversing = v; }
    public void setShooting(boolean v)     { shooting = v; }
    public void setAssist(boolean v)       { assist = v; }
    /** true = rampa jos (colectare din floare): asistenta mai lenta, ca sa nu forteze gate-ul. */
    public void setAssistSlow(boolean v)   { assistSlow = v; }
    public void setIntakeAssist(boolean v) { intakeAssist = v; }

    public State state() {
        if (feeding)      return State.FEEDING;
        if (reversing)    return State.REVERSING;
        if (shooting)     return State.SHOOTING;
        if (assist)       return assistSlow ? State.ASSIST_SLOW : State.ASSIST;
        if (intakeAssist) return State.INTAKE;
        return State.IDLE;
    }

    public void update() {
        switch (state()) {
            case FEEDING:     motor.setPower(RobotConfig.TRANSFER_FEED_POWER);    break;
            case REVERSING:   motor.setPower(RobotConfig.TRANSFER_REVERSE_POWER); break;
            case SHOOTING:    motor.setPower(RobotConfig.TRANSFER_SHOOT_POWER);   break;
            case ASSIST:      motor.setPower(RobotConfig.TRANSFER_ASSIST_POWER);  break;
            case ASSIST_SLOW: motor.setPower(RobotConfig.TRANSFER_COLLECT_POWER); break;
            case INTAKE:      motor.setPower(RobotConfig.TRANSFER_INTAKE_POWER);  break;
            default:          motor.setPower(0.0);                                break;
        }
    }
}