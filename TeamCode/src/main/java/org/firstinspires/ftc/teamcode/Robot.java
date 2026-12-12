package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.ShotController;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRamp;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.Stopper;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/** Aduna toate sistemele robotului. update() se apeleaza o data pe bucla (TeleOp si Autonomie). */
public class Robot {
    public final Localizer localizer;
    public final Drivetrain drivetrain;
    public final Intake intake;
    public final Transfer transfer;
    public final Flywheel flywheel;
    public final FlowerRamp ramp;
    public final Stopper stopper;
    public final ShotController shot;

    private boolean assistRequested = false;        // R2 fara tracking / colectare in autonomie
    private boolean shootRequested = false;         // TeleOp: tracking + R2
    private boolean intakeAssistRequested = false;  // TeleOp: L2
    private boolean gateOpenRequested = false;      // gate deschis cat e blocata tinta

    public Robot(HardwareMap hw) {
        for (LynxModule hub : hw.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        localizer  = new Localizer(hw);
        drivetrain = new Drivetrain(hw);
        intake     = new Intake(hw);
        transfer   = new Transfer(hw);
        flywheel   = new Flywheel(hw);
        ramp       = new FlowerRamp(hw);
        stopper    = new Stopper(hw);
        shot       = new ShotController(localizer, flywheel, transfer, ramp);
    }

    public void setAssistRequested(boolean on)       { assistRequested = on; }
    public void setShootRequested(boolean on)        { shootRequested = on; }
    public void setIntakeAssistRequested(boolean on) { intakeAssistRequested = on; }
    public void setGateOpenRequested(boolean on)     { gateOpenRequested = on; }

    /** true daca transferul ar trebui sa impinga acum la tragerea manuala (flywheel-ul e la viteza). */
    public boolean shootPushAllowed() {
        return !RobotConfig.SHOOT_WAIT_FOR_FLYWHEEL || flywheel.isReady();
    }

    public void update() {
        localizer.update();
        shot.update();                                                     // FEEDING cand trage secventa automata
        transfer.setAssist(assistRequested);
        transfer.setAssistSlow(ramp.state() != FlowerRamp.State.STOWED);   // rampa jos = mai incet
        transfer.setShooting(shootRequested && shootPushAllowed());
        transfer.setIntakeAssist(intakeAssistRequested);
        intake.update();
        // stopper: inchis implicit; deschis la tragere sau cand tinta e blocata
        stopper.setOpen(shot.isActive() || gateOpenRequested);
        stopper.update();
        transfer.update();
        flywheel.update();
        ramp.update();
    }
}