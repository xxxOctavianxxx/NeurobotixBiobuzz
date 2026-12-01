package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

/**
 - TeleOp BIOBUZZ. Controler: gamepad1.
 *
 -   Stick stanga    = deplasare   | Stick dreapta (stanga/dreapta) = rotatie
 -   SHARE           apasa       = switch Field-Centric / Robot-Centric
 -   OPTIONS         apasa       = seteaza directia curenta a robotului ca "inainte" pt Field-Centric
 -   (patrat)        apasa       = tinta 1 (stup jos), auto-aim blocat (apasa din nou = oprit)
 -   (cerc)          apasa       = tinta 2 (stup sus), auto-aim blocat (apasa din nou = oprit)
 -   (triunghi)      apasa       = rampa floare: coboara / ridica
 -   (X)             tine        = EVACUARE intake
 -   R1              apasa       = TRAGE (secventa automata; apasa din nou = anuleaza)
 -   R2              tine        = TRANSFER asistenta spre tureta
 -   L1              apasa       = toggle viteza drive 40% (Slow Mode) / 100%
 -   L2              tine        = INTAKE
 -   D-pad Sus/Jos   apasa       = +/- 100 ticks/s viteza flywheel
 -   D-pad Dr/St     apasa       = +/- 25 ticks/s viteza flywheel (reglaj fin)
 */
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp BIOBUZZ", group = "TeleOp")
public class TeleOpBiobuzz extends LinearOpMode {

    private Robot robot;
    private Gamepad g1;
    private int target = 0;                 // 0 = tinta 1 (patrat), 1 = tinta 2 (cerc)
    private boolean aimLatched = false;
    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap, telemetry);
        g1 = gamepad1;

        robot.shot.setTarget(RobotConfig.TARGET_X[target], RobotConfig.TARGET_Y[target]);

        while (opModeInInit()) {
            addInitTelemetry();
            robot.localizer.update();
        }
        if (isStopRequested()) return;

        while (opModeIsActive()) {
            boolean sq = gamepad1.square;
            boolean ci = gamepad1.circle;
            boolean tri = gamepad1.triangle;
            boolean eject = gamepad1.cross;              // X = evacuare intake
            boolean r1 = gamepad1.right_bumper;
            boolean l1 = gamepad1.left_bumper;
            boolean l2 = gamepad1.left_trigger > 0.05;
            boolean r2 = gamepad1.right_trigger > 0.05;

            // ---------- switch Field-Centric / Robot-Centric (SHARE) ----------
            if (g1.shareWasPressed()) {
                robot.driver.switchDriveMode();
                g1.rumbleBlips(robot.driver.isFieldCentric() ? 2 : 1);
            }
            // ---------- reset directie "inainte" pt Field-Centric (OPTIONS) ----------
            if (g1.optionsWasPressed() && robot.localizer.isAvailable()) {
                robot.driver.resetFieldCentricZeroHeading();
                g1.rumbleBlips(1);
            }
            // ---------- toggle Slow Mode 40% (L1) ----------
            if (g1.leftBumperWasPressed()) {
                robot.driver.switchSpeedLevel();
                g1.rumbleBlips(robot.driver.isInSlowMode() ? 1 : 2);
            }

            // ---------- EVACUARE (X) / INTAKE (L2) / TRANSFER spre tureta (R2) ----------
            if (eject) {
                robot.shot.cancel();
                robot.intake.command(Intake.State.EJECTING);
            } else {
                robot.intake.command(l2 ? Intake.State.INTAKING : Intake.State.OFF);
            }
            robot.transfer.setReversing(false);
            robot.setAssistRequested(r2 && !eject);

            // ---------- rampa (triunghi) ----------
            if (g1.triangleWasPressed()) robot.ramp.toggle();

            // ---------- reglaj viteza flywheel (D-pad) ----------
            if (g1.dpadUpWasPressed()) robot.shot.adjustVelocityOffset(100.0);
            if (g1.dpadDownWasPressed()) robot.shot.adjustVelocityOffset(-100.0);
            if (g1.dpadRightWasPressed()) robot.shot.adjustVelocityOffset(25.0);
            if (g1.dpadLeftWasPressed()) robot.shot.adjustVelocityOffset(-25.0);

            // ---------- tinta (patrat = 1, cerc = 2, toggle) ----------
            int pick = -1;
            if (g1.squareWasPressed()) pick = 0;
            if (g1.circleWasPressed()) pick = 1;
            if (pick >= 0) {
                if (aimLatched && target == pick) {
                    aimLatched = false;                     // apasat din nou = oprit
                } else {
                    target = pick;
                    aimLatched = true;
                    robot.shot.setTarget(RobotConfig.TARGET_X[target], RobotConfig.TARGET_Y[target]);
                }
                gamepad1.rumbleBlips(aimLatched ? target + 1 : 0);
            }
            robot.shot.setTracking(aimLatched);
            robot.shot.setPreSpin(aimLatched);              // flywheel pornit cat tinta e blocata

            // ---------- tragere (R1) ----------
            if (g1.rightBumperWasPressed()) {
                if (robot.shot.isActive()) robot.shot.cancel();
                else robot.shot.request();
            }

            robot.setGateOpenRequested(aimLatched);
            robot.update();

            // ---------- DRIVE (Field-Centric sau Robot-Centric) ----------
            if (robot.shot.controllingTurn() && Math.abs(g1.right_stick_x) < 0.05 /* small cutoff for turn overwriting */)
                robot.driver.update(-g1.left_stick_y, g1.left_stick_x, robot.shot.turnPower(), true);
            else
                robot.driver.update(-g1.left_stick_y, 0.0, 0.0, false);

            addActiveTelemetry();
        }
    }

    private void addInitTelemetry()
    {
        telemetry.addData("Pinpoint", robot.localizer.status());
        if (robot.localizer.isAvailable()) {
            telemetry.addData("Poziție start", "X:%.1f in  Y:%.1f in  H:%.1f°",
                    robot.localizer.x(), robot.localizer.y(), robot.localizer.heading());
        }
        telemetry.update();
    }

    private void addActiveTelemetry()
    {
        if (!robot.localizer.isAvailable()) {
            telemetry.addLine("! Pinpoint lipsă - Robot-Centric, fără auto-aim");
        }
        if (!RobotConfig.SHOT_TABLE_CALIBRATED) {
            telemetry.addLine("! ShotTable NEMĂSURAT - valori de umplutură");
        }

        robot.driver.addTelemetry();

        telemetry.addData("--- TRAGERE (R1) ---", "");
        telemetry.addData("Stare", robot.shot.state());
        telemetry.addData("Țintă", "#%d   distanță %.1f in   eroare unghi %.1f°",
                target + 1, robot.shot.distance(), robot.shot.aimError());
        telemetry.addData("Gata?", "aim:%s  flywheel:%s",
                robot.shot.isAimed() ? "DA" : "nu",
                robot.shot.flywheelReady() ? "DA" : "nu");
        telemetry.addData("Ultimul rezultat", robot.shot.lastResult());
        telemetry.addData("Tinta blocata", aimLatched ? "DA" : "nu");
        telemetry.addData("--- SISTEME ---", "");
        telemetry.addData("Intake", robot.intake.state());
        telemetry.addData("Transfer", robot.transfer.state());
        telemetry.addData("Rampă (Triunghi)", "%s (%.2f)", robot.ramp.state(), robot.ramp.position());
        telemetry.addData("Flywheel", "%s   țintă %.0f (offset %+.0f)   reală %.0f ticks/s",
                robot.flywheel.state(), robot.shot.targetVelocity(), robot.shot.velocityOffset(), robot.flywheel.velocity());

        if (robot.localizer.isAvailable()) {
            telemetry.addData("Poziție", "X:%.1f in  Y:%.1f in  H:%.1f°",
                    robot.localizer.x(), robot.localizer.y(), robot.localizer.heading());
        }
        telemetry.update();
    }
}