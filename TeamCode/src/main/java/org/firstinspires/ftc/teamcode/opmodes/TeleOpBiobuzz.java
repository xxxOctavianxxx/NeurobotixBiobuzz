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
 -   OPTIONS         apasa       = seteaza odometria la RESET_X/Y/HEADING din RobotConfig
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

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);

        Gamepad g1 = gamepad1;
        int target = 0;                 // 0 = tinta 1 (patrat), 1 = tinta 2 (cerc)
        boolean aimLatched = false;
        boolean fieldCentric = true;    // implicit Field-Centric
        boolean slowMode = false;       // L1 toggle: true = 40% viteza
        double fieldZeroDeg = RobotConfig.FIELD_CENTRIC_ZERO_DEG;

        robot.shot.setTarget(RobotConfig.TARGET_X[target], RobotConfig.TARGET_Y[target]);

        while (opModeInInit()) {
            robot.localizer.update();
            telemetry.addData("Pinpoint", robot.localizer.status());
            if (robot.localizer.isAvailable()) {
                telemetry.addData("Poziție start", "X:%.1f in  Y:%.1f in  H:%.1f°",
                        robot.localizer.x(), robot.localizer.y(), robot.localizer.heading());
            }
            telemetry.update();
        }
        if (isStopRequested()) return;

        while (opModeIsActive()) {
            boolean sq    = gamepad1.square;
            boolean ci    = gamepad1.circle;
            boolean tri   = gamepad1.triangle;
            boolean eject = gamepad1.cross;              // X = evacuare intake
            boolean r1    = gamepad1.right_bumper;
            boolean l1    = gamepad1.left_bumper;
            boolean l2    = gamepad1.left_trigger > 0.05;
            boolean r2    = gamepad1.right_trigger > 0.05;

            // ---------- switch Field-Centric / Robot-Centric (SHARE) ----------
            if (g1.shareWasPressed()) {
                fieldCentric = !fieldCentric;
                gamepad1.rumbleBlips(fieldCentric ? 2 : 1);
            }
            // ---------- seteaza odometria la coordonatele RESET_* din RobotConfig (OPTIONS) ----------
            if (g1.optionsWasPressed() && robot.localizer.isReady()) {
                robot.localizer.setPose(RobotConfig.RESET_X_IN, RobotConfig.RESET_Y_IN,
                        RobotConfig.RESET_HEADING_DEG);
                gamepad1.rumbleBlips(1);
            }
            // ---------- toggle Slow Mode 40% (L1) ----------
            if (g1.leftBumperWasPressed()) {
                slowMode = !slowMode;
                gamepad1.rumbleBlips(slowMode ? 1 : 2);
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
            if (g1.dpadUpWasPressed())       robot.shot.adjustVelocityOffset(100.0);
            if (g1.dpadDownWasPressed())   robot.shot.adjustVelocityOffset(-100.0);
            if (g1.dpadRightWasPressed()) robot.shot.adjustVelocityOffset(25.0);
            if (g1.dpadLeftWasPressed())   robot.shot.adjustVelocityOffset(-25.0);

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
            double driveScale = slowMode ? 0.4 : 1.0;
            double inputFwd   = -gamepad1.left_stick_y  * driveScale;   // inainte = stick in sus
            double inputRight =  gamepad1.left_stick_x  * driveScale;   // dreapta = stick in dreapta
            double turn       =  gamepad1.right_stick_x * driveScale;

            double forward = inputFwd;
            double strafe  = inputRight;
            boolean usingFieldCentric = fieldCentric && robot.localizer.isReady();
            if (usingFieldCentric) {
                double hRad = Math.toRadians(robot.localizer.heading() - fieldZeroDeg);
                double cosH = Math.cos(hRad);
                double sinH = Math.sin(hRad);
                forward = inputFwd * cosH - inputRight * sinH;
                strafe  = inputFwd * sinH + inputRight * cosH;
            }

            if (robot.shot.controllingTurn() && Math.abs(gamepad1.right_stick_x) < 0.05) {
                turn = robot.shot.turnPower();
            }
            robot.drivetrain.drive(forward, strafe, turn);

            // ---------- tele ----------
            if (!robot.localizer.isAvailable()) {
                telemetry.addLine("! Pinpoint lipsă - Robot-Centric, fără auto-aim");
            }
            if (!RobotConfig.SHOT_TABLE_CALIBRATED) {
                telemetry.addLine("! ShotTable NEMĂSURAT - valori de umplutură");
            }

            telemetry.addData("Drive (SHARE)", usingFieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
            telemetry.addData("Viteză (L1)", slowMode ? "SLOW (40%)" : "NORMAL (100%)");
            telemetry.addData("--- TRAGERE (R1) ---", "");
            telemetry.addData("Stare", robot.shot.state());
            telemetry.addData("Țintă", "#%d   distanță %.1f in   eroare unghi %.1f°",
                    target + 1, robot.shot.distance(), robot.shot.aimError());
            telemetry.addData("Gata?", "aim:%s  flywheel:%s",
                    robot.shot.isAimed() ? "DA" : "nu",
                    robot.shot.flywheelReady() ? "DA" : "nu");
            telemetry.addData("Ultimul rezultat", robot.shot.lastResult());
            telemetry.addData("Tinta blocata", aimLatched ? "DA" : "nu");
            telemetry.addData("CMD fwd strafe turn", "%.2f %.2f %.2f", forward, strafe, turn);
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
}