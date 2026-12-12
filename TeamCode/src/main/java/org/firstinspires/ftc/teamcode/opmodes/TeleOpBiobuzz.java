package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

/**
 - TeleOp BIOBUZZ.
 *
 - GAMEPAD 1 (pilot):
 -   Stick stanga    = deplasare   | Stick dreapta (stanga/dreapta) = rotatie
 -                                 (stick drept liber = robotul isi tine unghiul)
 -   SHARE           apasa       = switch Field-Centric / Robot-Centric
 -   OPTIONS         apasa       = seteaza odometria la RESET_X/Y/HEADING din RobotConfig
 -   (patrat)        apasa       = tinta 1 (stup jos), tracking (apasa din nou = oprit)
 -   (cerc)          apasa       = tinta 2 (stup sus), tracking (apasa din nou = oprit)
 -   R1              apasa       = OPRESTE tracking-ul
 -   (triunghi)      apasa       = rampa floare: coboara / ridica
 -   (X)             tine        = SCOATE bilele: intake + transfer invers (deblocare)
 -   R2              tine        = TRANSFER spre tureta
 -   L1              apasa       = toggle viteza drive 40% (Slow Mode) / 100%
 -   L2              tine        = INTAKE
 -   D-pad Sus/Jos   apasa       = +/- 100 ticks/s viteza flywheel
 -   D-pad Dr/St     apasa       = +/- 25 ticks/s viteza flywheel (reglaj fin)
 *
 - GAMEPAD 2 (al doilea pilot), aceleasi butoane ca pe gamepad 1:
 -   (triunghi) = rampa  |  (X) tine = scoate bilele  |  D-pad = viteza flywheel  |  OPTIONS = reset odometrie
 */
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp BIOBUZZ", group = "TeleOp")
public class TeleOpBiobuzz extends LinearOpMode {

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);

        Gamepad g1 = gamepad1;
        Gamepad g2 = gamepad2;
        int target = 0;                 // 0 = tinta 1 (patrat), 1 = tinta 2 (cerc)
        boolean aimLatched = false;
        boolean fieldCentric = true;    // implicit Field-Centric
        boolean slowMode = false;       // L1 toggle: true = 40% viteza
        double fieldZeroDeg = RobotConfig.FIELD_CENTRIC_ZERO_DEG;

        // mentinerea heading-ului (contra rotirii la strafe)
        boolean holdActive = false;
        double heldHeading = 0.0;
        ElapsedTime sinceTurn = new ElapsedTime();

        robot.shot.setTarget(RobotConfig.TARGET_X[target], RobotConfig.TARGET_Y[target]);

        while (opModeInInit()) {
            robot.localizer.update();
            telemetry.addData("Pinpoint", robot.localizer.status());
            if (robot.localizer.isReady()) {
                telemetry.addData("Poziție start", "X:%.1f in  Y:%.1f in  H:%.1f°",
                        robot.localizer.x(), robot.localizer.y(), robot.localizer.heading());
            }
            telemetry.update();
        }
        if (isStopRequested()) return;

        g1.resetEdgeDetection();   // uita butoanele apasate in INIT
        g2.resetEdgeDetection();
        sinceTurn.reset();


        while (opModeIsActive()) {
            // butoane comune pe ambele gamepad-uri.
            // ATENTIE: "|" (nu "||"), ca sa se citeasca AMBELE gamepad-uri in fiecare bucla.
            // Cu "||", daca g1 e apasat, g2 nu mai e citit, iar apasarea lui ramane si se aplica in bucla urmatoare.
            boolean eject       = g1.cross || g2.cross;                            // tinut: citire directa, "||" e ok
            boolean rampPress   = g1.triangleWasPressed()   | g2.triangleWasPressed();
            boolean dpadUp      = g1.dpadUpWasPressed()     | g2.dpadUpWasPressed();
            boolean dpadDown    = g1.dpadDownWasPressed()   | g2.dpadDownWasPressed();
            boolean dpadRight   = g1.dpadRightWasPressed()  | g2.dpadRightWasPressed();
            boolean dpadLeft    = g1.dpadLeftWasPressed()   | g2.dpadLeftWasPressed();
            boolean odoReset    = g1.optionsWasPressed()    | g2.optionsWasPressed();

            boolean l2 = g1.left_trigger > 0.05;
            boolean r2 = g1.right_trigger > 0.05;

            // ---------- switch Field-Centric / Robot-Centric (SHARE, G1) ----------
            if (g1.shareWasPressed()) {
                fieldCentric = !fieldCentric;
                g1.rumbleBlips(fieldCentric ? 2 : 1);
            }
            // ---------- reset odometrie (OPTIONS, G1 sau G2) ----------
            if (odoReset && robot.localizer.isReady()) {
                robot.localizer.setPose(RobotConfig.RESET_X_IN, RobotConfig.RESET_Y_IN,
                        RobotConfig.RESET_HEADING_DEG);
                holdActive = false;                         // heading-ul a sarit: se fixeaza din nou
                sinceTurn.reset();
                g1.rumbleBlips(1);
                g2.rumbleBlips(1);
            }
            // ---------- toggle Slow Mode 40% (L1, G1) ----------
            if (g1.leftBumperWasPressed()) {
                slowMode = !slowMode;
                g1.rumbleBlips(slowMode ? 1 : 2);
            }

            // ---------- SCOATERE (X) / INTAKE (L2) / TRAGERE (tracking + R2) / ASISTENTA (R2) ----------
            boolean shooting = aimLatched && r2 && !eject;                 // tracking activ + R2 = tragere
            boolean pushing  = shooting && robot.shootPushAllowed();       // impinge doar cu flywheel-ul la viteza

            if (eject) {
                robot.shot.cancel();                        // ca transferul sa nu mai fie in FEEDING
                robot.intake.command(Intake.State.EJECTING);
                robot.transfer.setReversing(true);          // si transferul invers, pt deblocare
                robot.setAssistRequested(false);
                robot.setShootRequested(false);
                robot.setIntakeAssistRequested(false);
            } else {
                robot.intake.command((l2 || pushing) ? Intake.State.INTAKING : Intake.State.OFF);
                robot.transfer.setReversing(false);
                robot.setShootRequested(shooting);          // transfer la 1.0 (cand flywheel-ul e gata)
                robot.setAssistRequested(r2 && !shooting);  // R2 fara tracking: asistenta normala
                robot.setIntakeAssistRequested(l2);         // L2: transferul la 0.3
            }

            // ---------- rampa (triunghi, G1 sau G2) ----------
            if (rampPress) robot.ramp.toggle();

            // ---------- reglaj viteza flywheel (D-pad, G1 sau G2) ----------
            if (dpadUp)    robot.shot.adjustVelocityOffset(100.0);
            if (dpadDown)  robot.shot.adjustVelocityOffset(-100.0);
            if (dpadRight) robot.shot.adjustVelocityOffset(25.0);
            if (dpadLeft)  robot.shot.adjustVelocityOffset(-25.0);

            // ---------- tinta (patrat = 1, cerc = 2, toggle, G1) ----------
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
                g1.rumbleBlips(aimLatched ? target + 1 : 1);
            }

            // ---------- R1: opreste tracking-ul (G1) ----------
            if (g1.rightBumperWasPressed() && aimLatched) {
                aimLatched = false;
                robot.shot.cancel();
                g1.rumbleBlips(1);
            }

            robot.shot.setTracking(aimLatched);
            robot.shot.setPreSpin(aimLatched);              // flywheel pornit cat tinta e blocata

            robot.setGateOpenRequested(aimLatched);
            robot.update();

            // ---------- DRIVE (Field-Centric sau Robot-Centric) ----------
            double driveScale = slowMode ? 0.4 : 1.0;
            double inputFwd   = -g1.left_stick_y  * driveScale;   // inainte = stick in sus
            double inputRight =  g1.left_stick_x  * driveScale;   // dreapta = stick in dreapta
            double turn       =  g1.right_stick_x * driveScale;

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

            // ---------- rotatie: pilotul > auto-aim > mentinerea heading-ului ----------
            boolean driverTurning = Math.abs(g1.right_stick_x) >= RobotConfig.TURN_DEADBAND;
            if (driverTurning) {
                holdActive = false;
                sinceTurn.reset();
            } else if (robot.shot.controllingTurn()) {
                turn = robot.shot.turnPower();
                holdActive = false;
                sinceTurn.reset();
            } else if (robot.localizer.isReady()) {
                if (!holdActive && sinceTurn.seconds() >= RobotConfig.HEADING_HOLD_DELAY) {
                    heldHeading = robot.localizer.heading();
                    holdActive = true;
                }
                if (holdActive) {
                    double err = AngleUnit.normalizeDegrees(heldHeading - robot.localizer.heading());
                    turn = Math.abs(err) < 1.0 ? 0.0
                            : Math.max(-RobotConfig.HEADING_HOLD_MAX, Math.min(RobotConfig.HEADING_HOLD_MAX,
                            -err * RobotConfig.HEADING_HOLD_KP));   // turn + = sens orar
                } else {
                    turn = 0.0;
                }
            }
            robot.drivetrain.drive(forward, strafe, turn);

            // ---------- telemetrie ----------
            if (!robot.localizer.isAvailable()) {
                telemetry.addLine("! Pinpoint lipsă - Robot-Centric, fără auto-aim");
            }
            if (!RobotConfig.SHOT_TABLE_CALIBRATED) {
                telemetry.addLine("! ShotTable NEMĂSURAT - valori de umplutură");
            }

            telemetry.addData("Drive (SHARE)", usingFieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
            telemetry.addData("Viteză (L1)", slowMode ? "SLOW (40%)" : "NORMAL (100%)");
            telemetry.addData("Heading tinut", holdActive ? String.format("%.1f°", heldHeading) : "-");
            telemetry.addData("--- TRACKING (patrat / cerc, R1 = stop) ---", "");
            telemetry.addData("Tinta blocata", aimLatched ? ("DA, #" + (target + 1)) : "nu");
            telemetry.addData("Țintă", "#%d   distanță %.1f in   eroare unghi %.1f°",
                    target + 1, robot.shot.distance(), robot.shot.aimError());
            telemetry.addData("Gata?", "aim:%s  flywheel:%s",
                    robot.shot.isAimed() ? "DA" : "nu",
                    robot.shot.flywheelReady() ? "DA" : "nu");
            telemetry.addData("CMD fwd strafe turn", "%.2f %.2f %.2f", forward, strafe, turn);
            telemetry.addData("--- SISTEME ---", "");
            telemetry.addData("Intake", robot.intake.state());
            telemetry.addData("Transfer", robot.transfer.state());
            telemetry.addData("Rampă (triunghi)", "%s (%.2f)", robot.ramp.state(), robot.ramp.position());
            telemetry.addData("Flywheel (D-pad)", "%s   țintă %.0f (offset %+.0f)   reală %.0f ticks/s",
                    robot.flywheel.state(), robot.shot.targetVelocity(), robot.shot.velocityOffset(),
                    robot.flywheel.velocity());

            if (robot.localizer.isReady()) {
                telemetry.addData("Poziție", "X:%.1f in  Y:%.1f in  H:%.1f°",
                        robot.localizer.x(), robot.localizer.y(), robot.localizer.heading());
            }
            telemetry.update();
        }
    }
}