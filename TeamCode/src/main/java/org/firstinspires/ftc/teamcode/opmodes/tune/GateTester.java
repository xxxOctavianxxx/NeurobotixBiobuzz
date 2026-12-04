package org.firstinspires.ftc.teamcode.opmodes.tune;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Test pentru gate (Stopper). Muti servo-ul manual si notezi pozitiile bune.
 * Pornit cu robotul ridicat de la sol. Nu foloseste STOPPER_* din RobotConfig (pozitii brute),
 * doar numele hardware.
 *
 *   D-pad sus / jos    = +0.05 / -0.05
 *   D-pad dreapta / st = +0.01 / -0.01
 *   CROSS    = 0.0
 *   CIRCLE   = 0.5
 *   TRIANGLE = 1.0
 *   SQUARE   = salveaza pozitia curenta ca "BLOCAT"
 *   L1       = salveaza pozitia curenta ca "DESCHIS"
 *   R1       = comuta intre BLOCAT si DESCHIS (ca sa vezi cum se misca)
 *   SHARE    = inverseaza directia servo-ului (Servo.Direction REVERSE / FORWARD)
 * La final, pune valorile BLOCAT / DESCHIS in RobotConfig (STOPPER_CLOSED_POS / STOPPER_OPEN_POS).
 */
@TeleOp(name = "Tune - Gate Tester", group = "Tune")
public class GateTester extends LinearOpMode {

    private static double clamp(double v) { return Math.max(0.0, Math.min(1.0, v)); }

    @Override
    public void runOpMode() {
        Servo servo = hardwareMap.get(Servo.class, RobotConfig.STOPPER);
        boolean reversed = false;
        double pos = 0.5;
        double closedPos = Double.NaN, openPos = Double.NaN;
        boolean showClosed = true;

        telemetry.addLine("Gate Tester - apasa START (servo-ul NU se misca pana atunci)");
        telemetry.update();
        waitForStart();
        servo.setPosition(pos);

        while (opModeIsActive()) {
            if (gamepad1.dpadUpWasPressed())    pos = clamp(pos + 0.05);
            if (gamepad1.dpadDownWasPressed())  pos = clamp(pos - 0.05);
            if (gamepad1.dpadRightWasPressed()) pos = clamp(pos + 0.01);
            if (gamepad1.dpadLeftWasPressed())  pos = clamp(pos - 0.01);
            if (gamepad1.crossWasPressed())     pos = 0.0;
            if (gamepad1.circleWasPressed())    pos = 0.5;
            if (gamepad1.triangleWasPressed())  pos = 1.0;
            if (gamepad1.squareWasPressed())    closedPos = pos;
            if (gamepad1.leftBumperWasPressed()) openPos = pos;

            if (gamepad1.shareWasPressed()) {
                reversed = !reversed;
                servo.setDirection(reversed ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
            }

            if (gamepad1.rightBumperWasPressed()
                    && !Double.isNaN(closedPos) && !Double.isNaN(openPos)) {
                showClosed = !showClosed;
                pos = showClosed ? closedPos : openPos;
            }

            servo.setPosition(pos);

            telemetry.addData("Pozitie curenta", "%.3f", pos);
            telemetry.addData("Directie", reversed ? "REVERSE" : "FORWARD");
            telemetry.addData("BLOCAT salvat", Double.isNaN(closedPos) ? "-" : String.format("%.3f", closedPos));
            telemetry.addData("DESCHIS salvat", Double.isNaN(openPos) ? "-" : String.format("%.3f", openPos));
            telemetry.addLine("D-pad: +-0.05 / +-0.01 | X=0.0 O=0.5 TRI=1.0");
            telemetry.addLine("SQUARE = salveaza BLOCAT | L1 = salveaza DESCHIS | R1 = comuta");
            telemetry.addLine("SHARE = inverseaza directia");
            telemetry.addLine("Pune in RobotConfig: STOPPER_CLOSED_POS / STOPPER_OPEN_POS");
            telemetry.addLine("Daca ai SHARE pe REVERSE: pune STOPPER_REVERSED = true");
            telemetry.update();
        }
    }
}