package org.firstinspires.ftc.teamcode.opmodes.tune;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Pasul 2: calculeaza offseturile pod-urilor.
 * 1. Ruleaza, asteapta READY, apasa START.
 * 2. Roteste robotul cu mana, ANTIORAR, lent, ~10 rotatii complete, fara sa-l misti din loc.
 * 3. Citeste POD_X_OFFSET_MM / POD_Y_OFFSET_MM. Apasa B ca sa resetezi si repeti (2-3 ori).
 * Rotatiile sunt masurate din heading, deci nu trebuie sa fie exact 10.
 */
@TeleOp(name = "Tune 2 - Pinpoint Offsets", group = "Tune")
public class PinpointOffsetTuner extends LinearOpMode {
    // goBILDA 4-bar pod: ~19.894 ticks/mm (swingarm: 13.26)
    static final double TICKS_PER_MM = 19.89436789;

    @Override
    public void runOpMode() {
        GoBildaPinpointDriver p = hardwareMap.get(GoBildaPinpointDriver.class, RobotConfig.PINPOINT);
        p.setOffsets(0, 0, DistanceUnit.MM);   // offseturile se masoara plecand de la 0
        p.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        p.setEncoderDirections(
                RobotConfig.POD_X_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                RobotConfig.POD_Y_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD);
        p.resetPosAndIMU();

        while (opModeInInit()) {
            p.update();
            telemetry.addLine("NU atinge robotul pana apare READY");
            telemetry.addData("Status", p.getDeviceStatus());
            telemetry.update();
        }
        if (isStopRequested()) return;

        double totalDeg = 0, lastH = p.getHeading(AngleUnit.DEGREES);
        double x0 = p.getEncoderX(), y0 = p.getEncoderY();

        while (opModeIsActive()) {
            p.update();
            double h = p.getHeading(AngleUnit.DEGREES);
            totalDeg += AngleUnit.normalizeDegrees(h - lastH);   // heading "desfacut"
            lastH = h;

            if (gamepad1.b) {   // reset pentru o noua rulare
                totalDeg = 0;
                x0 = p.getEncoderX();
                y0 = p.getEncoderY();
            }

            double rad = Math.toRadians(totalDeg);
            double dx = p.getEncoderX() - x0;
            double dy = p.getEncoderY() - y0;

            telemetry.addData("Rotatii (antiorar +)", "%.2f", totalDeg / 360.0);
            telemetry.addData("X ticks", "%.0f", dx);
            telemetry.addData("Y ticks", "%.0f", dy);
            if (Math.abs(rad) > Math.toRadians(720)) {   // minim 2 rotatii pentru un rezultat util
                telemetry.addData("=> POD_X_OFFSET_MM", "%.1f", -dx / (TICKS_PER_MM * rad));
                telemetry.addData("=> POD_Y_OFFSET_MM", "%.1f", dy / (TICKS_PER_MM * rad));
            } else {
                telemetry.addLine("Roteste cel putin 2 rotatii antiorar...");
            }
            telemetry.addLine("B = reset. Semnele: verifica pe robot (X pod stanga = +, Y pod spate = -).");
            telemetry.addLine("Daca ambele ies aiurea: verifica directiile pod-urilor, nu offsetul.");
            telemetry.update();
        }
    }
}