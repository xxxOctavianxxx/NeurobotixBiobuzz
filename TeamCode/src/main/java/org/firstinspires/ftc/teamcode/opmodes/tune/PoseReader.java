package org.firstinspires.ftc.teamcode.opmodes.tune;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Pasii 3-4 si masurarea punctelor din Auto. Nu porneste motoare: imping robotul cu mana.
 *   A = re-zero in colt (stanga-jos): centrul robotului la (HALF, HALF), heading 0
 *   B = marcheaza punctul curent ca referinta pentru "distanta de la marcaj" (test 48 in)
 *   X = re-zero la (0,0,0) (pentru test de rotatie: 5 rotatii, vezi cat deviaza)
 * Foloseste offseturile din RobotConfig (pune-le dupa ce le-ai calculat).
 */
@TeleOp(name = "Tune 3 - Pose Reader", group = "Tune")
public class PoseReader extends LinearOpMode {
    static final double START_X = 0, START_Y = 0, START_H = -180;   // pozitia de start in parcare

    @Override
    public void runOpMode() {
        GoBildaPinpointDriver p = hardwareMap.get(GoBildaPinpointDriver.class, RobotConfig.PINPOINT);
        p.setOffsets(RobotConfig.POD_X_OFFSET_MM, RobotConfig.POD_Y_OFFSET_MM, DistanceUnit.MM);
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

        p.setPosition(new Pose2D(DistanceUnit.INCH, START_X, START_Y, AngleUnit.DEGREES, START_H));
        double markX = 0, markY = 0;

        while (opModeIsActive()) {
            p.update();
            double x = p.getPosX(DistanceUnit.INCH);
            double y = p.getPosY(DistanceUnit.INCH);
            double h = p.getHeading(AngleUnit.DEGREES);

            if (gamepad1.cross) {
                p.setPosition(new Pose2D(DistanceUnit.INCH, START_X, START_Y, AngleUnit.DEGREES, START_H));
            }
            if (gamepad1.circle) { markX = x; markY = y; }

            telemetry.addData("Status", p.getDeviceStatus());
            telemetry.addData("X / Y", "%.2f / %.2f in", x, y);
            telemetry.addData("Heading", "%.1f deg", h);
            telemetry.addData("Distanta de la marcaj (B)", "%.2f in", Math.hypot(x - markX, y - markY));
            telemetry.addLine("CROSS = re-zero la START (0,0,180) | CIRCLE = marcaj");
            telemetry.addLine("Test translatie: B, imping 48 in drept, compara cu ruleta.");
            telemetry.addLine("Test rotatie: X, 5 rotatii pe loc, X/Y trebuie sa ramana ~0.");
            telemetry.update();
        }
    }
}