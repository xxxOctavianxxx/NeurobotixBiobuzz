package org.firstinspires.ftc.teamcode.opmodes.tune;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Pasul 1: robotul sta NEMISCAT, citim heading-ul 60+ s.
 * Nu atinge robotul in INIT pana apare "READY". Nu porneste niciun motor.
 */
@TeleOp(name = "Tune 1 - Heading Drift", group = "Tune")
public class HeadingDriftTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        GoBildaPinpointDriver p = hardwareMap.get(GoBildaPinpointDriver.class, RobotConfig.PINPOINT);
        p.setOffsets(0, 0, org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.MM);
        p.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        p.resetPosAndIMU();   // calibreaza IMU: robotul trebuie sa fie nemiscat

        while (opModeInInit()) {
            p.update();
            telemetry.addLine("NU atinge robotul pana apare READY");
            telemetry.addData("Status", p.getDeviceStatus());
            telemetry.update();
        }
        if (isStopRequested()) return;

        // re-zero dupa calibrare, ca timpul sa porneasca de la 0
        p.update();
        ElapsedTime t = new ElapsedTime();
        double startHeading = p.getHeading(AngleUnit.DEGREES);

        while (opModeIsActive()) {
            p.update();
            double h = p.getHeading(AngleUnit.DEGREES);
            double drift = AngleUnit.normalizeDegrees(h - startHeading);
            double s = Math.max(t.seconds(), 0.001);
            telemetry.addData("Status", p.getDeviceStatus());
            telemetry.addData("Timp", "%.0f s", t.seconds());
            telemetry.addData("Heading", "%.2f deg", h);
            telemetry.addData("Drift total", "%.3f deg", drift);
            telemetry.addData("Drift rata", "%.4f deg/s  (%.2f deg/min)", drift / s, drift / s * 60);
            telemetry.addLine("Sanatos: sub ~0.5 deg/min. Peste 5 deg/min = problema.");
            telemetry.update();
        }
    }
}