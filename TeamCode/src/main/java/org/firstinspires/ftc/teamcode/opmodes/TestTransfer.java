package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/** R2 = transferul inainte, L2 = inapoi (putere direct din tragaci). */
@TeleOp(name = "TEST Transfer", group = "Test")
public class TestTransfer extends LinearOpMode {
    @Override
    public void runOpMode() {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, RobotConfig.TRANSFER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addData("Motor", "%s pe portul %d", RobotConfig.TRANSFER, m.getPortNumber());
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double p = gamepad1.right_trigger - gamepad1.left_trigger;
            m.setPower(p);
            telemetry.addData("Motor", "%s pe portul %d", RobotConfig.TRANSFER, m.getPortNumber());
            telemetry.addData("Putere", "%.2f", p);
            telemetry.addData("Curent", "%.2f A", m.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS));
            telemetry.update();
        }
    }
}