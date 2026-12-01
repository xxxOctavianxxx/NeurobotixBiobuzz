package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;

public class DriveController {
    Drivetrain drivetrain;
    Localizer localizer;
    Telemetry telemetry;
    private class DriveCoefficients {
        public double fwd;
        public double strafe;
        public double turn;
        public DriveCoefficients(double fwd, double strafe, double turn) { this.fwd = fwd; this.strafe = strafe; this.turn = turn; } // explicit initialization
        public DriveCoefficients() { this.fwd = 0.0; this.strafe = 0.0; this.turn = 0.0; } // default zero initialized
        public void setCoefficients(double fwd, double strafe, double turn) { this.fwd = fwd; this.strafe = strafe; this.turn = turn; } // set whole state
    }
    private RobotConfig.DRIVE_MODE driveMode;    // implicit Field-Centric defined in config
    private RobotConfig.DRIVE_SPEED_LEVEL speedLevel;       // L1 toggle: true = 40% viteza
    private DriveCoefficients finalCoeffs;
    private double fieldZeroDeg; // by default, the starting position of the robot dictates field centric orientatiom
    private double speedScale;
    private boolean usingFieldCentric;
    public DriveController(Drivetrain drivetrain, Localizer localizer, Telemetry telemetry) {
        this.drivetrain = drivetrain;
        this.localizer = localizer;
        this.telemetry = telemetry;

        this.driveMode = RobotConfig.DEFAULT_DRIVE_MODE;
        this.speedLevel = RobotConfig.DEFAULT_SPEED_LEVEL;

        this.finalCoeffs = new DriveCoefficients();

        this.fieldZeroDeg = RobotConfig.FIELD_CENTRIC_ZERO_DEG;
        this.speedScale = getSpeedLevelPower(this.speedLevel);
        this.usingFieldCentric = localizer.isAvailable() && (this.driveMode == RobotConfig.DRIVE_MODE.FIELD_CENTRIC);

    }
    private double getSpeedLevelPower(RobotConfig.DRIVE_SPEED_LEVEL level) {
        switch (level) {
            case NORMAL:
                return RobotConfig.NORMAL_POWER;
            case SLOW_MODE:
                return RobotConfig.SLOW_MODE_POWER;
            default:
                return RobotConfig.NORMAL_POWER;
        }
    }
    public boolean isFieldCentric() {
        return driveMode == RobotConfig.DRIVE_MODE.FIELD_CENTRIC;
    }
    public boolean isInSlowMode() {
        return this.speedLevel == RobotConfig.DRIVE_SPEED_LEVEL.SLOW_MODE;
    }
    public void switchDriveMode() {
        if (driveMode == RobotConfig.DRIVE_MODE.FIELD_CENTRIC)
            driveMode = RobotConfig.DRIVE_MODE.ROBOT_CENTRIC;
        else
            driveMode = RobotConfig.DRIVE_MODE.FIELD_CENTRIC;
    }
    public void resetFieldCentricZeroHeading() {
        if (localizer.isAvailable())
            fieldZeroDeg = localizer.heading();
    }
    public void switchSpeedLevel()     /* this auto-adjusts speed scale */ {
        if (this.speedLevel == RobotConfig.DRIVE_SPEED_LEVEL.SLOW_MODE)
            this.speedLevel = RobotConfig.DRIVE_SPEED_LEVEL.NORMAL;
        else
            this.speedLevel = RobotConfig.DRIVE_SPEED_LEVEL.SLOW_MODE;

        this.speedScale = getSpeedLevelPower(this.speedLevel);
    }
    private DriveCoefficients calcFieldCentricCoeffs(DriveCoefficients coeffs)
    {
        DriveCoefficients finalCoeffs = new DriveCoefficients();

        double hRad = Math.toRadians(localizer.heading() - fieldZeroDeg);
        double cosH = Math.cos(hRad);
        double sinH = Math.sin(hRad);

        finalCoeffs.fwd = coeffs.fwd * cosH - coeffs.strafe * sinH;
        finalCoeffs.strafe = coeffs.fwd * sinH +  coeffs.strafe * cosH;
        finalCoeffs.turn = coeffs.turn;

        return finalCoeffs;
    }
    public void update(/* controller inputs */double inputFwd, double inputStrafe, double inputTurn, boolean shotOverwrite /* if true => turn is coming from shot contoler */)
    {
        DriveCoefficients scaledCoeffs = new DriveCoefficients();

        // if turn is coming from shot controller, don't scale turn
        if (shotOverwrite)
            scaledCoeffs.setCoefficients(inputFwd * speedScale, inputStrafe * speedScale, inputTurn);
        else
            scaledCoeffs.setCoefficients(inputFwd * speedScale, inputStrafe * speedScale, inputTurn * speedScale);
        // inainte = stick in sus
        // dreapta = stick in dreapta

        if (driveMode == RobotConfig.DRIVE_MODE.FIELD_CENTRIC && localizer.isAvailable())
            usingFieldCentric = true;
        else
            usingFieldCentric = false;

        if (usingFieldCentric) {
            finalCoeffs = calcFieldCentricCoeffs(scaledCoeffs);
        } else {
            finalCoeffs = scaledCoeffs;
        }

        drivetrain.drive(finalCoeffs.fwd, finalCoeffs.strafe, finalCoeffs.turn);
    }
    public void addTelemetry()
    {
        telemetry.addData("Drive (SHARE)", usingFieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");

        if (speedLevel == RobotConfig.DRIVE_SPEED_LEVEL.SLOW_MODE)
            telemetry.addData("Viteza (L1)", "SLOW (%.2f%%)", RobotConfig.SLOW_MODE_POWER * 100);
        else if (speedLevel == RobotConfig.DRIVE_SPEED_LEVEL.NORMAL)
            telemetry.addData("Viteză (L1)", "NORMAL (%.2f%%)", RobotConfig.NORMAL_POWER * 100);

        telemetry.addData("CMD fwd strafe turn", "%.2f %.2f %.2f", finalCoeffs.fwd, finalCoeffs.strafe, finalCoeffs.turn);
        drivetrain.addTelemetry();
    }
}
