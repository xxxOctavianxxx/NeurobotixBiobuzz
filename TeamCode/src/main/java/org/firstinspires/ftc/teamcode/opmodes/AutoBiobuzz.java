package org.firstinspires.ftc.teamcode.opmodes;
import org.firstinspires.ftc.teamcode.PoseStorage;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.PoseController;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRamp;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

/**
 * Autonomie BIOBUZZ. Start in AUTO_START (albastru); pe ROSU aceleasi valori,
 * cu robotul pus in pozitia simetrica (terenul e simetric prin rotatie).
 *
 *   1. trage preload-ul direct din start, fara rotire (tureta priveste deja spre cosul de sus)
 *   2. coboara rampa imediat dupa tragere si merge in fata florii de langa peretele din dreapta
 *   3. intra puternic in floare cu intake + transfer, impinge, apoi wiggle ca sa intre bilele
 *   5. se retrage, ridica rampa, parcheaza (optional: trage si bilele colectate)
 *
 * Daca timpul trece de AUTO_PARK_BY_SECONDS, lasa tot si merge la parcare.
 * Toate coordonatele sunt in RobotConfig (sectiunea AUTONOMIE).
 */
@com.qualcomm.robotcore.eventloop.opmode.Autonomous(name = "Auto BIOBUZZ", group = "Auto", preselectTeleOp = "TeleOp BIOBUZZ")
public class AutoBiobuzz extends LinearOpMode {

    private enum Step {
        SHOOT_PRELOAD,
        DRIVE_TO_FLOWER, DEPLOY_RAMP, COLLECT, RAM, WIGGLE, BACK_OFF,
        DRIVE_TO_PARK, SHOOT_COLLECTED,
        DONE
    }

    private static final double SHOOT_TIMEOUT_SECONDS =
            RobotConfig.AUTO_PREPARE_SECONDS + RobotConfig.AUTO_FEED_SECONDS + RobotConfig.RECOVER_SECONDS + 1.0;

    private Robot robot;
    private final PoseController pose = new PoseController();
    private final ElapsedTime stepTimer = new ElapsedTime();
    private final ElapsedTime totalTimer = new ElapsedTime();
    private Step step = Step.DONE;
    private boolean usePose = false;
    private boolean startPoseSet = false;

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap);

        while (opModeInInit()) {
            robot.localizer.update();
            applyStartPose();
            telemetry.addData("Status", "Auto BIOBUZZ — robotul pe pozitia de start");
            telemetry.addData("Pinpoint", robot.localizer.status());
            if (!robot.localizer.isAvailable()) {
                telemetry.addLine("EROARE: Pinpoint lipsă - autonomia nu poate rula");
            }
            telemetry.addData("Poziție", "X:%.1f  Y:%.1f  H:%.1f°   (trebuie ~%.0f, %.0f, %.0f)",
                    robot.localizer.x(), robot.localizer.y(), robot.localizer.heading(),
                    RobotConfig.AUTO_START_X, RobotConfig.AUTO_START_Y, RobotConfig.AUTO_START_H);
            telemetry.addData("Shoot collected", RobotConfig.AUTO_SHOOT_COLLECTED);
            telemetry.update();
        }
        if (isStopRequested() || !robot.localizer.isAvailable()) return;

        // Daca s-a dat PLAY prea repede si Pinpoint-ul n-a terminat calibrarea, asteapta (pozitia de start se aplica atunci)
        ElapsedTime wait = new ElapsedTime();
        while (opModeIsActive() && !startPoseSet && wait.seconds() < 1.0) {
            robot.localizer.update();
            applyStartPose();
        }
        robot.localizer.update();

        totalTimer.reset();
        robot.shot.setTarget(RobotConfig.TARGET_X[RobotConfig.AUTO_TARGET_INDEX],
                RobotConfig.TARGET_Y[RobotConfig.AUTO_TARGET_INDEX]);
        enter(Step.SHOOT_PRELOAD);

        while (opModeIsActive()) {
            robot.update();
            runStep();

            // ---------- Comanda de drive ----------
            double forward = 0, strafe = 0, turn = 0;
            if (usePose) {
                pose.update(robot.localizer.x(), robot.localizer.y(), robot.localizer.heading());
                forward = pose.forward();
                strafe = pose.strafe();
                turn = pose.turn();
            }
            if (step == Step.RAM) {
                forward = RobotConfig.AUTO_RAM_POWER;   // impinge drept in floare
            }
            if (step == Step.WIGGLE) {
                // stanga-dreapta alternativ, cu o mica impingere spre floare
                boolean left = ((int) (stepTimer.seconds() / RobotConfig.AUTO_WIGGLE_PERIOD)) % 2 == 0;
                forward = RobotConfig.AUTO_WIGGLE_PUSH;
                turn = left ? -RobotConfig.AUTO_WIGGLE_TURN : RobotConfig.AUTO_WIGGLE_TURN;
            }
            if (robot.shot.controllingTurn()) turn = robot.shot.turnPower();
            robot.drivetrain.drive(forward, strafe, turn);

            // ---------- Telemetrie ----------
            telemetry.addData("Pas", step);
            telemetry.addData("Timp", "%.1f s  (pas: %.1f s)", totalTimer.seconds(), stepTimer.seconds());
            telemetry.addData("Poziție", "X:%.1f  Y:%.1f  H:%.1f°",
                    robot.localizer.x(), robot.localizer.y(), robot.localizer.heading());
            if (usePose) {
                telemetry.addData("Distanță rămasă", "%.1f in   eroare unghi %.1f°", pose.distance(), pose.headingError());
            }
            telemetry.addData("Tragere", "%s  (%s)  dist %.1f in  aim %.1f°",
                    robot.shot.state(), robot.shot.lastResult(), robot.shot.distance(), robot.shot.aimError());
            telemetry.addData("Rampă", robot.ramp.state());
            telemetry.update();
        }
        robot.drivetrain.stop();
    }

    // ---------------------------------------------------------------------
    // Intra intr-un pas nou
    // ---------------------------------------------------------------------
    private void enter(Step next) {
        step = next;
        stepTimer.reset();

        switch (next) {
            case SHOOT_PRELOAD:
                // fara rotire: asteapta doar flywheel-ul (viteza din ShotTable dupa distanta), apoi transferul
                stopPose();
                robot.shot.setTracking(false);
                robot.shot.setPreSpin(true);
                if (RobotConfig.AUTO_INTAKE_WHILE_FEEDING) robot.intake.command(Intake.State.INTAKING);
                robot.shot.request(RobotConfig.AUTO_PREPARE_SECONDS, RobotConfig.AUTO_FEED_SECONDS, true, false);
                break;

            case SHOOT_COLLECTED:
                // din parcare robotul nu priveste spre cos, deci aici auto-aim-ul il roteste
                stopPose();
                robot.shot.setTracking(true);
                robot.shot.setPreSpin(true);
                if (RobotConfig.AUTO_INTAKE_WHILE_FEEDING) robot.intake.command(Intake.State.INTAKING);
                robot.shot.request(RobotConfig.AUTO_PREPARE_SECONDS, RobotConfig.AUTO_FEED_SECONDS, true, true);
                break;

            case DRIVE_TO_FLOWER:
                robot.shot.setTracking(false);
                robot.shot.setPreSpin(false);
                robot.intake.command(Intake.State.OFF);
                robot.ramp.deploy();           // rampa jos imediat dupa tragere
                goTo(RobotConfig.AUTO_FLOWER_APPROACH_X, RobotConfig.AUTO_FLOWER_APPROACH_Y,
                        RobotConfig.AUTO_FLOWER_APPROACH_H, RobotConfig.MAX_DRIVE_POWER);
                break;

            case DEPLOY_RAMP:
                stopPose();
                robot.ramp.deploy();
                robot.intake.command(Intake.State.INTAKING);
                break;

            case COLLECT:
                robot.setAssistRequested(RobotConfig.AUTO_TRANSFER_ON_COLLECT);
                goTo(RobotConfig.AUTO_FLOWER_COLLECT_X, RobotConfig.AUTO_FLOWER_COLLECT_Y,
                        RobotConfig.AUTO_FLOWER_COLLECT_H, RobotConfig.AUTO_COLLECT_POWER);
                break;

            case RAM:
            case WIGGLE:
                stopPose();   // RAM si WIGGLE: drive-ul e comandat direct in bucla principala
                break;

            case BACK_OFF:
                // intake-ul ramane pornit cat se retrage, ca sa nu scape bile
                goTo(RobotConfig.AUTO_FLOWER_APPROACH_X, RobotConfig.AUTO_FLOWER_APPROACH_Y,
                        RobotConfig.AUTO_FLOWER_APPROACH_H, RobotConfig.COLLECT_POWER * 2);
                break;

            case DRIVE_TO_PARK: {
                robot.shot.cancel();
                robot.shot.setTracking(false);
                robot.intake.command(Intake.State.OFF);
                robot.setAssistRequested(false);
                robot.ramp.stow();
                boolean shoot = RobotConfig.AUTO_SHOOT_COLLECTED && !pastParkDeadline();
                robot.shot.setPreSpin(shoot);
                double h = shoot ? aimHeading(RobotConfig.AUTO_PARK_X, RobotConfig.AUTO_PARK_Y)
                        : RobotConfig.AUTO_PARK_H;
                goTo(RobotConfig.AUTO_PARK_X, RobotConfig.AUTO_PARK_Y, h, RobotConfig.MAX_DRIVE_POWER);
                break;
            }

            case DONE:
                stopPose();
                robot.shot.setTracking(false);
                robot.shot.setPreSpin(false);
                robot.intake.command(Intake.State.OFF);
                robot.setAssistRequested(false);
                robot.ramp.stow();
                break;
        }
    }

    // ---------------------------------------------------------------------
    // State machine
    // ---------------------------------------------------------------------
    private void runStep() {
        // Plasa de siguranta: daca se termina timpul, mergi direct la parcare
        if (robot.localizer.isReady()) {
            PoseStorage.save(robot.localizer.x(), robot.localizer.y(), robot.localizer.heading());
        }
        boolean parkingOrLater = step == Step.DRIVE_TO_PARK || step == Step.SHOOT_COLLECTED || step == Step.DONE;
        if (!parkingOrLater && pastParkDeadline()) {
            enter(Step.DRIVE_TO_PARK);
            return;
        }

        switch (step) {
            case SHOOT_PRELOAD:
                if (shotFinished()) enter(Step.DRIVE_TO_FLOWER);
                break;
            case DRIVE_TO_FLOWER:
                if (moveFinished()) enter(Step.DEPLOY_RAMP);
                break;
            case DEPLOY_RAMP:
                if (robot.ramp.state() == FlowerRamp.State.DEPLOYED
                        || stepTimer.seconds() > RobotConfig.AUTO_RAMP_TIMEOUT_SECONDS) {
                    enter(Step.COLLECT);
                }
                break;
            case COLLECT:
                if (pose.isDone() || stepTimer.seconds() > RobotConfig.AUTO_COLLECT_TIMEOUT_SECONDS) enter(Step.RAM);
                break;
            case RAM:
                if (stepTimer.seconds() >= RobotConfig.AUTO_RAM_SECONDS) enter(Step.WIGGLE);
                break;
            case WIGGLE:
                if (stepTimer.seconds() >= RobotConfig.AUTO_WIGGLE_SECONDS) enter(Step.BACK_OFF);
                break;
            case BACK_OFF:
                if (moveFinished()) enter(Step.DRIVE_TO_PARK);
                break;
            case DRIVE_TO_PARK:
                if (moveFinished()) {
                    boolean shoot = RobotConfig.AUTO_SHOOT_COLLECTED && !pastParkDeadline();
                    enter(shoot ? Step.SHOOT_COLLECTED : Step.DONE);
                }
                break;
            case SHOOT_COLLECTED:
                if (shotFinished()) enter(Step.DONE);
                break;
            case DONE:
                break;
        }
    }

    // ---------------------------------------------------------------------
    // Helpers
    // ---------------------------------------------------------------------

    /** Pune pozitia de start a autonomiei in Pinpoint, o singura data, dupa ce IMU-ul e calibrat. */
    private void applyStartPose() {
        if (startPoseSet || !robot.localizer.isReady()) return;
        robot.localizer.setPose(RobotConfig.AUTO_START_X, RobotConfig.AUTO_START_Y, RobotConfig.AUTO_START_H);
        robot.localizer.update();
        startPoseSet = true;
    }

    /** Heading-ul la care spatele robotului (tureta) priveste spre cosul ales, din punctul (x, y). */
    private static double aimHeading(double x, double y) {
        int i = RobotConfig.AUTO_TARGET_INDEX;
        double angle = Math.toDegrees(Math.atan2(RobotConfig.TARGET_Y[i] - y, RobotConfig.TARGET_X[i] - x));
        return AngleUnit.normalizeDegrees(angle - RobotConfig.SHOOTER_ANGLE_OFFSET_DEG);
    }

    private boolean pastParkDeadline() {
        return totalTimer.seconds() > RobotConfig.AUTO_PARK_BY_SECONDS;
    }

    private void goTo(double x, double y, double headingDeg, double maxPower) {
        pose.setTarget(x, y, headingDeg, maxPower);
        usePose = true;
    }

    private void stopPose() {
        usePose = false;
        pose.cancel();
    }

    private boolean moveFinished() {
        return pose.isDone() || stepTimer.seconds() > RobotConfig.AUTO_MOVE_TIMEOUT_SECONDS;
    }

    private boolean shotFinished() {
        if (!robot.shot.isActive()) return true;
        if (stepTimer.seconds() > SHOOT_TIMEOUT_SECONDS) {
            robot.shot.cancel();
            return true;
        }
        return false;
    }
}