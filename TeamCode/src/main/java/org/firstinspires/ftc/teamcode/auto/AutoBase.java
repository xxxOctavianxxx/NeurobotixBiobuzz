package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.PoseStorage;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.PoseController;
import org.firstinspires.ftc.teamcode.control.ShotController;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRamp;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

import java.util.ArrayList;
import java.util.List;

/**
 * Baza pentru autonomii: o lista de pasi rulati unul dupa altul.
 * O autonomie noua = startPose() + buildSteps() cu driveTo / driveToAim / shoot / collect / park.
 * Dupa parkBySeconds() lasa tot si sare la pasul de parcare.
 */
public abstract class AutoBase extends LinearOpMode {

    protected interface Step {
        String name();
        void start();
        /** @return true cand pasul s-a terminat. */
        boolean update();
        default boolean isPark() { return false; }
    }

    private static final double SHOOT_TIMEOUT_SECONDS =
            RobotConfig.AUTO_PREPARE_SECONDS
                    + RobotConfig.AUTO_FEED_SECONDS * RobotConfig.FEED_MAX_FACTOR
                    + 3.0 * RobotConfig.AUTO_FEED_MIN_PAUSE_SECONDS
                    + RobotConfig.RECOVER_SECONDS + 1.0;

    protected Robot robot;
    private final PoseController pose = new PoseController();
    private final ElapsedTime stepTimer = new ElapsedTime();
    private final ElapsedTime totalTimer = new ElapsedTime();
    private final List<Step> steps = new ArrayList<>();
    private int index = -1;
    private boolean usePose = false;
    private boolean startPoseSet = false;
    private boolean parkForced = false;

    // comanda directa (RAM / WIGGLE), fara controler de pozitie
    private boolean useDirect = false;
    private double directForward = 0.0, directTurn = 0.0;

    /** {x, y, heading} la start, in acelasi sistem ca restul coordonatelor. */
    protected abstract double[] startPose();
    /** Adauga pasii, in ordine. */
    protected abstract void buildSteps();
    /** Dupa atatea secunde lasa tot si parcheaza. */
    protected double parkBySeconds() { return RobotConfig.AUTO_PARK_BY_SECONDS; }

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap);
        buildSteps();
        double[] s = startPose();

        while (opModeInInit()) {
            robot.localizer.update();
            applyStartPose();
            telemetry.addData("Pinpoint", robot.localizer.status());
            if (!robot.localizer.isAvailable()) {
                telemetry.addLine("EROARE: Pinpoint lipsa - autonomia nu poate rula");
            }
            telemetry.addData("Pozitie", "X:%.1f  Y:%.1f  H:%.1f°   (trebuie ~%.1f, %.1f, %.0f)",
                    robot.localizer.x(), robot.localizer.y(), robot.localizer.heading(), s[0], s[1], s[2]);
            telemetry.addData("Pasi", steps.size());
            telemetry.update();
        }
        if (isStopRequested() || !robot.localizer.isAvailable()) return;

        // daca s-a dat PLAY inainte ca Pinpoint-ul sa termine calibrarea
        ElapsedTime wait = new ElapsedTime();
        while (opModeIsActive() && !startPoseSet && wait.seconds() < 1.0) {
            robot.localizer.update();
            applyStartPose();
        }
        robot.localizer.update();

        totalTimer.reset();
        next();

        while (opModeIsActive()) {
            robot.update();
            if (robot.localizer.isReady()) {
                PoseStorage.save(robot.localizer.x(), robot.localizer.y(), robot.localizer.heading());
            }
            runSteps();

            double forward = 0, strafe = 0, turn = 0;
            if (usePose) {
                pose.update(robot.localizer.x(), robot.localizer.y(), robot.localizer.heading());
                forward = pose.forward();
                strafe = pose.strafe();
                turn = pose.turn();
            }
            if (useDirect) {
                forward = directForward;
                strafe = 0.0;
                turn = directTurn;
            }
            if (robot.shot.controllingTurn()) turn = robot.shot.turnPower();
            robot.drivetrain.drive(forward, strafe, turn);

            addTelemetry();
        }
        robot.drivetrain.stop();
    }

    // ================================================================ constructia pasilor

    /** Merge in (x, y) cu heading-ul dat. */
    protected void driveTo(double x, double y, double h, double power) {
        steps.add(new Drive(String.format("MERGE (%.0f, %.0f)", x, y), x, y, h, power, -1, false));
    }

    /** Merge in (x, y) cu shooter-ul spre cosul `target` (heading calculat, cu AIM_BIAS). Flywheel-ul porneste pe drum. */
    protected void driveToAim(double x, double y, int target, double power) {
        steps.add(new Drive(String.format("MERGE + TINTESTE (%.0f, %.0f)", x, y),
                x, y, aimHeading(x, y, target), power, target, false));
    }

    /** Merge in (x, y) cu heading-ul dat de tine, cu flywheel-ul pornit pe drum pentru cosul `target`. */
    protected void driveToShoot(double x, double y, double h, int target, double power) {
        steps.add(new Drive(String.format("MERGE spre tragere (%.0f, %.0f)", x, y), x, y, h, power, target, false));
    }

    /** Trage in cosul `target` (aim + flywheel, apoi alimentare cu pauze intre mingi). */
    protected void shoot(int target) { steps.add(new Shoot(target)); }

    /** Coboara rampa imediat (si o lasa jos pana o ridica parcarea sau collect cu keepRampDown = false). */
    protected void rampDown() {
        steps.add(new Instant("RAMPA JOS", () -> robot.ramp.deploy()));
    }

    /**
     * Colectare dintr-o floare: rampa jos, apropiere, intrare lenta, impingere, wiggle, retragere.
     * keepRampDown = rampa ramane jos dupa.
     * backOffIn:  < 0 = retragere pana la punctul de apropiere
     *             = 0 = fara retragere
     *             > 0 = retragere doar atatia inch in spate, de unde a ajuns
     */
    protected void collect(double ax, double ay, double ah, double cx, double cy, double ch,
                           double wiggleSeconds, final boolean keepRampDown, double backOffIn) {
        steps.add(new Instant("FLOARE: rampa jos", () -> {
            robot.shot.setTracking(false);
            robot.shot.setPreSpin(false);
            robot.intake.command(Intake.State.OFF);
            robot.ramp.deploy();
        }));
        steps.add(new Drive("FLOARE: apropiere", ax, ay, ah, RobotConfig.MAX_DRIVE_POWER, -1, false));
        steps.add(new WaitRamp());
        steps.add(new CollectIn(cx, cy, ch));
        steps.add(new Direct("FLOARE: impinge", RobotConfig.AUTO_RAM_SECONDS, false));
        steps.add(new Direct("FLOARE: wiggle", wiggleSeconds, true));
        if (backOffIn < 0) {
            steps.add(new Drive("FLOARE: retragere", ax, ay, ah, RobotConfig.COLLECT_POWER * 2, -1, false));
        } else if (backOffIn > 0) {
            steps.add(new BackOff(backOffIn));
        }
        steps.add(new Instant(keepRampDown ? "FLOARE: gata (rampa ramane jos)" : "FLOARE: gata", () -> {
            robot.intake.command(Intake.State.OFF);
            robot.setAssistRequested(false);
            if (!keepRampDown) robot.ramp.stow();
        }));
    }

    /** Parcare: opreste mecanismele, ridica rampa, merge in (x, y, h). Aici sare si parcarea fortata. */
    protected void park(double x, double y, double h) {
        steps.add(new Drive("PARCARE", x, y, h, RobotConfig.MAX_DRIVE_POWER, -1, true));
    }

    /** Punctul aflat la `dist` inch IN SPATELE pozitiei de start (pt dezlipirea de perete). */
    protected double[] backFromStart(double dist) {
        double[] s = startPose();
        double h = Math.toRadians(s[2]);
        return new double[]{ s[0] - dist * Math.cos(h), s[1] - dist * Math.sin(h) };
    }

    /** Heading-ul la care shooter-ul priveste spre cosul `target` din (x, y), cu corectia AIM_BIAS_DEG. */
    protected static double aimHeading(double x, double y, int target) {
        double angle = Math.toDegrees(Math.atan2(RobotConfig.TARGET_Y[target] - y, RobotConfig.TARGET_X[target] - x));
        return AngleUnit.normalizeDegrees(angle - RobotConfig.SHOOTER_ANGLE_OFFSET_DEG + RobotConfig.AIM_BIAS_DEG);
    }

    // ================================================================ rulare

    private void runSteps() {
        if (index >= steps.size()) return;

        // plasa de siguranta: daca se termina timpul, direct la parcare
        if (!parkForced && totalTimer.seconds() > parkBySeconds() && !steps.get(index).isPark()) {
            for (int i = index; i < steps.size(); i++) {
                if (steps.get(i).isPark()) {
                    parkForced = true;
                    index = i - 1;
                    next();
                    return;
                }
            }
        }

        if (steps.get(index).update()) next();
    }

    private void next() {
        index++;
        stepTimer.reset();
        useDirect = false;
        if (index < steps.size()) steps.get(index).start();
        else stopMechanisms();
    }

    private void stopMechanisms() {
        stopPose();
        useDirect = false;
        robot.shot.cancel();
        robot.shot.setTracking(false);
        robot.shot.setPreSpin(false);
        robot.intake.command(Intake.State.OFF);
        robot.setAssistRequested(false);
        robot.ramp.stow();
    }

    private void applyStartPose() {
        if (startPoseSet || !robot.localizer.isReady()) return;
        double[] s = startPose();
        robot.localizer.setPose(s[0], s[1], s[2]);
        robot.localizer.update();
        startPoseSet = true;
    }

    private void goTo(double x, double y, double h, double power) {
        pose.setTarget(x, y, h, power);
        usePose = true;
    }

    private void stopPose() {
        usePose = false;
        pose.cancel();
    }

    private void addTelemetry() {
        String n = index < steps.size() ? steps.get(index).name() : "GATA";
        telemetry.addData("Pas", "%d/%d  %s", Math.min(index + 1, steps.size()), steps.size(), n);
        telemetry.addData("Timp", "%.1f s  (pas: %.1f s)%s", totalTimer.seconds(), stepTimer.seconds(),
                parkForced ? "   PARCARE FORTATA" : "");
        telemetry.addData("Pozitie", "X:%.1f  Y:%.1f  H:%.1f°",
                robot.localizer.x(), robot.localizer.y(), robot.localizer.heading());
        if (usePose) {
            telemetry.addData("Distanta ramasa", "%.1f in   eroare unghi %.1f°", pose.distance(), pose.headingError());
        }
        telemetry.addData("Tragere", "%s%s  (%s)  dist %.1f in  aim %.1f°",
                robot.shot.state(),
                robot.shot.state() == ShotController.State.FEEDING ? (robot.shot.feeding() ? " impinge" : " pauza") : "",
                robot.shot.lastResult(), robot.shot.distance(), robot.shot.aimError());
        telemetry.addData("Mingi iesite", robot.shot.shotsCounted());
        telemetry.addData("Flywheel", "%s  reala %.0f ticks/s", robot.flywheel.state(), robot.flywheel.velocity());
        telemetry.addData("Transfer / Rampa", "%s / %s", robot.transfer.state(), robot.ramp.state());
        telemetry.update();
    }

    // ================================================================ pasi

    private class Drive implements Step {
        final String name;
        final double x, y, h, power;
        final int target;      // >= 0: flywheel-ul porneste pe drum pentru cosul asta
        final boolean park;

        Drive(String name, double x, double y, double h, double power, int target, boolean park) {
            this.name = name; this.x = x; this.y = y; this.h = h;
            this.power = power; this.target = target; this.park = park;
        }

        public String name()    { return name; }
        public boolean isPark() { return park; }

        public void start() {
            if (park) stopMechanisms();
            if (target >= 0) {
                robot.shot.setTarget(RobotConfig.TARGET_X[target], RobotConfig.TARGET_Y[target]);
                robot.shot.setPreSpin(true);
            }
            goTo(x, y, h, power);   // ramane activ si dupa: tine pozitia daca e impins
        }

        public boolean update() {
            return pose.isDone() || stepTimer.seconds() > RobotConfig.AUTO_MOVE_TIMEOUT_SECONDS;
        }
    }

    /** Retragere scurta, in linie dreapta inapoi, de unde e robotul acum. */
    private class BackOff implements Step {
        final double dist;
        BackOff(double dist) { this.dist = dist; }

        public String name() { return String.format("FLOARE: retragere %.0f in", dist); }

        public void start() {
            double h = robot.localizer.heading();
            double r = Math.toRadians(h);
            goTo(robot.localizer.x() - dist * Math.cos(r),
                    robot.localizer.y() - dist * Math.sin(r),
                    h, RobotConfig.COLLECT_POWER * 2);
        }

        public boolean update() {
            return pose.isDone() || stepTimer.seconds() > RobotConfig.AUTO_MOVE_TIMEOUT_SECONDS;
        }
    }

    private class Shoot implements Step {
        final int target;
        Shoot(int target) { this.target = target; }

        public String name() { return "TRAGE in cosul " + (target + 1); }

        public void start() {
            stopPose();   // rotatia o face aim-ul
            robot.shot.setTarget(RobotConfig.TARGET_X[target], RobotConfig.TARGET_Y[target]);
            robot.shot.setTracking(false);
            robot.shot.setPreSpin(true);
            robot.shot.request(RobotConfig.AUTO_PREPARE_SECONDS, RobotConfig.AUTO_FEED_SECONDS, true, true,
                    RobotConfig.AUTO_FEED_MIN_PAUSE_SECONDS);
        }

        public boolean update() {
            // intake-ul impinge doar cand impinge si transferul (nu in pauzele dintre mingi)
            if (RobotConfig.AUTO_INTAKE_WHILE_FEEDING) {
                robot.intake.command(robot.shot.feeding() ? Intake.State.INTAKING : Intake.State.OFF);
            }
            boolean done = !robot.shot.isActive();
            if (!done && stepTimer.seconds() > SHOOT_TIMEOUT_SECONDS) {
                robot.shot.cancel();
                done = true;
            }
            if (done) robot.intake.command(Intake.State.OFF);
            return done;
        }
    }

    private class WaitRamp implements Step {
        public String name() { return "FLOARE: asteapta rampa"; }
        public void start() {
            stopPose();
            robot.ramp.deploy();
            robot.intake.command(Intake.State.INTAKING);
        }
        public boolean update() {
            return robot.ramp.state() == FlowerRamp.State.DEPLOYED
                    || stepTimer.seconds() > RobotConfig.AUTO_RAMP_TIMEOUT_SECONDS;
        }
    }

    private class CollectIn implements Step {
        final double x, y, h;
        CollectIn(double x, double y, double h) { this.x = x; this.y = y; this.h = h; }

        public String name() { return "FLOARE: intra"; }
        public void start() {
            robot.setAssistRequested(RobotConfig.AUTO_TRANSFER_ON_COLLECT);   // lent, rampa e jos
            goTo(x, y, h, RobotConfig.AUTO_COLLECT_POWER);
        }
        public boolean update() {
            return pose.isDone() || stepTimer.seconds() > RobotConfig.AUTO_COLLECT_TIMEOUT_SECONDS;
        }
    }

    private class Direct implements Step {
        final String name;
        final double seconds;
        final boolean wiggle;
        Direct(String name, double seconds, boolean wiggle) { this.name = name; this.seconds = seconds; this.wiggle = wiggle; }

        public String name() { return name; }
        public void start() { stopPose(); }
        public boolean update() {
            useDirect = true;
            if (wiggle) {
                boolean left = ((int) (stepTimer.seconds() / RobotConfig.AUTO_WIGGLE_PERIOD)) % 2 == 0;
                directForward = RobotConfig.AUTO_WIGGLE_PUSH;
                directTurn = left ? -RobotConfig.AUTO_WIGGLE_TURN : RobotConfig.AUTO_WIGGLE_TURN;
            } else {
                directForward = RobotConfig.AUTO_RAM_POWER;
                directTurn = 0.0;
            }
            return stepTimer.seconds() >= seconds;
        }
    }

    private class Instant implements Step {
        final String name;
        final Runnable action;
        Instant(String name, Runnable action) { this.name = name; this.action = action; }
        public String name()    { return name; }
        public void start()     { action.run(); }
        public boolean update() { return true; }
    }
}