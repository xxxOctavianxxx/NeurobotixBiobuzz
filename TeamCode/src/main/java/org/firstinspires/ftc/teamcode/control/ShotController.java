package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRamp;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/**
 * Secventa de tragere, state machine:
 *   IDLE -> PREPARING (aim + flywheel la viteza) -> FEEDING (transfer) -> RECOVERING -> IDLE
 *
 * In FEEDING transferul face pauza dupa fiecare minge: asteapta cel putin minPause secunde
 * si ca flywheel-ul sa fie din nou la viteza, stabil, inainte de urmatoarea.
 */
public class ShotController {
    public enum State { IDLE, PREPARING, FEEDING, RECOVERING }

    private final Localizer localizer;
    private final Flywheel flywheel;
    private final Transfer transfer;
    private final FlowerRamp ramp;

    private State state = State.IDLE;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime aimStableTimer = new ElapsedTime();

    private double targetX = 0.0, targetY = 0.0;
    private boolean targetConfigured = false;
    private boolean tracking = false;   // tinta blocata: rotatie continua spre stup
    private boolean preSpin = false;    // flywheel la viteza tabelului cat tinta e blocata

    private boolean autoAim = false, aimed = true, turnControl = false;
    private double distance = RobotConfig.DEFAULT_SHOT_DISTANCE_IN;
    private double aimError = 0.0;
    private ShotTable.Params params = ShotTable.lookup(RobotConfig.DEFAULT_SHOT_DISTANCE_IN);
    private ShotTable.Params lockedParams = params;
    private String lastResult = "-";

    // alimentare cu pauza intre mingi
    private boolean feedNow = false;      // transferul impinge acum (false = pauza intre mingi)
    private boolean feedGated = true;     // false la tragerea fortata (timeout): fara pauze
    private double feedAccum = 0.0;       // cat timp a impins efectiv
    private int shotsCounted = 0;         // cate pauze (adica mingi iesite) s-au detectat
    private final ElapsedTime feedDt = new ElapsedTime();
    private final ElapsedTime pauseTimer = new ElapsedTime();
    private final ElapsedTime resumeStableTimer = new ElapsedTime();

    // offset manual pentru calibrarea ShotTable din D-pad
    private double velocityOffset = 0.0;

    // filtru + histerezis + derivativ pentru rotatia de aim
    private double filteredErr = 0.0;
    private double aimRate = 0.0;
    private boolean filterInit = false;
    private boolean turnActive = false;

    // parametrii secventei curente (implicit cei din RobotConfig; Auto-ul ii suprascrie)
    private double prepareSeconds = RobotConfig.PREPARE_TIMEOUT_SECONDS;
    private double feedSeconds = RobotConfig.FEED_SECONDS;
    private double minPause = RobotConfig.FEED_MIN_PAUSE_SECONDS;
    private boolean feedOnTimeout = false;
    private boolean aimEnabled = true;

    public ShotController(Localizer localizer, Flywheel flywheel, Transfer transfer, FlowerRamp ramp) {
        this.localizer = localizer;
        this.flywheel = flywheel;
        this.transfer = transfer;
        this.ramp = ramp;
    }

    public void setTarget(double x, double y) {
        targetX = x;
        targetY = y;
        targetConfigured = !(x == 0.0 && y == 0.0);
    }

    public void setTracking(boolean on) { tracking = on; }

    public void setPreSpin(boolean on) { preSpin = on; }
    public boolean preSpin() { return preSpin; }

    public void adjustVelocityOffset(double delta) { velocityOffset += delta; }
    public void resetVelocityOffset() { velocityOffset = 0.0; }
    public double velocityOffset() { return velocityOffset; }
    public double targetVelocity() { return params.velocity; }

    /** TeleOp: parametrii din RobotConfig. */
    public void request() {
        request(RobotConfig.PREPARE_TIMEOUT_SECONDS, RobotConfig.FEED_SECONDS, false, true,
                RobotConfig.FEED_MIN_PAUSE_SECONDS);
    }

    public void request(double prepareSeconds, double feedSeconds, boolean feedOnTimeout, boolean aim) {
        request(prepareSeconds, feedSeconds, feedOnTimeout, aim, RobotConfig.FEED_MIN_PAUSE_SECONDS);
    }

    /**
     * Cere o tragere cu parametri proprii (folosit in autonomie).
     * @param feedSeconds   cat timp impinge EFECTIV transferul (fara pauzele dintre mingi)
     * @param feedOnTimeout true = daca dupa prepareSeconds nu e gata, trage oricum
     * @param aim           false = fara rotire/asteptare aim
     * @param minPause      pauza minima dupa fiecare minge, in secunde
     */
    public void request(double prepareSeconds, double feedSeconds, boolean feedOnTimeout, boolean aim,
                        double minPause) {
        if (state != State.IDLE) return;
        this.prepareSeconds = prepareSeconds;
        this.feedSeconds = feedSeconds;
        this.feedOnTimeout = feedOnTimeout;
        this.aimEnabled = aim;
        this.minPause = minPause;
        if (RobotConfig.RAMP_STOW_ON_SHOT) ramp.stow();
        state = State.PREPARING;
        stateTimer.reset();
        aimStableTimer.reset();
        lastResult = "in curs";
    }

    public void cancel() {
        if (state != State.IDLE) lastResult = "anulat";
        enterIdle();
    }

    private void enterIdle() {
        state = State.IDLE;
        turnControl = false;
        feedNow = false;
    }

    private void enterFeeding(boolean gated) {
        lockedParams = params;   // ingheata viteza
        state = State.FEEDING;
        stateTimer.reset();
        feedDt.reset();
        feedAccum = 0.0;
        shotsCounted = 0;
        feedNow = true;
        feedGated = gated;
    }

    public State state() { return state; }
    public boolean isActive() { return state != State.IDLE; }
    public boolean controllingTurn() { return turnControl; }
    public double aimError() { return aimError; }
    public double distance() { return distance; }
    public boolean isAimed() { return aimed; }
    public boolean targetConfigured() { return targetConfigured; }
    public boolean flywheelReady() { return flywheel.isReady(); }
    public String lastResult() { return lastResult; }
    /** true = transferul impinge acum; false in FEEDING = pauza intre mingi. */
    public boolean feeding() { return state == State.FEEDING && feedNow; }
    /** Cate mingi au iesit in tragerea curenta (dupa caderile de viteza detectate). */
    public int shotsCounted() { return shotsCounted; }

    /** Puterea de rotire ceruta de auto-aim (+ = sens orar). */
    public double turnPower() {
        if (!turnControl) {
            turnActive = false;
            return 0.0;
        }
        double err = filteredErr;
        double absErr = Math.abs(err);
        double tol = RobotConfig.AIM_TOLERANCE_DEG;

        // histerezis: porneste cand eroarea depaseste 2x toleranta, se opreste sub toleranta
        if (turnActive && absErr < tol) turnActive = false;
        else if (!turnActive && absErr > 2 * tol) turnActive = true;
        if (!turnActive) return 0.0;

        // P + D cu semn inversat pentru Drivetrain (turn + = sens orar)
        double turn = -(err * RobotConfig.KP_AIM + aimRate * RobotConfig.KD_AIM);

        // putere minima (frecarea statica): fara ea, la erori mici robotul nu se misca deloc
        if (Math.abs(turn) < RobotConfig.MIN_AIM_POWER) {
            turn = Math.signum(turn) * RobotConfig.MIN_AIM_POWER;
        }
        return Math.max(-RobotConfig.MAX_AIM_POWER, Math.min(RobotConfig.MAX_AIM_POWER, turn));
    }

    public void update() {
        // --- geometrie (INCH)
        if (localizer.isReady() && targetConfigured) {
            double dx = targetX - localizer.x();
            double dy = targetY - localizer.y();
            distance = Math.hypot(dx, dy);
            double angleToTarget = Math.toDegrees(Math.atan2(dy, dx))
                    - RobotConfig.SHOOTER_ANGLE_OFFSET_DEG
                    + RobotConfig.AIM_BIAS_DEG;
            aimError = AngleUnit.normalizeDegrees(angleToTarget - localizer.heading());
            autoAim = true;

            if (!filterInit) {
                filteredErr = aimError;
                aimRate = 0.0;
                filterInit = true;
            } else {
                double prev = filteredErr;
                filteredErr = AngleUnit.normalizeDegrees(
                        filteredErr + 0.5 * AngleUnit.normalizeDegrees(aimError - filteredErr));
                aimRate = AngleUnit.normalizeDegrees(filteredErr - prev);
            }
        } else {
            distance = RobotConfig.DEFAULT_SHOT_DISTANCE_IN;
            aimError = 0.0;
            autoAim = false;
            filterInit = false;
            aimRate = 0.0;
        }
        boolean tooClose = autoAim && distance < RobotConfig.MIN_AIM_DISTANCE_IN;
        boolean aimActive = autoAim && !tooClose;
        aimed = !aimActive || Math.abs(aimError) < RobotConfig.AIM_TOLERANCE_DEG;

        double baseVel = ShotTable.lookup(distance).velocity;
        params = new ShotTable.Params(Math.max(0.0, baseVel + velocityOffset));

        // --- state
        switch (state) {
            case IDLE: {
                turnControl = tracking && aimActive;
                flywheel.spinUp((preSpin || RobotConfig.FLYWHEEL_ALWAYS_AT_SPEED)
                        ? params.velocity : RobotConfig.FLYWHEEL_IDLE_VELOCITY);
                break;
            }
            case PREPARING: {
                turnControl = aimActive && aimEnabled;
                flywheel.spinUp(params.velocity);

                boolean aimedNow = aimed || !aimEnabled;
                if (!aimedNow) aimStableTimer.reset();
                boolean aimOk = aimedNow && (!aimEnabled
                        || aimStableTimer.seconds() >= RobotConfig.AIM_STABLE_SECONDS);

                if (aimOk && flywheel.isReady()) {
                    enterFeeding(true);
                } else if (stateTimer.seconds() > prepareSeconds) {
                    if (feedOnTimeout) {
                        lastResult = "tras (timeout, fortat)";
                        enterFeeding(false);   // flywheel-ul nu e la viteza: fara pauze
                    } else {
                        lastResult = "timeout (aim / flywheel)";
                        enterIdle();
                    }
                }
                break;
            }
            case FEEDING: {
                turnControl = aimActive && aimEnabled;
                flywheel.spinUp(lockedParams.velocity);

                double dt = feedDt.seconds();
                feedDt.reset();
                if (feedGated) {
                    double err = lockedParams.velocity - flywheel.velocity();   // + = prea incet
                    if (feedNow) {
                        if (err > RobotConfig.FEED_PAUSE_DROP) {
                            // a iesit o minge: pauza
                            feedNow = false;
                            shotsCounted++;
                            pauseTimer.reset();
                            resumeStableTimer.reset();
                        }
                    } else {
                        boolean recovered = Math.abs(err) < RobotConfig.FEED_RESUME_ERROR;
                        if (!recovered) resumeStableTimer.reset();
                        if (pauseTimer.seconds() >= minPause
                                && recovered
                                && resumeStableTimer.seconds() >= RobotConfig.FEED_RESUME_STABLE_SECONDS) {
                            feedNow = true;   // urmatoarea minge
                        }
                    }
                }
                if (feedNow) feedAccum += dt;

                double maxTotal = feedSeconds * RobotConfig.FEED_MAX_FACTOR + 3.0 * minPause;
                if (feedAccum >= feedSeconds || stateTimer.seconds() > maxTotal) {
                    feedNow = false;
                    state = State.RECOVERING;
                    stateTimer.reset();
                }
                break;
            }
            case RECOVERING: {
                turnControl = false;
                if (stateTimer.seconds() >= RobotConfig.RECOVER_SECONDS) {
                    if (lastResult.equals("in curs")) lastResult = "tras";
                    enterIdle();
                }
                break;
            }
        }

        transfer.setFeeding(state == State.FEEDING && feedNow);
    }
}