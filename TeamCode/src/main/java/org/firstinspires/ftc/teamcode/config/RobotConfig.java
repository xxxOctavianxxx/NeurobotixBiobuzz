package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 - pt debug wallahi — TOATE DISTANTELE DE TEREN SUNT IN INCH (exceptand offset-urile Pinpoint in mm).
 - Originea (0, 0) = coltul din stanga-jos al diagramei (+X dreapta, +Y sus).
 */
public final class RobotConfig {
    private RobotConfig() {}

    public static DcMotorSimple.Direction dir(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    // =====================================================================
    // decl hardware si config
    // =====================================================================
    public static final String LEFT_FRONT  = "leftFront";
    public static final String RIGHT_FRONT = "rightFront";
    public static final String LEFT_BACK   = "leftBack";
    public static final String RIGHT_BACK  = "rightBack";
    public static final String INTAKE      = "intake";
    public static final String TRANSFER    = "turret";
    public static final String FLYWHEEL    = "flywheel";
    public static final String HOOD_SERVO  = "hood";
    public static final String FLOWER_RAMP = "flowerRamp";
    public static final String STOPPER     = "stopper";
    public static final String PINPOINT    = "pinpoint";

    // =====================================================================
    // DRIVE (valori verificate pe robot)
    // =====================================================================
    public static final boolean LEFT_FRONT_REVERSED  = true;
    public static final boolean LEFT_BACK_REVERSED   = true;
    public static final boolean RIGHT_FRONT_REVERSED = false;
    public static final boolean RIGHT_BACK_REVERSED  = false;
    // daca inverseaza stefanut motoarele ca data trecuta
    public static final boolean RIGHT_SIDE_FRONT_BACK_SWAPPED = false;
    public static final double  STRAFE_MULTIPLIER = 1.1;
    public static final double  LEFT_TRIM  = 1.0;
    public static final double  RIGHT_TRIM = 1.0;
    // Field-centric: ce unghi al terenului inseamna "stick stanga in sus"
    // 0 = spre dreapta (+X), 90 = spre sus (+Y), 180 = spre stupuri (-X), -90 = spre jos (-Y)
    public static final double  FIELD_CENTRIC_ZERO_DEG = 0.0;
    public static final double SLOW_MODE_POWER = 0.4;
    public static final double NORMAL_POWER = 1.0;
    public enum DRIVE_MODE
    {
        ROBOT_CENTRIC,
        FIELD_CENTRIC
    }
    public static final DRIVE_MODE DEFAULT_DRIVE_MODE = DRIVE_MODE.FIELD_CENTRIC;
    public enum DRIVE_SPEED_LEVEL
    {
        NORMAL,
        SLOW_MODE
    }
    public static final DRIVE_SPEED_LEVEL DEFAULT_SPEED_LEVEL = DRIVE_SPEED_LEVEL.NORMAL;
    // =====================================================================
    // el pinpoint (offset-uri in mm fata de centrul robotului: stanga = +X, fata = +Y)
    // =====================================================================
    public static final double POD_X_OFFSET_MM = 0;
    public static final double POD_Y_OFFSET_MM = 0;
    public static final boolean POD_X_REVERSED  = true;    // la test, X mergea negativ inainte
    public static final boolean POD_Y_REVERSED  = false;

    // =====================================================================
    // TEREN & ZONE (INCH) — origine (0, 0) in coltul din STANGA-JOS
    // =====================================================================
    public static final double FIELD_WIDTH_IN  = 115.67;   // 2938 mm
    public static final double FIELD_HEIGHT_IN = 92.72;    // 2355 mm

    // Parcarea ALBASTRA (dreapta-jos: 590 x 590 mm)
    public static final double BLUE_PARK_X_MIN_IN    = 92.44;   // 2348 mm
    public static final double BLUE_PARK_X_MAX_IN    = 115.67;  // 2938 mm
    public static final double BLUE_PARK_Y_MIN_IN    = 0.0;     // 0 mm
    public static final double BLUE_PARK_Y_MAX_IN    = 23.23;   // 590 mm
    public static final double BLUE_PARK_CENTER_X_IN = 104.06;  // 2643 mm
    public static final double BLUE_PARK_CENTER_Y_IN = 11.61;   // 295 mm

    // Parcarea ROSIE (dreapta-sus: X 92.44..115.67, Y 69.49..92.72, centru 104.06, 81.10)

    // Pozitia de start (centrul parcarii albastre)
    public static final double START_X_IN        = BLUE_PARK_CENTER_X_IN; // 104.06 in
    public static final double START_Y_IN        = BLUE_PARK_CENTER_Y_IN; // 11.61 in
    public static final double START_HEADING_DEG = 0.0;                   // 0 = orientat spre +X (dreapta)

    // =====================================================================
    // Stupuri (INCH, relativ la coltul din stanga-jos).
    // Index 0 = stupul de jos (patrat), Index 1 = stupul de sus (cerc).
    // =====================================================================
    public static final double[] TARGET_X = { 5.81,  5.81  };   // 147.5 mm (centrul stupului)
    public static final double[] TARGET_Y = { 24.33, 67.83 };   // jos = 618 mm, sus = 1723 mm

    // =====================================================================
    // AUTO-AIM
    // =====================================================================
    // 0 = fata, 180 = spate, 90 = st, -90 = dr
    public static final double SHOOTER_ANGLE_OFFSET_DEG = 0.0;
    public static final double KD_AIM = 0.01;   // amortizare, creste daca depaseste tinta
    public static final double KP_AIM = 0.02;
    public static final double MIN_AIM_POWER       = 0.12;
    public static final double MAX_AIM_POWER       = 0.6;
    public static final double AIM_TOLERANCE_DEG   = 1.5;
    public static final double AIM_STABLE_SECONDS  = 0.15;  // cd inainte de tragere
    public static final double MIN_AIM_DISTANCE_IN = 2.0;   // lim angle (~5 cm)
    // fara pinpoint (shoot and pray)
    public static final double DEFAULT_SHOT_DISTANCE_IN = 45.0; // ~114.3 cm

    // =====================================================================
    // INTAKE
    // =====================================================================
    public static final boolean INTAKE_REVERSED  = false;
    public static final double  INTAKE_IN_POWER  = 1.0;
    public static final double  INTAKE_OUT_POWER = -1.0;

    // =====================================================================
    // TRANSFER
    // =====================================================================
    public static final boolean TRANSFER_REVERSED      = true;
    public static final double  TRANSFER_FEED_POWER    = 0.8;   // la tragere
    public static final double  TRANSFER_REVERSE_POWER = -0.8;  // la evacuare
    public static final double  TRANSFER_ASSIST_POWER  = 0.8;   // cu intake (R2), acelasi sens ca la tragere

    // =====================================================================
    // STOPPER (servo care opreste bilele spre tureta)
    // =====================================================================
    public static final boolean STOPPER_REVERSED   = false;
    public static final double  STOPPER_CLOSED_POS = 0.0;   // REGLEAZA: blocheaza
    public static final double  STOPPER_OPEN_POS   = 0.5;   // REGLEAZA: lasa sa treaca

    // =====================================================================
    // FLYWHEEL (control pe viteza, PID + feedforward)
    // =====================================================================
    public static final boolean FLYWHEEL_REVERSED = false;
    public static final double  FLYWHEEL_KF = 0.000255;
    public static final double  FLYWHEEL_KP = 0.0008;
    public static final double  FLYWHEEL_KI = 0.0;
    public static final double  FLYWHEEL_KD = 0.0;
    public static final double  FLYWHEEL_I_MAX = 0.3;
    public static final double  FLYWHEEL_IDLE_VELOCITY = 1000.0;  // viteza de repaus, ticks/s
    public static final double  FLYWHEEL_VELOCITY_TOLERANCE = 50.0;
    public static final double  FLYWHEEL_STABLE_SECONDS = 0.2;
    public static final double  FLYWHEEL_RETARGET_TOLERANCE = 50.0;

    // =====================================================================
    // HOOD
    // =====================================================================
    public static final double HOOD_START            = 0.5;
    public static final double HOOD_MIN              = 0.0;   // lim
    public static final double HOOD_MAX              = 1.0;
    public static final double HOOD_SPEED_PER_SECOND = 1.0;
    public static final double HOOD_SETTLE_SECONDS   = 0.15;
    public static final double HOOD_TOLERANCE        = 0.005;

    // =====================================================================
    // RAMPA DE LA FLOARE
    // =====================================================================
    public static final boolean RAMP_REVERSED          = false;
    public static final double  RAMP_STOWED_POS        = 0.0;  // ridicat
    public static final double  RAMP_DEPLOYED_POS      = 0.5;  // sub bile
    public static final double  RAMP_SPEED_PER_SECOND  = 2.0;
    public static final boolean RAMP_STOW_ON_SHOT      = false; // ridica la tragere

    // =====================================================================
    // SECVENTA DE TRAGERE
    // =====================================================================
    public static final double PREPARE_TIMEOUT_SECONDS = 3.5;  // delta t gen
    public static final double FEED_SECONDS            = 1.5;  // el feedo transfer
    public static final double RECOVER_SECONDS         = 0.3;
    // true dupa ce fac tabelul
    public static final boolean SHOT_TABLE_CALIBRATED  = false;

    // =====================================================================
    // AUTONOMIE (INCH — remasoara punctele fata de noua origine din stanga-jos!)
    // =====================================================================
    public static final double AUTO_SCORE_X = 50.0, AUTO_SCORE_Y = 24.0, AUTO_SCORE_H = 0.0;
    public static final double AUTO_FLOWER_APPROACH_X = 82.0, AUTO_FLOWER_APPROACH_Y = 12.0, AUTO_FLOWER_APPROACH_H = 90.0;
    public static final double AUTO_FLOWER_COLLECT_X  = 83.0, AUTO_FLOWER_COLLECT_Y  = 28.0, AUTO_FLOWER_COLLECT_H  = 90.0;
    public static final int     AUTO_TARGET_INDEX     = 0;      // care hive
    public static final boolean AUTO_SHOOT_COLLECTED  = true;   // go back
    public static final double  AUTO_INTAKE_EXTRA_SECONDS = 1.0;
    public static final double  AUTO_MOVE_TIMEOUT_SECONDS = 5.0;

    // Controlerul de pozitie (in INCH)
    public static final double KP_DRIVE        = 0.08;  // rescalat pt inch (0.05 in cm ~= 0.12 in inch)
    public static final double KP_TURN         = 0.03;
    public static final double MAX_DRIVE_POWER = 0.4;
    public static final double COLLECT_POWER   = 0.2;   // slow la polen
    public static final double MAX_TURN_POWER  = 0.5;
    public static final double MIN_DRIVE_POWER = 0.15;
    public static final double MIN_TURN_POWER  = 0.15;
    public static final double POS_TOLERANCE_IN      = 1.0;
    public static final double HEADING_TOLERANCE_DEG = 3.0;
}