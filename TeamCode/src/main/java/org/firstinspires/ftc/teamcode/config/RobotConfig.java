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
    public static final String LEFT_FRONT  = "frontLeft";
    public static final String RIGHT_FRONT = "frontRight";
    public static final String LEFT_BACK   = "backLeft";
    public static final String RIGHT_BACK  = "backRight";
    public static final String INTAKE      = "intake";
    public static final String TRANSFER    = "turret";
    public static final String FLYWHEEL    = "flywheel";
    public static final String HOOD_SERVO  = "hood";
    public static final String FLOWER_RAMP = "flowerRamp";
    public static final String STOPPER     = "stopper";
    public static final String PINPOINT    = "pinpoint";
    public static final String  FLOWER_RAMP_2   = "flowerRamp2";   // numele din configuratia hub-ului
    public static final boolean RAMP2_REVERSED  = true;            // al doilea e montat in oglinda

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
    public static final double FIELD_CENTRIC_ZERO_DEG = 180.0;   // era 0.0

    // =====================================================================
    // el pinpoint (offset-uri in mm fata de centrul robotului: stanga = +X, fata = +Y)
    // =====================================================================
    public static final double POD_X_OFFSET_MM = -53.0;   // era 53.0
    public static final double POD_Y_OFFSET_MM = 56.0;    // era -56.0
    public static final boolean POD_X_REVERSED = false;   // era true
    public static final boolean POD_Y_REVERSED = true;    // era false

    // =====================================================================
    // TEREN & ZONE (INCH) — origine (0, 0) in coltul din STANGA-JOS
    // =====================================================================


    // Parcarea albastră (dreapta-jos), ~ 18 x 18 in în diagramă, de verificat
// Start: centrul robotului lipit de peretele din dreapta
// Pozitia de start (parcarea albastra), in sistemul TAU de coordonate (zero-ul tau din PoseReader)
    // Start = parcarea albastra
    public static final double START_X_IN        = 0.0;
    public static final double START_Y_IN        = 0.0;
    public static final double START_HEADING_DEG = 180.0;

    // Coordonatele la care se reseteaza odometria cand apesi OPTIONS in TeleOp
    public static final double RESET_X_IN        = -11.5;
    public static final double RESET_Y_IN        = -25.0;
    public static final double RESET_HEADING_DEG = 90.0;

    // Stupuri (coșurile albastre): index 0 = coș 1 (pătrat), index 1 = coș 2 (cerc)
    public static final double[] TARGET_X = { -50.0, -60.0 };
    public static final double[] TARGET_Y = {  30.0,  52.0 };


    // =====================================================================
    // AUTO-AIM
    // =====================================================================
    // 0 = fata, 180 = spate, 90 = st, -90 = dr

    public static final double SHOOTER_ANGLE_OFFSET_DEG = 180.0;   // era 0.0
    public static final double KD_AIM = 0.01;   // amortizare, creste daca depaseste tinta
    public static final double KP_AIM = 0.02;
    public static final double MIN_AIM_POWER       = 0.12;
    public static final double MAX_AIM_POWER       = 0.6;
    public static final double AIM_TOLERANCE_DEG   = 1.5;
    public static final double AIM_STABLE_SECONDS  = 0.15;  // cd inainte de tragere
    public static final double MIN_AIM_DISTANCE_IN = 2.0;   // lim angle (~5 cm)
    // Alimentare cu pauza: dupa fiecare minge flywheel-ul incetineste; transferul asteapta sa-si revina
    public static final double FEED_PAUSE_DROP   = 100.0;  // ticks/s sub tinta => pauza (a iesit o minge)
    public static final double FEED_RESUME_ERROR = 40.0;   // reporneste cand e din nou la +-40 de tinta
    public static final double FEED_MAX_FACTOR   = 2.5;    // tot feed-ul dureaza cel mult feedSeconds * 2.5
    // fara pinpoint (shoot and pray)
    public static final double DEFAULT_SHOT_DISTANCE_IN = 45.0; // ~114.3 cm
    // Corectie de tintire: hood-ul trimite mingea spre STANGA => tintim mai la DREAPTA.
    // Negativ = spre dreapta (sens orar, privind in directia tragerii), pozitiv = spre stanga.
    public static final double AIM_BIAS_DEG = -10.0;

    // =====================================================================
    // INTAKE
    // =====================================================================
    public static final boolean INTAKE_REVERSED  = true;
    public static final double  INTAKE_IN_POWER  = 1.0;
    public static final double  INTAKE_OUT_POWER = -1.0;

    // =====================================================================
    // TRANSFER
    // =====================================================================
    public static final boolean TRANSFER_REVERSED      = true;
    public static final double  TRANSFER_COLLECT_POWER = 0.5;   // cat rampa e jos (floare): mai incet, ca sa nu forteze gate-ul
    public static final double  TRANSFER_FEED_POWER    = 0.8;   // la tragere
    public static final double  TRANSFER_REVERSE_POWER = -0.8;  // la evacuare
    public static final double  TRANSFER_ASSIST_POWER  = 0.8;   // cu intake (R2), acelasi sens ca la tragere

    // =====================================================================
    // STOPPER (servo care opreste bilele spre tureta)
    // =====================================================================
    public static final boolean STOPPER_REVERSED   = false;
    public static final double  STOPPER_CLOSED_POS = 0.825;   // blochează
    public static final double  STOPPER_OPEN_POS   = 0.460;   // lasă să treacă, spre spate
    // inainte de urmatoarea minge, viteza flywheel-ului trebuie sa stea stabila atat
    public static final double FEED_RESUME_STABLE_SECONDS  = 0.1;
    public static final double FEED_MIN_PAUSE_SECONDS      = 0.0;   // TeleOp: pauza minima intre mingi
    public static final double AUTO_FEED_MIN_PAUSE_SECONDS = 0.8;   // autonomie: e timp, deci pauza mai lunga

    // =====================================================================
    // FLYWHEEL (control pe viteza, PID + feedforward)
    // =====================================================================
    public static final boolean FLYWHEEL_REVERSED = false;
    public static final double  FLYWHEEL_KF = 0.000255;
    public static final double  FLYWHEEL_KP = 0.0010;
    public static final double  FLYWHEEL_KI = 0.0;
    public static final double  FLYWHEEL_KD = 0.0;
    public static final double  FLYWHEEL_I_MAX = 0.3;
    public static final double  FLYWHEEL_IDLE_VELOCITY = 1000.0;  // viteza de repaus, ticks/s
    public static final double  FLYWHEEL_VELOCITY_TOLERANCE = 50.0;
    public static final double  FLYWHEEL_STABLE_SECONDS = 0.2;
    public static final double  FLYWHEEL_RETARGET_TOLERANCE = 50.0;
    public static final double  FLYWHEEL_NOMINAL_VOLTAGE = 12.5;   // tensiunea la care s-a reglat FLYWHEEL_KF
    public static final double  TRANSFER_INTAKE_POWER   = 0.3;   // cu L2 (intake): transferul trage usor bilele
    public static final double  TRANSFER_SHOOT_POWER    = 1.0;   // tracking + R2 = tragere manuala
    public static final boolean SHOOT_WAIT_FOR_FLYWHEEL = true;  // la tragere, impinge doar cand flywheel-ul e la viteza
    public static final boolean FLYWHEEL_ALWAYS_AT_SPEED = true;  // fara viteza de repaus: mereu la viteza din ShotTable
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
    public static final double  RAMP_STOWED_POS        = 0.1;  // ridicat
    public static final double  RAMP_DEPLOYED_POS      = 0.5;  // sub bile
    public static final double  RAMP_SPEED_PER_SECOND  = 2.0;
    public static final boolean RAMP_STOW_ON_SHOT      = false; // ridica la tragere

    // =====================================================================
    // SECVENTA DE TRAGERE
    // =====================================================================
    public static final double PREPARE_TIMEOUT_SECONDS = 3.5;  // delta t gen
    public static final double FEED_SECONDS            = 1.5;  // el feedo transfer
    public static final double RECOVER_SECONDS         = 0.3;
    public static final double AUTO2_BACKOFF_IN = 6.0;   // cat se retrage din floare (nu pana la punctul de apropiere)

    // true dupa ce fac tabelul
    public static final boolean SHOT_TABLE_CALIBRATED  = true;

    // =====================================================================
    // AUTONOMIE (INCH, acelasi sistem ca TARGET_X/Y si PoseReader:
    // originea = marginea parcarii albastre dinspre peretele de jos, axele ca in diagrama:
    //   +X = dreapta, +Y = sus, heading 0 = spre dreapta, 90 = sus, -90 = jos)
    // Terenul e simetric prin rotatie => ACELEASI valori merg si la ROSU, daca robotul
    // porneste din pozitia simetrica (rotita 180 grade fata de centrul terenului).
    // =====================================================================
    public static final int     AUTO_TARGET_INDEX = 1;          // 1 = cosul de SUS albastru (cerc)

    // Pozitia de start a autonomiei (se aplica in Pinpoint la INIT).
    // Intake-ul lipit de peretele de sus => robotul priveste in SUS = heading 90,
    // iar tureta (spatele) priveste in jos, direct spre cosul de sus. Preload-ul se trage de aici, fara rotire.
    public static final double AUTO_START_X = -61.7, AUTO_START_Y = 100.4, AUTO_START_H = 90.0;

    // Floarea de langa peretele din dreapta. Robotul vine cu FATA (intake) spre perete.
    public static final double AUTO_FLOWER_APPROACH_X = -32.0, AUTO_FLOWER_APPROACH_Y =70.0, AUTO_FLOWER_APPROACH_H = 0.0;
    public static final double AUTO_FLOWER_COLLECT_X  = -17.5, AUTO_FLOWER_COLLECT_Y  = 71.0, AUTO_FLOWER_COLLECT_H  = 0.0;

    // Wiggle in floare (rotiri scurte stanga-dreapta, cu o mica impingere in fata), ca sa intre bilele
    public static final double AUTO_WIGGLE_SECONDS = 3;   // cat dureaza tot wiggle-ul
    public static final double AUTO_WIGGLE_PERIOD  = 0.25;  // cat tine o rotire intr-o parte
    public static final double AUTO_WIGGLE_TURN    = 0.25;  // putere rotire
    public static final double AUTO_WIGGLE_PUSH    = 0.25;  // putere spre floare in timpul wiggle-ului

    // Intrarea in floare: mai tare, ca sa deplaseze bilele
    public static final double AUTO_COLLECT_POWER           = 0.2;   // pana la punctul COLLECT (inainte era COLLECT_POWER = 0.2)
    public static final double AUTO_COLLECT_TIMEOUT_SECONDS = 5.0;   // daca se blocheaza in floare, nu mai asteapta
    public static final double AUTO_RAM_POWER               = 0.5;   // impingere in fata, fara controler, dupa ce ajunge
    public static final double AUTO_RAM_SECONDS             = 0.4;
    // Start: fata e lipita de perete => intai se departeaza (inapoi), abia apoi se roteste spre cos
    public static final double AUTO_PULL_OFF_IN = 4.0;

    // ---------------- AUTONOMIE 2 (doua flori)
    // punct intermediar dupa floarea 1, inainte de punctul de tragere (ocoleste cosurile)
    public static final double AUTO2_VIA_X = -26.0, AUTO2_VIA_Y = 9.0, AUTO2_VIA_H = 90.0;
    public static final int    AUTO2_SHOOT_TARGET_INDEX = 0;   // din punctul de la mijloc se trage in cosul de jos
    public static final double AUTO2_SHOOT_X = -54.0, AUTO2_SHOOT_Y = -7.2, AUTO2_SHOOT_H = -108.0;   // H include AIM_BIAS
    public static final double AUTO2_FLOWER_APPROACH_X = -40.0, AUTO2_FLOWER_APPROACH_Y = -4.0, AUTO2_FLOWER_APPROACH_H = -90.0;
    public static final double AUTO2_FLOWER_COLLECT_X  = -40.0, AUTO2_FLOWER_COLLECT_Y  = -8.6, AUTO2_FLOWER_COLLECT_H  = -90.0;
    public static final double AUTO2_WAYPOINT1_X = -23.0, AUTO2_WAYPOINT1_Y = 38.0, AUTO2_WAYPOINT1_H = -90.0;
    public static final double AUTO2_WAYPOINT2_X =  -3.0, AUTO2_WAYPOINT2_Y = 37.0, AUTO2_WAYPOINT2_H = -90.0;
    public static final double AUTO2_PARK_X = -3.0, AUTO2_PARK_Y = 16.0, AUTO2_PARK_H = -90.0;
    public static final double AUTO2_WIGGLE_SECONDS  = 1.5;    // mai scurt: are doua flori de facut
    public static final double AUTO2_PARK_BY_SECONDS = 26.0;

    // Tragere in autonomie
    public static final double  AUTO_PREPARE_SECONDS      = 3.0;   // asteapta flywheel-ul sa ajunga la viteza; dupa atat trage oricum
    public static final double  AUTO_FEED_SECONDS         = 2.0;   // cat merge transferul ca sa duca toate cele 4 bile la flywheel
    public static final boolean AUTO_INTAKE_WHILE_FEEDING = true;  // intake-ul impinge si el ultima bila spre transfer

    // Parcare (rampa sus). Heading 90 = intake-ul in sus, tureta in jos (la fel ca la start)
    public static final double AUTO_PARK_X = -10.0, AUTO_PARK_Y = 16.0, AUTO_PARK_H = 90.0;

    public static final boolean AUTO_SHOOT_COLLECTED       = false; // true = trage si bilele colectate, din parcare
    public static final boolean AUTO_TRANSFER_ON_COLLECT   = true;  // transferul impinge bilele spre stopper cat colecteaza (ca R2)
    public static final double  AUTO_RAMP_TIMEOUT_SECONDS  = 1.0;   // asteptare max. sa coboare rampa
    public static final double  AUTO_MOVE_TIMEOUT_SECONDS  = 5.0;
    public static final double  AUTO_PARK_BY_SECONDS       = 22.0;  // dupa atatea secunde lasa tot si mergi la parcare

    // Controlerul de pozitie (in INCH)

    // Mentinere heading: cand stick-ul drept e liber, robotul isi tine unghiul (contra rotirii la strafe)
    public static final double HEADING_HOLD_KP    = 0.02;   // putere per grad
    public static final double HEADING_HOLD_MAX   = 0.3;
    public static final double HEADING_HOLD_DELAY = 0.25;   // s dupa ce lasi stick-ul, se fixeaza unghiul
    public static final double TURN_DEADBAND      = 0.05;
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