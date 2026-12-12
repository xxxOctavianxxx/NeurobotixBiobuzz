package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutoBase;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Autonomia 2 (acelasi start ca autonomia 1). Rampa e jos de dupa preload pana la parcare.
 *   preload -> floarea 1 -> (-26, 9) -> trage din (-54, -4.2) in cosul 1 (patrat)
 *   -> floarea 2 -> inapoi la (-54, -4.2), trage in cosul 1
 *   -> (-23, 38) -> (-3, 37) -> parcare (-3, 16)
 */
@Autonomous(name = "Auto BIOBUZZ 2 flori", group = "Auto", preselectTeleOp = "TeleOp BIOBUZZ")
public class AutoBiobuzz2 extends AutoBase {

    @Override
    protected double[] startPose() {
        return new double[]{ RobotConfig.AUTO_START_X, RobotConfig.AUTO_START_Y, RobotConfig.AUTO_START_H };
    }

    @Override
    protected double parkBySeconds() { return RobotConfig.AUTO2_PARK_BY_SECONDS; }

    @Override
    protected void buildSteps() {
        int t1 = RobotConfig.AUTO_TARGET_INDEX;          // preload: acelasi cos ca in autonomia 1
        int t2 = RobotConfig.AUTO2_SHOOT_TARGET_INDEX;   // din mijloc: cosul 1 (patrat)

        // 1. preload (rampa sus)
        double[] off = backFromStart(RobotConfig.AUTO_PULL_OFF_IN);
        driveToAim(off[0], off[1], t1, RobotConfig.MAX_DRIVE_POWER);
        shoot(t1);

        rampDown();   // rampa jos imediat dupa prima tragere, si ramane jos pana la parcare

        // 2. floarea 1 (retragere scurta, ca sa nu loveasca cosurile)
        collect(RobotConfig.AUTO_FLOWER_APPROACH_X, RobotConfig.AUTO_FLOWER_APPROACH_Y, RobotConfig.AUTO_FLOWER_APPROACH_H,
                RobotConfig.AUTO_FLOWER_COLLECT_X,  RobotConfig.AUTO_FLOWER_COLLECT_Y,  RobotConfig.AUTO_FLOWER_COLLECT_H,
                RobotConfig.AUTO2_WIGGLE_SECONDS, true, RobotConfig.AUTO2_BACKOFF_IN);

        // 3. prin punctul intermediar (flywheel-ul porneste de aici), apoi tragere din mijloc
        driveToShoot(RobotConfig.AUTO2_VIA_X, RobotConfig.AUTO2_VIA_Y, RobotConfig.AUTO2_VIA_H,
                t2, RobotConfig.MAX_DRIVE_POWER);
        driveToShoot(RobotConfig.AUTO2_SHOOT_X, RobotConfig.AUTO2_SHOOT_Y, RobotConfig.AUTO2_SHOOT_H,
                t2, RobotConfig.MAX_DRIVE_POWER);
        shoot(t2);

        // 4. floarea 2
        collect(RobotConfig.AUTO2_FLOWER_APPROACH_X, RobotConfig.AUTO2_FLOWER_APPROACH_Y, RobotConfig.AUTO2_FLOWER_APPROACH_H,
                RobotConfig.AUTO2_FLOWER_COLLECT_X,  RobotConfig.AUTO2_FLOWER_COLLECT_Y,  RobotConfig.AUTO2_FLOWER_COLLECT_H,
                RobotConfig.AUTO2_WIGGLE_SECONDS, true, RobotConfig.AUTO2_BACKOFF_IN);

        // 5. inapoi la punctul de tragere, in acelasi cos
        driveToShoot(RobotConfig.AUTO2_SHOOT_X, RobotConfig.AUTO2_SHOOT_Y, RobotConfig.AUTO2_SHOOT_H,
                t2, RobotConfig.MAX_DRIVE_POWER);
        shoot(t2);

        // 6. traseul spre parcare (aici se ridica rampa)
        driveTo(RobotConfig.AUTO2_WAYPOINT1_X, RobotConfig.AUTO2_WAYPOINT1_Y, RobotConfig.AUTO2_WAYPOINT1_H,
                RobotConfig.MAX_DRIVE_POWER);
        driveTo(RobotConfig.AUTO2_WAYPOINT2_X, RobotConfig.AUTO2_WAYPOINT2_Y, RobotConfig.AUTO2_WAYPOINT2_H,
                RobotConfig.MAX_DRIVE_POWER);
        park(RobotConfig.AUTO2_PARK_X, RobotConfig.AUTO2_PARK_Y, RobotConfig.AUTO2_PARK_H);
    }
}