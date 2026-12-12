package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutoBase;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Autonomia 1: se dezlipeste de perete si trage preload-ul, ia din floare, parcheaza
 * (optional: trage si bilele colectate, din parcare).
 */
@Autonomous(name = "Auto BIOBUZZ", group = "Auto", preselectTeleOp = "TeleOp BIOBUZZ")
public class AutoBiobuzz extends AutoBase {

    @Override
    protected double[] startPose() {
        return new double[]{ RobotConfig.AUTO_START_X, RobotConfig.AUTO_START_Y, RobotConfig.AUTO_START_H };
    }

    @Override
    protected void buildSteps() {
        int t = RobotConfig.AUTO_TARGET_INDEX;

        // se departeaza de perete si se roteste spre cos in acelasi timp, apoi trage
        double[] off = backFromStart(RobotConfig.AUTO_PULL_OFF_IN);
        driveToAim(off[0], off[1], t, RobotConfig.MAX_DRIVE_POWER);
        shoot(t);

        collect(RobotConfig.AUTO_FLOWER_APPROACH_X, RobotConfig.AUTO_FLOWER_APPROACH_Y, RobotConfig.AUTO_FLOWER_APPROACH_H,
                RobotConfig.AUTO_FLOWER_COLLECT_X,  RobotConfig.AUTO_FLOWER_COLLECT_Y,  RobotConfig.AUTO_FLOWER_COLLECT_H,
                RobotConfig.AUTO_WIGGLE_SECONDS, false, -1);

        if (RobotConfig.AUTO_SHOOT_COLLECTED) {
            driveToAim(RobotConfig.AUTO_PARK_X, RobotConfig.AUTO_PARK_Y, t, RobotConfig.MAX_DRIVE_POWER);
            shoot(t);
        }

        park(RobotConfig.AUTO_PARK_X, RobotConfig.AUTO_PARK_Y, RobotConfig.AUTO_PARK_H);
    }
}