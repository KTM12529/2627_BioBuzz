package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

@Config
public class RobotConfig {
//    public static double forwardP = 100.0, forwardI = 0, forwardD = 0;
    public static double forwardP = 150.0, forwardI = 0, forwardD = 3, forwardA = 1.0;
    public static double strafeP = 0.2, strafeI = 0, strafeD = 0, strafeA = 1.0;
//    public static double rotP = 0.02, rotI = 0, rotD = 0;
    public static double rotP = 0.02, rotI = 0, rotD = 0.0002, rotA = 1.0;

    public static double targetTagHeightPx = 100;
}
