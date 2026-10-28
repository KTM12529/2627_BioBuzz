package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

@Config
public class RobotConfig {
    public static double forwardP = 150.0, forwardI = 0, forwardD = 3, forwardA = 1.0;
    public static double strafeP = 0.2, strafeI = 0, strafeD = 0, strafeA = 1.0;
    public static double
            aprilTagRotP = 0.02,
            aprilTagRotI = 0,
            aprilTagRotD = 0.0002,
            aprilTagRotA = 1.0;
    public static double
            pollenRotP = 0.02,
            pollenRotI = 0,
            pollenRotD = 0.0002,
            pollenRotA = 1.0;
    public static double pollenV = 0.2;

    public static double targetTagHeightPx = 100;

    public static double expo = 2.0;

    public static final double POWER_DEADZONE = 0.05;
    public static final double K_MAX_SPEED = 0.8;

    public static double HAND_OPEN = 150.0;
    public static double HAND_CLOSED = 30.0;

    public static double HAND_PERIOD = 1.0;

    public static double HAND_THRESH = 10000.0;

    public static double CM_PER_INCH = 2.54;

    public static final String MOTOR_LF = "motor_lf";
    public static final String MOTOR_LR = "motor_lr";
    public static final String MOTOR_RF = "motor_rf";
    public static final String MOTOR_RR = "motor_rr";

    public static final String LIMELIGHT_NAME = "LimeLight3A";
    public static final int POLLEN_PIPELINE = 1;
}
