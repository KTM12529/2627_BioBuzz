package org.firstinspires.ftc.teamcode.misc;

import com.acmerobotics.dashboard.config.Config;

@Config
public class RobotConfig {
    // Expo-коррекция стиков в телеопе
    public static double expo = 2.0;

    // Дедзона стика в телеопе
    public static double stickDeadzone = 0.05;

    // Число, на которое домножается скорость в телеопе
    public static double teleOpSpeed = 0.7;

    /** Угол, под которым "смотрит" оператор в field-фрейме (рад, CCW).
     *  0 = как начальная ориентация робота. */
    public static double driverDir = 0.0;

    /** Тип управления:
     *  true  = field-centric (стик в кадре оператора, вектор поворачивается),
     *  false = robot-centric (стик в кадре робота, без поворота). */
    public static boolean fieldCentric = false;

    public static final double CM_PER_INCH = 2.54;
    public static final double PINPOINT_RESOLUTION = 18.6256756258 * 4;
}