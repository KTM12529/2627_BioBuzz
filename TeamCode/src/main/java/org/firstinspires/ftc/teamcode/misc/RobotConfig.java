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

    public static double intakeSpeed = 0.7;
    public static double sortingSpeed = 1;

    public static double shooterSpeedReachDelaySec = 0.2;

    // ==================== Пушка ====================

    /** Целевая мощность пушки (доля от MAX_VELOCITY), 0..1.
     *  0.56 — оптимальный подобранный режим. */

    /** Legacy-скорость пушки (доля от MAX_VELOCITY), 0..1.
     *  Оставлено для обратной совместимости — используется Shooter#start() без аргументов.
     *  В новых опмодах используйте {@link #shooterPowerFast} (телеоп)
     *  или {@link #shooterPowerSlow} (автоном). */
    public static double shooterPower = 0.43;

    /** «Быстрый» режим пушки — используется в телеопе. */
    public static double shooterPowerFast = 0.45;

    /** «Медленный» режим пушки — используется в автономе. */
    public static double shooterPowerSlow = 0.43;

    public static final double CM_PER_INCH = 2.54;
    public static final double PINPOINT_RESOLUTION = 18.6256756258 * 4;
    public static final double LOCKER_LOCK = 0.0;
    public static final double LOCKER_UNLOCK = 180.0 / (360.0 * 5.0);
    public static final double FLOWER_UP = 0.0;
    public static final double FLOWER_DOWN = 385.0 / (360.0 * 5.0);
}