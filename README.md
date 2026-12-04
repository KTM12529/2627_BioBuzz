# KTM Codebase

Код робота команды **KTM** для [FIRST Tech Challenge](https://www.firstinspires.org/robotics/ftc), сезон 2026–27.
Репозиторий основан на стандартном **FTC Robot Controller SDK 11.1**; весь командный код находится в `TeamCode/`.

**Что умеет робот:**

- Шасси на 4 мотора (меканум) с одометрией **goBILDA Pinpoint**: управление скоростью (P/V/S) и каскадное управление позицией (`goToPoint`).
- Пушка из двух моторов с регулятором скорости (feedforward + P) и определением «раскрутилась».
- Intake, сортировка и запирающая заслонка (locker).
- Основной телеоп `Full TeleOp` с кнопкой авто-стрельбы из заданной точки.
- Автоном «стрельба и парковка» и запасной автоном «просто вперёд».
- Все коэффициенты и точки настраиваются из **FTC Dashboard** без перепрошивки.

---

## Содержание

1. [Структура репозитория](#структура-репозитория)
2. [Сборка и запуск](#сборка-и-запуск)
3. [Конфигурация оборудования](#конфигурация-оборудования)
4. [OpMode'ы](#opmodeы)
5. [Управление в Full TeleOp](#управление-в-full-teleop)
6. [Автономы](#автономы)
7. [Модули](#модули)
8. [Настройка через FTC Dashboard](#настройка-через-ftc-dashboard)
9. [Соглашения](#соглашения)
10. [Особенности и ограничения](#особенности-и-ограничения)

---

## Структура репозитория

```
.
├── FtcRobotController/          # стандартный модуль SDK (не редактируем)
└── TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
    ├── misc/
    │   ├── RobotConfig.java         # общие @Config-параметры и константы
    │   ├── Util.java                # stick (deadzone + expo), rotateVector, applyControlFrame, normalizeAngle
    │   ├── VelocityRamp.java        # плавный разгон/торможение (fwd, rgt, rot)
    │   ├── LowPassFilter.java       # экспоненциальное сглаживание (EMA)
    │   └── TimeMovingAverage.java   # скользящее среднее по временному окну
    ├── modules/
    │   ├── Robot.java               # обёртка над всеми системами робота
    │   ├── Movement.java            # шасси: скорость (P/V/S) + позиционный каскад
    │   └── Shooter.java             # пушка: два мотора, контур по скорости
    └── opmodes/
        ├── FullTeleOp.java          # основной телеоп (всё железо + авто-стрельба)
        ├── TeleOp.java              # телеоп только для шасси
        ├── AutoShootPark.java       # автоном: стрельба и парковка
        ├── SimpleAuto.java          # автоном: ехать вперёд по таймеру
        ├── MovementDebug.java       # отладка движения по точкам
        ├── ShooterTest.java         # настройка пушки
        ├── DeviceTest.java          # ручная проверка каждого мотора и серво
        ├── DriverCentric.java       # эксперимент (@Disabled)
        └── AprilTag.java            # пример Limelight 3A (@Disabled)
```

## Сборка и запуск

**Требования**

- Android Studio с поддержкой Android Gradle Plugin 8.7.0 (Ladybug 2024.2.1 и новее).
- Gradle 8.9 (скачивается через wrapper), Java 8 source/target level.
- Зависимости SDK `11.1.0`, [FTC Dashboard](https://github.com/acmerobotics/ftc-dashboard) `0.6.0` (репозиторий `maven.brott.dev`).

**Шаги**

1. Склонируйте репозиторий и откройте корневую папку в Android Studio.
2. Дождитесь синхронизации Gradle.
3. Подключитесь к Control Hub (USB или Wi-Fi) и нажмите **Run** для модуля `TeamCode`.
4. Для Dashboard подключитесь к Wi-Fi Control Hub и откройте `http://192.168.43.1:8080/dash`.

## Конфигурация оборудования

Имена устройств в конфигурации Robot Controller должны совпадать с таблицей.

| Имя                                            | Тип                     | Назначение                                                               |
|------------------------------------------------|-------------------------|--------------------------------------------------------------------------|
| `motor_lf`, `motor_lr`, `motor_rf`, `motor_rr` | `DcMotorEx`             | колёса; `lf`/`lr` — `REVERSE`, `rf`/`rr` — `FORWARD`                     |
| `pinpoint`                                     | `GoBildaPinpointDriver` | одометрия                                                                |
| `shooter`, `shooter2`                          | `DcMotorEx`             | два мотора пушки (вращаются в противоход); скорость читается с `shooter` |
| `intake_motor`                                 | `DcMotorEx`             | intake                                                                   |
| `sorting_motor`                                | `DcMotorEx`             | сортировка / подача в пушку                                              |
| `locker`                                       | `Servo`                 | заслонка: закрыта `0.0`, открыта `0.1`                                   |
| `intake_servo`                                 | `Servo`                 | заведён в `Robot`, методов управления пока нет                           |
| `flower_servo`                                 | `Servo`                 | заведён в `Robot`, методов управления пока нет                           |
| `LimeLight3A`                                  | `Limelight3A`           | нужен только для `AprilTag` (`@Disabled`)                                |

> [!IMPORTANT]
> Конструктор `Robot` запрашивает **все** устройства из таблицы (кроме Limelight). Если какого-то нет в конфигурации, `Full TeleOp`, автономы и `ShooterTest` упадут при INIT.
> `TeleOp` и `Movement debug` используют только `Movement` — им нужны моторы шасси и `pinpoint`.

Серво работают в диапазоне 5 оборотов (1800°), позиции в коде — это градусы / 1800.

## OpMode'ы

| Название в Driver Station | Класс           | Тип        | Описание                                                    |
|---------------------------|-----------------|------------|-------------------------------------------------------------|
| **Full TeleOp**           | `FullTeleOp`    | TeleOp     | основной телеоп: езда, intake, пушка, авто-стрельба по `X`  |
| **TeleOp**                | `TeleOp`        | TeleOp     | только езда (стики + `VelocityRamp`)                        |
| **Auto: Shoot & Park**    | `AutoShootPark` | Autonomous | поехать на точку, выстрелить, уехать на парковку            |
| **Auto: Simple Forward**  | `SimpleAuto`    | Autonomous | ехать вперёд по таймеру, без одометрии                      |
| **Movement debug**        | `MovementDebug` | Debug      | запоминание точек и езда к ним                              |
| **ShooterTest**           | `ShooterTest`   | Test       | подбор параметров пушки (`A` — старт, `B` — стоп)           |
| **Device test**           | `DeviceTest`    | Test       | ручное управление каждым мотором и серво через Dashboard    |
| Driver-centric TeleOp     | `DriverCentric` | TeleOp     | `@Disabled`, экспериментальный                              |
| AprilTag Telemetry        | `AprilTag`      | Test       | `@Disabled`, пример Limelight 3A                            |

## Управление в Full TeleOp

Геймпад 1.

| Элемент            | Действие                                                                                              |
|--------------------|-------------------------------------------------------------------------------------------------------|
| Левый стик         | движение                                                                                              |
| Правый стик (X)    | поворот                                                                                               |
| **RT**             | переключатель intake (игнорируется, пока зажаты `LB` или `LT`)                                        |
| **LB** (удержание) | раскрутка пушки на `shooterPowerFast` + intake; когда скорость достигнута — включаются sorting и unlock |
| **LT** (удержание) | реверс intake и sorting, заслонка открыта, пушка выключена; приоритет над остальными кнопками         |
| **X** (удержание)  | **авто-стрельба** (см. ниже)                                                                          |

**Авто-стрельба (`X`).** Полностью перехватывает управление:

1. `DRIVING` — едет в точку `AutoShootPark.SHOOT_X / SHOOT_Y / SHOOT_YAW`.
2. `SPINNING` — держит позицию и раскручивает пушку на `shooterPowerSlow`.
3. `SHOOTING` — подаёт мячи (intake + sorting + unlock); при просадке оборотов подача отключается, заслонка закрывается.

После отпускания `X` пушка останавливается и управление возвращается оператору.

Телеметрия идёт в FTC Dashboard; при работающей пушке выводятся `velocity`, `targetVel`, `thresholdVel` — их удобно смотреть на графике.

## Автономы

### `Auto: Shoot & Park`

Конечный автомат:

`DRIVE_TO_SHOOT` → `SPIN_UP` → `SHOOTING` → `DRIVE_TO_MID` → `DRIVE_TO_PARK` → `DONE`

- При INIT вызывается `resetPinpoint()`: **текущее положение робота становится началом координат `(0, 0, 0)`**.
- Стрельба длится `SHOOT_DURATION_SEC` после того, как пушка достигла скорости.
- В состоянии `DONE` робот удерживает позицию парковки.

Точки (метры, метры, радианы CCW), значения по умолчанию из кода:

| Точка | X        | Y        | Yaw | Параметры                         |
|-------|----------|----------|-----|-----------------------------------|
| SHOOT | `-0.20`  | `0.0`    | `0` | `SHOOT_X`, `SHOOT_Y`, `SHOOT_YAW` |
| MID   | `-0.635` | `-0.855` | `0` | `MID_X`, `MID_Y`, `MID_YAW`       |
| PARK  | `-2.0`   | `-1.176` | `0` | `PARK_X`, `PARK_Y`, `PARK_YAW`    |

`SHOOT_DURATION_SEC = 5.0`. Все значения меняются в Dashboard.

### `Auto: Simple Forward`

Запасной вариант: `driveRaw` вперёд с мощностью `DRIVE_POWER = 0.5` в течение `DRIVE_TIME_S = 0.5` с, затем остановка. Одометрия не используется.

---

## Модули

### `Robot`

Единая точка доступа ко всем системам:

```java
Robot robot = new Robot(hardwareMap);   // внутри вызывает movement.setPinpoint(...)

robot.movement   // шасси
robot.shooter    // пушка

robot.intakeOn() / intakeReverse() / intakeOff();
robot.sortingOn() / sortingReverse() / sortingOff();
robot.lock() / unlock();
robot.stopAll();                        // шасси, intake, пушка, sorting в ноль
```

Мощности берутся из `RobotConfig.intakeSpeed` и `RobotConfig.sortingSpeed`. Конструктор переводит всё в безопасное стартовое состояние (intake выключен, заслонка закрыта, пушка остановлена).

### `Movement`

Управление шасси через `DcMotorEx` и одометрию Pinpoint. Два уровня.

**1. Управление скоростью**

```java
movement.driveVel(double forward, double right, double rotation);
// входы в [-1..1]; rotation > 0 = по часовой
```

По каждой оси: `P·(цель − текущая скорость) + V·вход + S·tanh(вход / 0.05)`. Параметры (`public static`, `@Config`):

| Ось  | P      | V | S       | MAX_VEL     |
|------|--------|---|---------|-------------|
| fwd  | `0.5`  | 1 | `0.04`  | `1.4` м/с   |
| side | `0.5`  | 1 | `0.06`  | `1.4` м/с   |
| rot  | `0.05` | 1 | `0.043` | `6.0` рад/с |

`normalizeWheels = true` — если после смешивания какое-то колесо выходит за 1, все четыре масштабируются пропорционально.

**2. Каскадное управление позицией**

```java
boolean done = movement.goToPoint(x_m, y_m, yawRadCCW);
```

Внешний P по позиции и углу даёт желаемые локальные скорости, которые уходят в `driveVel`. Возвращает `true`, когда ошибка меньше допусков.

| Параметр | Значение | Смысл                  |
|----------|----------|------------------------|
| `posP`   | `3.0`    | м/с на метр ошибки     |
| `yawP`   | `4.0`    | рад/с на радиан ошибки |
| `posTol` | `0.02` м | допуск по позиции      |
| `yawTol` | `2°`     | допуск по углу         |

**Вспомогательное**

```java
movement.atTarget(x, y, yawCCW);     // проверка достижения
movement.distanceTo(x, y);           // расстояние до точки, м
movement.getPose();                  // Pose2D от Pinpoint
movement.updatePinpoint();           // pinpoint.update()
movement.resetPinpoint();            // обнулить позицию и IMU
movement.driveRaw(f, r, rot, norm);  // мощность на колёса напрямую, без регуляторов
movement.stop();
```

**Настройка Pinpoint** (в `setPinpoint()`): смещения `(-100 мм, 0)`, разрешение энкодеров `RobotConfig.PINPOINT_RESOLUTION`, направления энкодеров — X `REVERSED`, Y `FORWARD`.

### `Shooter`

Пушка из двух моторов (`shooter`, `shooter2`) в противоходе. Целевая скорость задаётся **долей от `MAX_VELOCITY`**, поэтому смена `MAX_VELOCITY` в Dashboard сразу сдвигает цель.

```java
robot.shooter.start(RobotConfig.shooterPowerFast);  // доля 0..1
robot.shooter.update();                             // вызывать КАЖДЫЙ тик
if (robot.shooter.reachedSpeed()) { /* можно подавать мячи */ }
robot.shooter.setTargetPower(0.5);                  // сменить цель на лету
robot.shooter.stop();
```

Закон управления в `update()`:

- если отставание от цели больше `velocityTol` — полная мощность (`1.0`);
- иначе — `мощность = ff + kP · (ошибка / MAX_VELOCITY)`, где `ff = цель / MAX_VELOCITY`.

`reachedSpeed()` возвращает `true`, когда отставание держится меньше `velocityTol` дольше `RobotConfig.shooterSpeedReachDelaySec`.

| Параметр       | Значение       | Смысл                               |
|----------------|----------------|-------------------------------------|
| `kP`           | `10.0`         | коэффициент по нормированной ошибке |
| `MAX_VELOCITY` | `2440` ticks/s | скорость при полной мощности        |
| `velocityTol`  | `50` ticks/s   | допуск по скорости                  |

Для телеметрии: `getVelocity()`, `getTargetVelocity()`, `getThresholdVelocity()`, `isRunning()`.

### `RobotConfig` (`misc`)

Общие параметры, редактируются из Dashboard:

| Параметр                    | По умолчанию | Смысл                                                      |
|-----------------------------|--------------|------------------------------------------------------------|
| `expo`                      | `2.0`        | степень экспоненты стика                                   |
| `stickDeadzone`             | `0.05`       | мёртвая зона стика                                         |
| `teleOpSpeed`               | `1`          | общий множитель скорости в телеопах                        |
| `driverDir`                 | `0.0`        | куда «смотрит» оператор в field-фрейме (рад, CCW)          |
| `fieldCentric`              | `false`      | `true` — field-centric, `false` — robot-centric            |
| `intakeSpeed`               | `0.9`        | мощность intake                                            |
| `sortingSpeed`              | `1`          | мощность sorting                                           |
| `shooterSpeedReachDelaySec` | `0.2`        | сколько держать скорость, чтобы считать пушку раскрученной |
| `shooterPowerFast`          | `0.45`       | режим пушки в телеопе                                      |
| `shooterPowerSlow`          | `0.44`       | режим пушки в автономе и в авто-стрельбе (`X`)             |
| `shooterPower`              | `0.43`       | legacy, используется в `Shooter.start()` без аргументов    |

Константы: `LOCKER_LOCK = 0.0`, `LOCKER_UNLOCK = 0.1`, `FLOWER_UP = 0.0`, `FLOWER_DOWN ≈ 0.214`, `CM_PER_INCH`, `PINPOINT_RESOLUTION`.

### `Util` (`misc`)

```java
Util.stick(v);                         // deadzone + expo, сохраняет знак
Util.rotateVector(x, y, angle);        // поворот вектора → double[]{x', y'}
Util.applyControlFrame(x, y, angle);   // rotateVector при fieldCentric, иначе {x, y}
Util.normalizeAngle(a);                // угол в (-π, π]
```

`applyControlFrame` — единая точка входа телеопов: при `fieldCentric == true` вектор стика поворачивается на `driverDir − robotYaw`, иначе идёт в робот как есть.

### Остальные утилиты `misc`

- **`VelocityRamp`** — ограничивает скорость нарастания `(fwd, rgt, rot)`. Параметры `enabled` (**по умолчанию `false`**), `transTime`, `rotTime` (по `0.15` с). Время — на полный переход между любыми двумя значениями.
- **`LowPassFilter(alpha)`** — EMA. `alpha` ближе к 1 — меньше сглаживания, ближе к 0 — сильнее. Первый `update()` инициализирует значение.
- **`TimeMovingAverage(windowSeconds)`** — среднее по скользящему временному окну, старые семплы отбрасываются автоматически.

`LowPassFilter` и `TimeMovingAverage` сейчас нигде не используются, оставлены как заготовки.

### Отладочные OpMode'ы

**`Movement debug`** — проверка `goToPoint`. Тип управления берётся из `RobotConfig.fieldCentric`.

- `X` — запомнить точку 0, `A` — очистить её.
- `B` — запомнить точку 1, `Y` — очистить её.
- Удержание `X` / `B` — ехать в соответствующую точку.
- `alternate = true` в Dashboard — робот чередует точки с периодом `swapPeriodSec` (по умолчанию 4 с).
- Любое движение стиков отменяет автодвижение.

**`ShooterTest`** — `A` запускает пушку на `ShooterTest.targetPower`, `B` останавливает. Пока пушка не раскрутилась, intake и sorting выключены, заслонка закрыта.

**`Device test`** — в Dashboard задаются позиции серво (в градусах) и мощности всех моторов. Для первичной проверки направлений и крайних положений.

**`Driver-centric TeleOp`** (`@Disabled`) — «вперёд» направлено от точки драйвера (`driverX`, `driverY`) к роботу. Позицию драйвера можно менять в Dashboard.

**`AprilTag Telemetry`** (`@Disabled`) — минимальный пример Limelight 3A: `Tx`, `Ty` и по каждой метке `ID`, `Tx`, `Ty`, `Area`. Камеру нужно запускать в `start()` и останавливать в `stop()`.

---

## Настройка через FTC Dashboard

Доступны все `@Config`-классы: `RobotConfig`, `Movement`, `Shooter`, `VelocityRamp`, `AutoShootPark`, `SimpleAuto`, `ShooterTest`, `DeviceTest`, `MovementDebug`, `DriverCentric`.

Типичные задачи:

| Что настраиваем         | Где                                                                        |
|-------------------------|----------------------------------------------------------------------------|
| Отклик шасси            | `Movement`: `fwdP/V/S`, `sideP/V/S`, `rotP/V/S`, `MAX_*_VEL`               |
| Точность подъезда       | `Movement`: `posP`, `yawP`, `posTol`, `yawTol`                             |
| Режим управления        | `RobotConfig.fieldCentric`, `driverDir`                                    |
| Чувствительность стиков | `RobotConfig`: `expo`, `stickDeadzone`, `teleOpSpeed`                      |
| Плавность разгона       | `VelocityRamp`: `enabled`, `transTime`, `rotTime`                          |
| Скорость пушки          | `RobotConfig.shooterPowerFast/Slow`, `Shooter.kP/MAX_VELOCITY/velocityTol` |
| Точки автонома          | `AutoShootPark`: `SHOOT_*`, `MID_*`, `PARK_*`, `SHOOT_DURATION_SEC`        |

> [!NOTE]
> Значения из Dashboard не записываются в код автоматически. Подобранные коэффициенты нужно перенести в исходники, иначе они потеряются.

## Соглашения

- **Углы:** везде против часовой (CCW), радианы, как отдаёт Pinpoint. Исключение — `rotation` в `driveVel` / `driveRaw`: там положительное значение означает **по часовой**. `goToPoint` инвертирует знак внутри.
- **Единицы `Movement`:** позиция в метрах, скорости в м/с и рад/с. `CM_PER_INCH` нужен только для отрисовки.
- **Единицы `Shooter`:** скорость в ticks/s, цель задаётся долей от `MAX_VELOCITY`.
- **Feedforward:** `S·tanh(v / 0.05)` вместо `signum`, чтобы не было разрыва у нуля и `goToPoint` не дёргался у цели.
- **Кадр управления:** переключатель `RobotConfig.fieldCentric` общий для всех телеопов, меняется на лету.

## Особенности и ограничения

- **Начало координат Pinpoint.** `AutoShootPark` обнуляет одометрию при INIT. `Full TeleOp` одометрию **не сбрасывает** (`resetPosAndIMU()` в `Movement.setPinpoint()` закомментирован). Поэтому авто-стрельба по `X` едет в точку `SHOOT_*` в системе координат, заданной последним сбросом. После автонома без перезагрузки питания координаты сохраняются; если автоном не запускали, перед матчем убедитесь, что одометрия соответствует ожидаемому началу координат.
- **`fieldCentric` по умолчанию `false`**, `VelocityRamp.enabled` по умолчанию `false`: включайте в Dashboard при необходимости.
- **`intake_servo` и `flower_servo`** подключаются в `Robot`, но методов управления пока нет. Рабочие позиции для проверки смотрите в `Device test` и `RobotConfig.FLOWER_*`.
- **Телеметрия** в `Full TeleOp` и `ShooterTest` идёт в Dashboard (`FtcDashboard.getInstance().getTelemetry()`).

## Лицензия

Основа проекта — FTC SDK, распространяется на условиях лицензии из файла [`LICENSE`](LICENSE) (FIRST).
