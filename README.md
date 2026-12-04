# KTM Codebase

Код для робота на базе GoBilda Pinpoint + Limelight 3A. Включает телеоп с переключением field/robot-centric, каскадное управление позицией и несколько отладочных утилит.

> [!WARNING]
> README устарел на несколько версий программы, здесь описаны только модули движения без сезонных вещей

## Структура пакетов

```
org.firstinspires.ftc.teamcode
├── misc/
│   ├── RobotConfig.java         // @Config-параметры (expo, deadzone, скорость, driverDir, fieldCentric, ...)
│   ├── LowPassFilter.java       // экспоненциальное сглаживание (EMA)
│   ├── TimeMovingAverage.java   // скользящее среднее по временному окну
│   ├── Util.java                // rotateVector / applyControlFrame / normalizeAngle / stick
│   └── VelocityRamp.java        // сглаживание скоростей (fwd, rgt, rot) во времени
├── modules/
│   └── Movement.java            // низкоуровневое управление шасси (P/V/S + позиционный каскад)
└── opmodes/
    ├── TeleOp.java              // основной телеоп (field-centric / robot-centric через флаг)
    ├── DriverCentric.java       // "driver-centric" телеоп (робот едет в сторону драйвера)
    ├── MovementDebug.java       // отладка движения: точки X/B, удержание, чередование
    └── AprilTag.java            // пример телеметрии с Limelight (AprilTag)
```

---

## Основные компоненты

### `Movement` (`modules`)

Управление шасси на 4 моторах через `DcMotorEx` и одометрию GoBilda Pinpoint. Имеет два уровня управления.

**1. Прямое управление скоростью**

```java
movement.driveVel(double forward, double right, double rotation);
// входы в [-1..1], rotation > 0 = по часовой
```

Внутри — P-регулятор по скорости с feedforward (P/V/S), по каждой оси отдельно:

| Ось  | P     | V | S      | MAX_VEL |
|------|-------|---|--------|---------|
| fwd  | 0.5   | 1 | 0.04   | 1.4 м/с |
| side | 0.5   | 1 | 0.06   | 1.4 м/с |
| rot  | 0.05  | 1 | 0.043  | 6.0 р/с |

Все параметры — `public static` и `@Config`, крутятся из FTC Dashboard.

**2. Каскадное управление позицией**

```java
boolean done = movement.goToPoint(x_m, y_m, yawRadCCW);
```

Внешний P по позиции и yaw → желаемые локальные скорости → `driveVel`. Возвращает `true`, когда ошибка меньше `posTol` / `yawTol`.

Вспомогательное:

```java
movement.atTarget(x, y, yawCCW);   // проверка достижения
movement.distanceTo(x, y);         // расстояние по осям X/Y
movement.getPose();                // Pose2D от Pinpoint
movement.stop();
```

**Инициализация:**

```java
Movement movement = new Movement(hardwareMap);
GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
movement.setPinpoint(pinpoint);   // настраивает offsets, разрешение, направления, сбрасывает IMU
```

**Соглашения о знаках:**

- `yawCCW` — угол **против часовой**, как отдаёт Pinpoint (`getHeading(AngleUnit.RADIANS)`).
- `driveVel(...).rotation` — **по часовой** (исторически так сложилось).
- Внутри `goToPoint` знак инвертируется.

### `RobotConfig` (`misc`)

Общие параметры для всех OpMode, редактируются из Dashboard:

```java
expo            = 2.0;     // степень экспоненты стика
stickDeadzone   = 0.05;
teleOpSpeed     = 0.7;     // масштаб скорости
driverDir       = 0.0;     // "вперёд" оператора в field-фрейме (рад, CCW)
fieldCentric    = true;    // true = field-centric, false = robot-centric
CM_PER_INCH     = 2.54;
PINPOINT_RESOLUTION = 18.6256756258 * 4;
```

Флаг `fieldCentric` используется всеми телеоп-опмодами (в `TeleOp` и `MovementDebug`) для переключения кадра управления на лету.

### `Util` (`misc`)

```java
Util.stick(v);                         // deadzone + expo, сохраняет знак
Util.rotateVector(x, y, angle);        // поворот вектора, возвращает double[]{x', y'}
Util.applyControlFrame(x, y, angle);   // rotateVector при fieldCentric, иначе {x, y}
Util.normalizeAngle(a);                // приводит угол к (-π, π]
```

`applyControlFrame` — единая точка входа для телеопов: если `RobotConfig.fieldCentric == true`, вектор поворачивается на переданный угол; иначе возвращается как есть (robot-centric).

### `misc`

- **`LowPassFilter(alpha)`** — EMA. `alpha` близко к 1 → нет сглаживания; близко к 0 → сильное. Первый `update()` инициализирует значение без сглаживания. `reset()` / `reset(value)`.
- **`TimeMovingAverage(windowSeconds)`** — среднее по скользящему временному окну. Внутри использует `ElapsedTime`, автоматически выкидывает старые семплы при `add()` / `getAverage()` / `setWindow()`.
- **`VelocityRamp`** — ограничивает скорость нарастания/убывания `(fwd, rgt, rot)`. Время перехода `transTime`/`rotTime` — в секундах, `dt` считается по `System.nanoTime()`.

---

## OpMode'ы

### `TeleOp` (основной)

- Левый стик — движение.
- Правый стик — вращение.
- Скорости проходят через `VelocityRamp`.
- Кадр управления определяется флагом `RobotConfig.fieldCentric`:
   - `true` → field-centric, стик поворачивается на `driverDir - robotYaw`;
   - `false` → robot-centric, стик идёт в робот без поворота.
- `driverDir = 0` → "вперёд" совпадает с начальной ориентацией робота.

```java
double rawFwd = stick(-gamepad1.left_stick_y) * teleOpSpeed;
double rawRgt = stick( gamepad1.left_stick_x) * teleOpSpeed;
double rot    = stick( gamepad1.right_stick_x) * teleOpSpeed;

double robotDir = pose.getHeading(AngleUnit.RADIANS);
double[] moved  = applyControlFrame(rawRgt, rawFwd, driverDir - robotDir);

double[] v = ramp.update(moved[1], moved[0], rot);
movement.driveVel(v[0], v[1], v[2]);
```

### `DriverCentric` (экспериментальный, `@Disabled`)

Та же идея, но "вперёд" — это направление от драйвера (точка `driverX, driverY`) на робота. Позиция драйвера и радиус отрисовки конфигурируются в Dashboard. Рисует на field-overlay:

- синий прямоугольник — робот,
- зелёный круг — драйвер,
- жёлтая линия — взгляд драйвера.

### `MovementDebug`

Отладка движения. Также учитывает `RobotConfig.fieldCentric` (стик проходит через `applyControlFrame`):

- **X** — запомнить точку 0, **A** — очистить.
- **B** — запомнить точку 1, **Y** — очистить.
- Удержание **X**/**B** — ехать в соответствующую точку через `goToPoint`.
- `alternate = true` в Dashboard — робот чередует точки с периодом `swapPeriodSec`.
- Любой стик отменяет автодвижение (manual override).
- Точки рисуются на field overlay (зелёная / оранжевая).

### `AprilTag` (`@Disabled`)

Минимальный пример работы с Limelight 3A:

```java
limelight = hardwareMap.get(Limelight3A.class, "LimeLight3A");
limelight.pipelineSwitch(0);
limelight.start();               // в start(), иначе getLatestResult() невалиден
...
LLResult result = limelight.getLatestResult();
if (result != null && result.isValid()) { ... }
...
limelight.stop();                // обязательно в stop()
```

Выводит `Tx`, `Ty` и по каждой метке — `ID`, `Tx`, `Ty`, `Area`.

---

## Быстрый старт

1. Сконфигурируйте в `hardwareMap`:
   - `motor_lf`, `motor_lr`, `motor_rf`, `motor_rr` — `DcMotorEx`
   - `pinpoint` — `GoBildaPinpointDriver`
   - (опционально) `LimeLight3A` — `Limelight3A`
2. Проверьте направления моторов в `Movement`:
   ```java
   mLF.setDirection(Direction.FORWARD);
   mLR.setDirection(Direction.FORWARD);
   mRF.setDirection(Direction.REVERSE);
   mRR.setDirection(Direction.REVERSE);
   ```
3. Проверьте `PINPOINT_RESOLUTION` и направления энкодеров в `Movement.setPinpoint()`.
4. В `init()` создайте `Movement` и вызовите `setPinpoint()`.
5. Запустите `TeleOp` — основной телеоп. При необходимости переключите `RobotConfig.fieldCentric` в Dashboard.

## Настройка через FTC Dashboard

Все `@Config`-классы (`RobotConfig`, `Movement`, `VelocityRamp`, `DriverCentric`, `MovementDebug`) доступны в Dashboard. Можно крутить коэффициенты P/V/S, `MAX_*_VEL`, `posP`/`yawP`, `posTol`/`yawTol`, `normalizeWheels`, `expo`, `teleOpSpeed`, `driverDir`, `fieldCentric` и `ramp` — **без перепрошивки**, прямо во время матча/настройки.

## Соглашения и заметки

- **Углы:** везде CCW (радианы), кроме явно помеченного `rotation` в `driveVel`.
- **Единицы `Movement`:** позиция в метрах, скорости в м/с и рад/с. `RobotConfig.CM_PER_INCH` — только для отрисовки.
- **`ff(v, s)`** — сглаженный feedforward через `tanh`, чтобы не было разрыва у нуля (`goToPoint` не дёргается у цели).
- **`VelocityRamp.enabled = false`** по умолчанию — включите в Dashboard, если нужны плавные разгоны.
- **`RobotConfig.fieldCentric`** — единый переключатель кадра управления для всех телеопов. Меняется на лету из Dashboard.
- 
