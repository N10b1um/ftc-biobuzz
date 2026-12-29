# TeamCode architecture

Kotlin FTC robot code. `MainTeleOp` handles driver input and delegates hardware operations to `Actions`.

## Modules

| Component | Responsibility |
| --- | --- |
| `handlers/Actions` | Coordinates module setup, loop updates, commands, telemetry and shutdown. |
| `module/Movement` | Mecanum drive, wheel power normalization and voltage compensation. |
| `module/PinpointHeading` | Heading feedback for field-centric driving. |
| `module/Dribbler` | Intake motor control and anti-jam via `AntiJamController`. |
| `module/RobotController` | REV bulk cache management. |
| `module/Camera` | Limelight 3A pipeline selection and ball results; see [Vision](VISION.md). |
| `config` / `types` | Hardware names, tuning parameters and immutable control data. |

## Control loop

Call `Actions.setup()` once, then `update()` before issuing commands each iteration. `log()` publishes telemetry; `close()` stops the motors, closes the camera and restores bulk caching. Always close in `finally`.

`MovementParams(forward, strafe, turn)` uses forward, right and clockwise as positive axes. Pinpoint heading is counterclockwise in radians. Field-centric commands are transformed into robot-relative coordinates; without heading feedback, drive remains robot-centric. Keep the robot stationary during initial IMU calibration. Options resets driver heading offset without recalibrating the IMU.

## Configuration and verification

- `HardwareNames` must match Robot Controller configuration. `ModuleConfig` enables hardware modules; restart the OpMode after changing switches. Camera is disabled by default.
- Tune drivetrain and intake in `DriveConfig` and `IntakeConfig`. Use `Intake Diagnostics & Tuning` for intake tests and [Vision](VISION.md) for camera tests.
- Run tests and build with JDK 17:

```sh
./gradlew :TeamCode:testDebugUnitTest :FtcRobotController:assembleDebug
```
