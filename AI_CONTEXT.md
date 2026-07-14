# Hero_2026 AI Context

## 1. Project Positioning
- Project: `Hero_2026`
- Platform: STM32F407 + FreeRTOS, based on basic_framework (bsp/module/application 3-layer architecture)
- Entry:
  - Init entry: `Src/main.c` -> `RobotInit()`
  - Runtime entry: `application/robot.c` -> `RobotTask()`

## 2. Current Effective Board Mode
- Defined in `application/robot_def.h`:
  - `#define GIMBAL_BOARD`
  - `#define VISION_USE_VCP`
- Important current state in `application/robot.c`:
  - `RobotCMDInit()` is enabled
  - `GimbalInit()` and `ShootInit()` are currently commented out
  - `RobotCMDTask()` is enabled
  - `GimbalTask()` and `ShootTask()` are currently commented out

This means current runtime is not a full gimbal+shoot closed loop unless those lines are re-enabled.

## 3. Key Directory Map
- `application/`: robot behavior layer
  - `cmd/robot_cmd.c`: input fusion (RC/vision) and command publish
  - `chassis/chassis.c`: chassis control + power/referee UI bridge
  - `gimbal/gimbal.c`: gimbal control app
  - `shoot/shoot.c`: shooter app
  - `robot_def.h`: robot constants and shared control/feedback structs
- `modules/`: reusable modules
  - `message_center/`: pub-sub bus
  - `referee/`: referee protocol, parsing, UI
  - `remote/`: RC decode
  - `master_machine/sp_vision.*`: vision communication
  - `motor/`: DJI/HT/LK/DM and control task
  - `imu/ins_task.*`: IMU fusion and attitude
- `bsp/`: hardware abstraction (can/usart/spi/iic/pwm/adc/log/dwt...)
- `Src/`, `Inc/`: CubeMX HAL and startup files

## 4. Runtime Tasks (FreeRTOS)
Defined in `application/robot_task.h`:
- `StartINSTASK` (1 kHz)
- `StartMOTORTASK` (1 kHz)
- `StartDAEMONTASK` (100 Hz)
- `StartROBOTTASK` (200 Hz, `osDelay(5)`)
- `StartUITASK` (1 kHz loop, UI send paced by `UITask`)

## 5. Message Topics (Core)
- `gimbal_cmd` / `gimbal_feed`
- `shoot_cmd` / `shoot_feed`
- `chassis_cmd` / `chassis_feed` (ONE_BOARD mode)
- In dual-board mode, chassis-command exchange uses `modules/can_comm`

## 6. AI Editing Fast Guide
1. Confirm board macro (`ONE_BOARD` / `CHASSIS_BOARD` / `GIMBAL_BOARD`) before changing logic.
2. If changing control fields, update both:
   - `application/robot_def.h` structs
   - producer/consumer code in `application/cmd`, `application/chassis`, `application/gimbal`, `application/shoot`
3. Any protocol change requires synchronized update in:
   - sender + parser + CRC logic
4. If adding motors/modules:
   - init in app
   - ensure periodic call path exists in task loop
5. If feature appears "not working", first verify it is not commented out in `application/robot.c`.

## 7. Known High-Risk Points
- `application/robot.c` currently comments out gimbal/shoot init+task; this can cause "command exists but actuator never runs".
- `application/robot_def.h` contains many robot-specific constants (angles, reduction ratios, chassis geometry); wrong values will directly break control.
- Referee/UI data path is coupled with chassis app, so board-role mismatch can lead to stale UI/referee states.
