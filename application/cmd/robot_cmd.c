// app
#include "robot_def.h"
#include "robot_cmd.h"
#include <math.h>
// module
#include "remote_control.h"
#include "ins_task.h"
#include "sp_vision.h"
#include "tuchuan/tuchuan_link.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "user_lib.h"
// bsp
#include "bsp_log.h"
#include "buzzer.h"

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE_FORWARD_DEG 24.94f // yaw单圈角度为该值时,云台与底盘前进方向对齐
#define AUTO_AIM_CHASSIS_VEL_LIMIT 1.7f
#define MOUSE_KEY_CHASSIS_VEL_LIMIT 5.0f
#define REMOTE_CONTROL_ROCKER_MAX_ABS 660.0f
#define REMOTE_CONTROL_CHASSIS_DEADZONE 50.0f
#define REMOTE_CONTROL_GIMBAL_YAW_DEADZONE 100.0f
#define REMOTE_CONTROL_GIMBAL_PITCH_DEADZONE 50.0f
#define REMOTE_CONTROL_GIMBAL_YAW_LPF_ALPHA 0.28f
#define REMOTE_CONTROL_GIMBAL_YAW_SENSITIVITY 0.0025f
#define REMOTE_CONTROL_GIMBAL_PITCH_SENSITIVITY 0.0020f
#define REMOTE_CONTROL_PITCH_CENTER_LEARN_COUNT 60u
#define REMOTE_CONTROL_PITCH_CENTER_TRACK_ALPHA 0.003f
#define REMOTE_CONTROL_PITCH_RAW_CENTER_DEADZONE 80.0f
#define REMOTE_CONTROL_PITCH_CENTER_LEARN_DEADZONE 150.0f
#define GIMBAL_PITCH_CMD_MAX_ANGLE 40.0f
#define GIMBAL_PITCH_CMD_MIN_ANGLE -20.0f
#define REMOTE_CONTROL_CHASSIS_VEL_LIMIT 5.0f
#define MOUSE_KEY_ROTATE_SPEED_MOVING 4.0f
#define MOUSE_KEY_ROTATE_SPEED_IDLE 12.0f
#define MOUSE_KEY_ROTATE_SLOW_COUNT 100
#define VISION_BULLET_SPEED_MIN_VALID 10.0f
#define VISION_BULLET_SPEED_MAX_VALID 13.0f
#define VISION_BULLET_SPEED_DEFAULT 11.7f
#define SHOOT_DEAD_TIME_HIGH_MS 350.0f
#define SHOOT_DEAD_TIME_LOW_MS 1000.0f
#define FRICTION_SPEED_DEFAULT_DPS 22150u// 老弹是22000
#define HANGING_BULLET_SPEED_MPS 16.0f
#define HANGING_FRICTION_SPEED_DPS 34000u // 吊射模式固定使用的摩擦轮目标转速,按15.5m/s标定
#define HANGING_GIMBAL_SENSITIVITY_SCALE 0.005f
#define MOUSE_KEY_HANGING_GIMBAL_SENSITIVITY 0.007f // 键鼠下的小吊射灵敏度(分离自大吊射)
#define FRICTION_SPEED_STEP_DPS 250
#define FRICTION_SPEED_MIN_DPS 18000
#define FRICTION_SPEED_MAX_DPS 40000
#define SHOOT_REST_HEAT_FIRE_MIN 100u

/* cmd应用包含的模块实例指针和交互信息存储*/
#if defined(GIMBAL_BOARD) && !defined(FRICTION_LINK_DIRECT_MODE) // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm; // 双板通信
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等

static RC_ctrl_t *rc_data;              // 遥控器数据,初始化时返回
static SP_Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回
static TURC_ctrl_t *turc_data;          // 图传遥控器数据
static BuzzzerInstance *gimbal_buzzer; // 蜂鸣器
static gimbal_mode_e last_gimbal_mode = GIMBAL_ZERO_FORCE;
static uint8_t gimbal_mode_inited = 0;

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static Robot_Status_e robot_state; // 机器人整体工作状态
static int16_t last_rotate_slowspeed = 0;
static uint16_t friction_speed_setpoint = FRICTION_SPEED_DEFAULT_DPS;
static uint8_t remote_sd_ready_from_up = 0u;
static uint8_t remote_sd_seen_down = 0u;
static uint8_t auto_aim_fire_waiting_vision = 0u;

typedef enum
{
    RC_CONTROL_MODE_UNKNOWN = 0,
    RC_CONTROL_MODE_MANUAL,
    RC_CONTROL_MODE_AUTO_AIM,
    RC_CONTROL_MODE_MOUSEKEY,
} rc_control_mode_e;

static rc_control_mode_e last_rc_control_mode = RC_CONTROL_MODE_UNKNOWN;

static float GetVisionBulletSpeed(void)
{
    float bullet_speed = shoot_cmd_send.bullet_speed_value;

    if (bullet_speed < VISION_BULLET_SPEED_MIN_VALID || bullet_speed > VISION_BULLET_SPEED_MAX_VALID)
    {
        return VISION_BULLET_SPEED_DEFAULT;
    }

    return bullet_speed;
}

static void ResetFrictionSpeedSetpoint(void)
{
    friction_speed_setpoint = FRICTION_SPEED_DEFAULT_DPS;
    shoot_cmd_send.friction_speed = friction_speed_setpoint;
}

static void ApplyShootRateMode(Shoot_Rate_Mode_e mode)
{
    chassis_cmd_send.shoot_rate_mode = mode;
    shoot_cmd_send.dead_time = (mode == SHOOT_RATE_HIGH) ? SHOOT_DEAD_TIME_HIGH_MS : SHOOT_DEAD_TIME_LOW_MS;
}

static void EnableDefaultFriction(void)
{
    ResetFrictionSpeedSetpoint();
    shoot_cmd_send.friction_mode = FRICTION_ON;
}

static uint8_t RemoteSdShootTriggered(void)
{
    uint8_t triggered = 0u;

    if (switch_is_up(rc_data[TEMP].rc.swd))
    {
        if (remote_sd_ready_from_up && remote_sd_seen_down)
        {
            triggered = 1u;
        }
        remote_sd_ready_from_up = 1u;
        remote_sd_seen_down = 0u;
    }
    else if (switch_is_down(rc_data[TEMP].rc.swd))
    {
        if (remote_sd_ready_from_up)
        {
            remote_sd_seen_down = 1u;
        }
    }
    else
    {
        remote_sd_ready_from_up = 0u;
        remote_sd_seen_down = 0u;
    }

    return triggered;
}

static void ResetRemoteSdShootTrigger(void)
{
    remote_sd_ready_from_up = 0u;
    remote_sd_seen_down = 0u;
}

static void ResetAutoAimFireWaitingVision(void)
{
    auto_aim_fire_waiting_vision = 0u;
}

static void ApplyAutoAimFireWaitingVision(uint8_t fire_authorized, uint8_t vision_shoot_allowed)
{
    if (fire_authorized)
    {
        auto_aim_fire_waiting_vision = 1u;
    }

    if (!auto_aim_fire_waiting_vision)
    {
        return;
    }

    shoot_cmd_send.load_mode = WAITING_VISION;

    if (vision_shoot_allowed)
    {
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
        ResetAutoAimFireWaitingVision();
    }
}

static uint8_t IsFiringLoadMode(loader_mode_e load_mode)
{
    return (uint8_t)(load_mode == LOAD_1_BULLET ||
                     load_mode == LOAD_3_BULLET ||
                     load_mode == LOAD_BURSTFIRE ||
                     load_mode == LOAD_BURSTFIRE_1);
}

static void ApplyShootHeatLimit(void)
{
    if (chassis_fetch_data.gun_heat_limit == 0u)
    {
        return;
    }

    if (chassis_fetch_data.rest_heat >= SHOOT_REST_HEAT_FIRE_MIN)
    {
        return;
    }

    if (IsFiringLoadMode(shoot_cmd_send.load_mode))
    {
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
}

static void AdjustFrictionSpeedSetpoint(int32_t delta_dps)
{
    int32_t next_speed = (int32_t)friction_speed_setpoint + delta_dps;
    LIMIT_MIN_MAX(next_speed, FRICTION_SPEED_MIN_DPS, FRICTION_SPEED_MAX_DPS);
    friction_speed_setpoint = (uint16_t)next_speed;
}

static uint8_t BuildMotorOnlineStatus(void)
{
    uint8_t status = 0u;

    status |= chassis_fetch_data.motor_online_status & MOTOR_STATUS_CHASSIS_ONLINE;
    status |= shoot_fetch_data.motor_online_status & (MOTOR_STATUS_LOADER_ONLINE | MOTOR_STATUS_FRICTION_ONLINE);
    status |= gimbal_fetch_data.motor_online_status & (MOTOR_STATUS_YAW_ONLINE | MOTOR_STATUS_PITCH_ONLINE);

    return status;
}

void RobotCMDInit()
{
    rc_data = RemoteControlInit(&huart3);   // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
    vision_recv_data = SP_VisionInit(); // 视觉通信串口
    TuChuanInit(&huart1, TUCHUAN_FEATURE_REMOTE);
    turc_data = TuChuanGetRemoteControlData();
    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

    Buzzer_config_s buzzer_config = {
        .alarm_level = ALARM_LEVEL_HIGH,
        .octave = OCTAVE_3,
        .loudness = 1.0f,
    };
    gimbal_buzzer = BuzzerRegister(&buzzer_config);

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
#if defined(GIMBAL_BOARD) && !defined(FRICTION_LINK_DIRECT_MODE)
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x312,
            .rx_id = 0x311,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .daemon_count = 50,
    };
    cmd_can_comm = CANCommInit(&comm_conf);
#endif // GIMBAL_BOARD
    gimbal_cmd_send.pitch = 0;

    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
static void CalcOffsetAngle()
{
    float angle = gimbal_fetch_data.yaw_motor_single_round_angle; // LK9025反馈的单圈角度,范围0~360
    float delta = angle - YAW_ALIGN_ANGLE_FORWARD_DEG;

    // 将偏差规范化到[-180, 180],便于底盘按最短路径跟随
    if (delta > 180.0f)
        delta -= 360.0f;
    else if (delta < -180.0f)
        delta += 360.0f;

    chassis_cmd_send.offset_angle = -delta; // 保持底盘侧既有方向定义
}

static void PrepareRemoteControlDefaults()
{
    shoot_cmd_send.shoot_mode = SHOOT_ON;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
    shoot_cmd_send.shoot_rate = 0.0f;
    shoot_cmd_send.friction_speed = friction_speed_setpoint;
    ApplyShootRateMode(SHOOT_RATE_HIGH);

    chassis_cmd_send.vx = 0.0f;
    chassis_cmd_send.vy = 0.0f;
    chassis_cmd_send.wz = 0.0f;
    chassis_cmd_send.chassis_rotate_speed = 0.0f;
    chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
    chassis_cmd_send.claw_state = 0;
    chassis_cmd_send.cap_enable_flag = 0;
    chassis_cmd_send.ui_refresh_flag = 0;
    chassis_cmd_send.auto_aim_mode = AUTO_AIM_NORMAL;
    chassis_cmd_send.auto_aim_status = AUTO_AIM_OFFLINE;

    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    gimbal_cmd_send.auto_aim_enabled = 0;
    gimbal_cmd_send.chassis_rotate_wz = 0.0f;
    gimbal_cmd_send.yaw_speed = 0.0f;

    AlarmSetStatus(gimbal_buzzer, ALARM_OFF);
}

static float ApplyRemoteRockerDeadzone(float value, float deadzone)
{
    const float abs_value = fabsf(value);

    if (abs_value <= deadzone)
    {
        return 0.0f;
    }

    return (value > 0.0f ? 1.0f : -1.0f) *
           (abs_value - deadzone) *
           (REMOTE_CONTROL_ROCKER_MAX_ABS / (REMOTE_CONTROL_ROCKER_MAX_ABS - deadzone));
}

static float FilterRemoteGimbalInput(float input, float *state, float alpha)
{
    if (input == 0.0f)
    {
        *state = 0.0f;
        return 0.0f;
    }

    *state += alpha * (input - *state);
    return *state;
}

static float GetRemotePitchRockerInput(void)
{
    static float pitch_center_offset = 0.0f;
    static uint16_t pitch_center_samples = 0u;
    const float pitch_raw = (float)rc_data[TEMP].rc.rocker_l1;
    const float pitch_raw_abs = fabsf(pitch_raw);
    float centered;

    if (pitch_center_samples < REMOTE_CONTROL_PITCH_CENTER_LEARN_COUNT)
    {
        if (pitch_raw_abs <= REMOTE_CONTROL_PITCH_CENTER_LEARN_DEADZONE)
        {
            pitch_center_offset += (pitch_raw - pitch_center_offset) / (float)(pitch_center_samples + 1u);
            pitch_center_samples++;
        }
        return 0.0f;
    }

    if (pitch_raw_abs <= REMOTE_CONTROL_PITCH_RAW_CENTER_DEADZONE)
    {
        pitch_center_offset += REMOTE_CONTROL_PITCH_CENTER_TRACK_ALPHA * (pitch_raw - pitch_center_offset);
        return 0.0f;
    }

    centered = pitch_raw - pitch_center_offset;
    if (fabsf(centered) <= REMOTE_CONTROL_GIMBAL_PITCH_DEADZONE)
    {
        pitch_center_offset += REMOTE_CONTROL_PITCH_CENTER_TRACK_ALPHA * centered;
        return 0.0f;
    }

    return ApplyRemoteRockerDeadzone(centered, REMOTE_CONTROL_GIMBAL_PITCH_DEADZONE);
}

static float GetCurrentGimbalPitchCommand(void)
{
    return -gimbal_fetch_data.gimbal_imu_data.Pitch;
}

static float LimitGimbalPitchCommand(float pitch)
{
    return CLAMP(pitch, GIMBAL_PITCH_CMD_MIN_ANGLE, GIMBAL_PITCH_CMD_MAX_ANGLE);
}

static void ApplyRemoteMoveInput()
{
    const float right_vertical = ApplyRemoteRockerDeadzone((float)rc_data[TEMP].rc.rocker_r1,
                                                           REMOTE_CONTROL_CHASSIS_DEADZONE);
    const float right_horizontal = ApplyRemoteRockerDeadzone((float)rc_data[TEMP].rc.rocker_r_,
                                                             REMOTE_CONTROL_CHASSIS_DEADZONE);

    // New remote: right stick controls chassis, vertical -> vx, horizontal -> vy.
    chassis_cmd_send.vx = right_vertical / REMOTE_CONTROL_ROCKER_MAX_ABS * REMOTE_CONTROL_CHASSIS_VEL_LIMIT;
    chassis_cmd_send.vy = right_horizontal / REMOTE_CONTROL_ROCKER_MAX_ABS * REMOTE_CONTROL_CHASSIS_VEL_LIMIT;
}

static void LimitAutoAimMoveInput()
{
    chassis_cmd_send.vx = CLAMP(chassis_cmd_send.vx, -AUTO_AIM_CHASSIS_VEL_LIMIT, AUTO_AIM_CHASSIS_VEL_LIMIT);
    chassis_cmd_send.vy = CLAMP(chassis_cmd_send.vy, -AUTO_AIM_CHASSIS_VEL_LIMIT, AUTO_AIM_CHASSIS_VEL_LIMIT);
}

static void ApplyManualGimbalInput(gimbal_mode_e target_gimbal_mode)
{
    float sensitivity_scale = 1.0f;
    float yaw_sensitivity;
    float pitch_sensitivity;

    if (target_gimbal_mode == GIMBAL_ENCODER_MODE)
    {
        sensitivity_scale = HANGING_GIMBAL_SENSITIVITY_SCALE;
    }

    yaw_sensitivity = REMOTE_CONTROL_GIMBAL_YAW_SENSITIVITY * sensitivity_scale;
    pitch_sensitivity = REMOTE_CONTROL_GIMBAL_PITCH_SENSITIVITY * sensitivity_scale;

    static float left_horizontal_filter = 0.0f;
    static uint8_t pitch_input_active_last = 0u;
    const float left_horizontal = FilterRemoteGimbalInput(
        ApplyRemoteRockerDeadzone((float)rc_data[TEMP].rc.rocker_l_,
                                  REMOTE_CONTROL_GIMBAL_YAW_DEADZONE),
        &left_horizontal_filter,
        REMOTE_CONTROL_GIMBAL_YAW_LPF_ALPHA);
    const float left_vertical = GetRemotePitchRockerInput();
    const uint8_t pitch_input_active = (left_vertical != 0.0f);

    // New remote: left stick controls gimbal, horizontal -> yaw, vertical -> pitch.
    gimbal_cmd_send.yaw -= yaw_sensitivity * left_horizontal;

    if (pitch_input_active)
    {
        if (!pitch_input_active_last)
        {
            gimbal_cmd_send.pitch = LimitGimbalPitchCommand(GetCurrentGimbalPitchCommand());
        }
        gimbal_cmd_send.pitch = LimitGimbalPitchCommand(gimbal_cmd_send.pitch + pitch_sensitivity * left_vertical);
    }
    else if (pitch_input_active_last)
    {
        gimbal_cmd_send.pitch = LimitGimbalPitchCommand(GetCurrentGimbalPitchCommand());
    }

    pitch_input_active_last = pitch_input_active;
}

static void ApplyHangingModeChassisDisable(void)
{
    if (gimbal_cmd_send.gimbal_mode != GIMBAL_ENCODER_MODE)
    {
        return;
    }

    chassis_cmd_send.vx = 0.0f;
    chassis_cmd_send.vy = 0.0f;
    chassis_cmd_send.wz = 0.0f;
    chassis_cmd_send.chassis_rotate_speed = 0.0f;
    chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
    chassis_cmd_send.cap_enable_flag = 0u;
}

static uint8_t RemoteControlReady(void)
{
    return (uint8_t)(RemoteControlIsOnline() && !RemoteControlGetFailSafe());
}

typedef enum
{
    MOUSEKEY_INPUT_NONE = 0,
    MOUSEKEY_INPUT_TUCHUAN,
    MOUSEKEY_INPUT_RC,
} mousekey_input_source_e;

static mousekey_input_source_e SelectMouseKeyInputSource()
{
    // 优先使用图传键鼠，避免DBUS与图传同时在线时出现控制源抖动
    if ((turc_data != NULL) && TuChuanRemoteControlIsOnline())
    {
        return MOUSEKEY_INPUT_TUCHUAN;
    }
    if ((rc_data != NULL) && RemoteControlReady())
    {
        return MOUSEKEY_INPUT_RC;
    }
    return MOUSEKEY_INPUT_NONE;
}

static uint16_t MouseKeyBits(mousekey_input_source_e input_source)
{
    switch (input_source)
    {
    case MOUSEKEY_INPUT_TUCHUAN:
        return turc_data[TEMP].key[KEY_PRESS].keys;
    case MOUSEKEY_INPUT_RC:
        return rc_data[TEMP].key[KEY_PRESS].keys;
    default:
        return 0;
    }
}

static uint8_t MouseKeyPressed(mousekey_input_source_e input_source, uint8_t key_index)
{
    return (uint8_t)((MouseKeyBits(input_source) >> key_index) & 0x1u);
}

static uint8_t MouseKeyCount(mousekey_input_source_e input_source, uint8_t key_index)
{
    switch (input_source)
    {
    case MOUSEKEY_INPUT_TUCHUAN:
        return turc_data[TEMP].key_count[KEY_PRESS][key_index];
    case MOUSEKEY_INPUT_RC:
        return rc_data[TEMP].key_count[KEY_PRESS][key_index];
    default:
        return 0;
    }
}

static int16_t MouseKeyMouseX(mousekey_input_source_e input_source)
{
    switch (input_source)
    {
    case MOUSEKEY_INPUT_TUCHUAN:
        return turc_data[TEMP].mouse.x;
    case MOUSEKEY_INPUT_RC:
        return rc_data[TEMP].mouse.x;
    default:
        return 0;
    }
}

static int16_t MouseKeyMouseY(mousekey_input_source_e input_source)
{
    switch (input_source)
    {
    case MOUSEKEY_INPUT_TUCHUAN:
        return turc_data[TEMP].mouse.y;
    case MOUSEKEY_INPUT_RC:
        return rc_data[TEMP].mouse.y;
    default:
        return 0;
    }
}

static uint8_t MouseKeyMouseLeft(mousekey_input_source_e input_source)
{
    switch (input_source)
    {
    case MOUSEKEY_INPUT_TUCHUAN:
        return turc_data[TEMP].mouse.press_l;
    case MOUSEKEY_INPUT_RC:
        return rc_data[TEMP].mouse.press_l;
    default:
        return 0;
    }
}

static uint8_t MouseKeyMouseRight(mousekey_input_source_e input_source)
{
    switch (input_source)
    {
    case MOUSEKEY_INPUT_TUCHUAN:
        return turc_data[TEMP].mouse.press_r;
    case MOUSEKEY_INPUT_RC:
        return rc_data[TEMP].mouse.press_r;
    default:
        return 0;
    }
}

static void HoldCurrentGimbalCommand()
{
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
    gimbal_cmd_send.pitch = -gimbal_fetch_data.gimbal_imu_data.Pitch;
}

static uint8_t VisionTargetDetected()
{
    return sp_vision_online && vision_recv_data->mode != 0;
}

static uint8_t VisionShootAllowed()
{
    return sp_vision_online && vision_recv_data->mode == 2;
}

static void UpdateAutoAimStatus(uint8_t tracking_enabled)
{
    if (!sp_vision_online)
    {
        chassis_cmd_send.auto_aim_status = AUTO_AIM_OFFLINE;
    }
    else if (vision_recv_data->mode == 0)
    {
        chassis_cmd_send.auto_aim_status = AUTO_AIM_NOT_FOUND;
    }
    else if (tracking_enabled)
    {
        chassis_cmd_send.auto_aim_status = AUTO_AIM_LOCKED_TRACKING;
    }
    else
    {
        chassis_cmd_send.auto_aim_status = AUTO_AIM_LOCKED_NO_TRACK;
    }
}

static void ApplyVisionGimbalControl()
{
    float vision_deg = vision_recv_data->yaw * RAD_2_DEGREE;
    float current_yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
    float delta = vision_deg - current_yaw;

    delta = fmod(delta, 360.0f);
    if (delta > 180.0f)
    {
        delta -= 360.0f;
    }
    else if (delta < -180.0f)
    {
        delta += 360.0f;
    }

    gimbal_cmd_send.yaw = current_yaw + delta;
    gimbal_cmd_send.pitch = -vision_recv_data->pitch * RAD_2_DEGREE;

    if (vision_recv_data->mode == 1)
    {
        AlarmSetStatus(gimbal_buzzer, ALARM_ON);
    }
    else
    {
        AlarmSetStatus(gimbal_buzzer, ALARM_OFF);
    }
}

static void ManualRemoteControlSet()
{
    ResetAutoAimFireWaitingVision();
    SP_Vision_Set_Mode(SP_VISION_MODE_AIM);
    ApplyRemoteMoveInput();

    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    ApplyManualGimbalInput(GIMBAL_GYRO_MODE);

    if (switch_is_down(rc_data[TEMP].rc.swc))
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        chassis_cmd_send.chassis_rotate_speed = MOUSE_KEY_ROTATE_SPEED_IDLE;
    }
    else
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
    }

    if (switch_is_up(rc_data[TEMP].rc.swc))
    {
        EnableDefaultFriction();
    }

    if (shoot_cmd_send.friction_mode != FRICTION_ON)
    {
        ResetRemoteSdShootTrigger();
    }
    else if (RemoteSdShootTriggered())
    {
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
    }

    UpdateAutoAimStatus(0);
}

#if 0
// Old DT7 manual-control mapping kept for future reference.
static void ManualRemoteControlSetOldDt7()
{
    gimbal_mode_e target_gimbal_mode;

    SP_Vision_Set_Mode(SP_VISION_MODE_AIM);
    ApplyRemoteMoveInput();

    if (switch_is_down(rc_data[TEMP].rc.switch_right))
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        target_gimbal_mode = GIMBAL_GYRO_MODE;
    }
    else if (switch_is_up(rc_data[TEMP].rc.switch_right))
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        target_gimbal_mode = GIMBAL_ENCODER_MODE;
        // shoot_cmd_send.friction_mode = FRICTION_ON;
    }
    else
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        target_gimbal_mode = GIMBAL_GYRO_MODE;
    }

    // 拨轮下拨为正: 第一段开摩擦轮,第二段触发单发
    gimbal_cmd_send.gimbal_mode = target_gimbal_mode;
    ApplyManualGimbalInput(target_gimbal_mode);

    if (rc_data[TEMP].rc.dial > 300)
    {
        shoot_cmd_send.friction_mode = FRICTION_ON;
    }

    if (rc_data[TEMP].rc.dial > 500)
    {
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
    }

    UpdateAutoAimStatus(0);
}

#endif

static void AutoAimRemoteControlSet()
{
    uint8_t tracking_enabled = VisionTargetDetected();
    uint8_t vision_shoot_allowed;

    SP_Vision_Set_Mode(SP_VISION_MODE_AIM);
    ApplyRemoteMoveInput();
    LimitAutoAimMoveInput();

    chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    gimbal_cmd_send.auto_aim_enabled = tracking_enabled;

    if (switch_is_up(rc_data[TEMP].rc.swc))
    {
        EnableDefaultFriction();
    }

    if (tracking_enabled)
    {
        ApplyVisionGimbalControl();
    }
    else
    {
        ApplyManualGimbalInput(GIMBAL_GYRO_MODE);
    }

    vision_shoot_allowed = VisionShootAllowed();

    if (shoot_cmd_send.friction_mode != FRICTION_ON)
    {
        ResetRemoteSdShootTrigger();
        ResetAutoAimFireWaitingVision();
    }
    else
    {
        // SD down-up arms one pending auto-aim shot; vision mode 2 releases it.
        ApplyAutoAimFireWaitingVision(RemoteSdShootTriggered(), vision_shoot_allowed);
    }

    UpdateAutoAimStatus(tracking_enabled);
}

#if 0
// Old DT7 auto-aim mapping kept for future reference.
static void AutoAimRemoteControlSetOldDt7()
{
    uint8_t tracking_enabled = VisionTargetDetected();

    SP_Vision_Set_Mode(SP_VISION_MODE_AIM);
    ApplyRemoteMoveInput();
    LimitAutoAimMoveInput();

    chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    gimbal_cmd_send.auto_aim_enabled = tracking_enabled;

    if (switch_is_up(rc_data[TEMP].rc.switch_right))
    {
        shoot_cmd_send.friction_mode = FRICTION_ON;
    }

    if (tracking_enabled)
    {
        ApplyVisionGimbalControl();
    }
    else
    {
        ApplyManualGimbalInput(GIMBAL_GYRO_MODE);
    }

    // 自瞄模式下也沿用拨轮第二段击发,但只有视觉判定允许击发时才单发
    if (shoot_cmd_send.friction_mode == FRICTION_ON &&
        VisionShootAllowed() &&
        rc_data[TEMP].rc.dial > 500)
    {
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
    }

    UpdateAutoAimStatus(tracking_enabled);
}

#endif

static void MouseKeySet(uint8_t mousekey_mode_entered)
{
    mousekey_input_source_e input_source;
    uint8_t auto_aim_enabled;
    uint8_t tracking_enabled;
    static uint8_t cap_enable_latched = 0;
    static uint8_t shift_pressed_last = 0;
    static uint32_t reset_start_time = 0;
    static uint8_t last_v_count[MOUSEKEY_INPUT_RC + 1] = {0};
    static uint8_t last_b_count[MOUSEKEY_INPUT_RC + 1] = {0};
    static uint8_t last_mouse_left_pressed[MOUSEKEY_INPUT_RC + 1] = {0};
    static mousekey_input_source_e last_input_source = MOUSEKEY_INPUT_NONE;
    uint8_t v_count;
    uint8_t b_count;
    uint8_t hanging_mode_enabled;
    uint8_t chassis_no_follow_enabled;
    uint8_t mouse_left_pressed;
    uint8_t mouse_left_pressed_edge;
    uint8_t vision_shoot_allowed;

    input_source = SelectMouseKeyInputSource();
    SP_Vision_Set_Mode(SP_VISION_MODE_AIM);
    chassis_cmd_send.auto_aim_mode = AUTO_AIM_NORMAL;

    if (input_source == MOUSEKEY_INPUT_NONE)
    {
        ResetFrictionSpeedSetpoint();
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        HoldCurrentGimbalCommand();
        UpdateAutoAimStatus(0);
        ResetAutoAimFireWaitingVision();
        last_v_count[MOUSEKEY_INPUT_TUCHUAN] = 0u;
        last_v_count[MOUSEKEY_INPUT_RC] = 0u;
        last_b_count[MOUSEKEY_INPUT_TUCHUAN] = 0u;
        last_b_count[MOUSEKEY_INPUT_RC] = 0u;
        last_mouse_left_pressed[MOUSEKEY_INPUT_TUCHUAN] = 0u;
        last_mouse_left_pressed[MOUSEKEY_INPUT_RC] = 0u;
        last_input_source = MOUSEKEY_INPUT_NONE;
        reset_start_time = 0;
        last_rotate_slowspeed = 0;
        shift_pressed_last = 0;
        return;
    }

    if (mousekey_mode_entered || input_source != last_input_source)
    {
        last_v_count[input_source] = MouseKeyCount(input_source, Key_V);
        last_b_count[input_source] = MouseKeyCount(input_source, Key_B);
        last_mouse_left_pressed[input_source] = MouseKeyMouseLeft(input_source);
        reset_start_time = 0u;
    }
    last_input_source = input_source;

    // V/B 单击调摩擦轮目标转速；Ctrl+V+B 长按仍保留为软件复位手势
    if (MouseKeyPressed(input_source, Key_Ctrl) &&
        MouseKeyPressed(input_source, Key_V) &&
        MouseKeyPressed(input_source, Key_B))
    {
        if (reset_start_time == 0u)
        {
            reset_start_time = HAL_GetTick();
        }
        else if ((HAL_GetTick() - reset_start_time) > 2500u)
        {
            HAL_NVIC_SystemReset();
        }
    }
    else
    {
        reset_start_time = 0u;
    }

    v_count = MouseKeyCount(input_source, Key_V);
    if (v_count != last_v_count[input_source] && !MouseKeyPressed(input_source, Key_Ctrl))
    {
        AdjustFrictionSpeedSetpoint(FRICTION_SPEED_STEP_DPS);
    }
    last_v_count[input_source] = v_count;

    b_count = MouseKeyCount(input_source, Key_B);
    if (b_count != last_b_count[input_source] && !MouseKeyPressed(input_source, Key_Ctrl))
    {
        AdjustFrictionSpeedSetpoint(-FRICTION_SPEED_STEP_DPS);
    }
    last_b_count[input_source] = b_count;
    shoot_cmd_send.friction_speed = friction_speed_setpoint;

    hanging_mode_enabled = (MouseKeyCount(input_source, Key_C) % 2u) == 1u;
    chassis_no_follow_enabled = (MouseKeyCount(input_source, Key_F) % 2u) == 1u;

    if (hanging_mode_enabled)
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE; // 保持陀螺仪模式，无需吊射模式
    }
    else
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    
    chassis_cmd_send.vx = ((float)MouseKeyPressed(input_source, Key_W) -
                           (float)MouseKeyPressed(input_source, Key_S)) * MOUSE_KEY_CHASSIS_VEL_LIMIT;
    chassis_cmd_send.vy = ((float)MouseKeyPressed(input_source, Key_A) -
                           (float)MouseKeyPressed(input_source, Key_D)) * MOUSE_KEY_CHASSIS_VEL_LIMIT;

    if ((MouseKeyCount(input_source, Key_E) % 2u) == 1u)
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        // 从运动到静止时保留短暂低速旋转，减少小陀螺观感突变
        if (sqrtf(chassis_cmd_send.vx * chassis_cmd_send.vx +
                  chassis_cmd_send.vy * chassis_cmd_send.vy) > 0.2f)
        {
            chassis_cmd_send.chassis_rotate_speed = MOUSE_KEY_ROTATE_SPEED_MOVING;
            last_rotate_slowspeed = MOUSE_KEY_ROTATE_SLOW_COUNT;
        }
        else if (last_rotate_slowspeed > 0)
        {
            chassis_cmd_send.chassis_rotate_speed = MOUSE_KEY_ROTATE_SPEED_MOVING;
            last_rotate_slowspeed--;
        }
        else
        {
            chassis_cmd_send.chassis_rotate_speed = MOUSE_KEY_ROTATE_SPEED_IDLE;
        }
    }
    else
    {
        if (chassis_no_follow_enabled)
        {
            chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        }
        else
        {
            chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        }
        last_rotate_slowspeed = 0;
    }

    // 右键是“请求自瞄”，实际是否跟踪还要看视觉目标状态
    auto_aim_enabled = MouseKeyMouseRight(input_source) != 0u;
    tracking_enabled = auto_aim_enabled && VisionTargetDetected();
    gimbal_cmd_send.auto_aim_enabled = tracking_enabled;

    if (tracking_enabled)
    {
        ApplyVisionGimbalControl();
    }
    else
    {
        float mouse_sense = hanging_mode_enabled ? MOUSE_KEY_HANGING_GIMBAL_SENSITIVITY : 1.0f;
        gimbal_cmd_send.yaw -= (float)MouseKeyMouseX(input_source) / 660.0f * 4.0f * mouse_sense;
        gimbal_cmd_send.pitch += (float)MouseKeyMouseY(input_source) / 660.0f * 4.0f * mouse_sense;
        AlarmSetStatus(gimbal_buzzer, ALARM_OFF);
    }

    if ((MouseKeyCount(input_source, Key_G) % 2u) == 1u)
    {
        shoot_cmd_send.friction_mode = FRICTION_ON;
    }
    else
    {
        shoot_cmd_send.friction_mode = FRICTION_OFF;
    }

    if ((MouseKeyCount(input_source, Key_Q) % 2u) == 1u)
    {
        ApplyShootRateMode(SHOOT_RATE_LOW);
    }
    else
    {
        ApplyShootRateMode(SHOOT_RATE_HIGH);
    }

    mouse_left_pressed = MouseKeyMouseLeft(input_source);
    mouse_left_pressed_edge = (uint8_t)(mouse_left_pressed && !last_mouse_left_pressed[input_source]);
    vision_shoot_allowed = VisionShootAllowed();

    if (shoot_cmd_send.friction_mode != FRICTION_ON)
    {
        ResetAutoAimFireWaitingVision();
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
    else if (auto_aim_enabled)
    {
        // Left click arms one pending auto-aim shot; vision mode 2 releases it.
        ApplyAutoAimFireWaitingVision(mouse_left_pressed_edge, vision_shoot_allowed);
    }
    else if (mouse_left_pressed)
    {
        ResetAutoAimFireWaitingVision();
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
    }
    else
    {
        ResetAutoAimFireWaitingVision();
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
    last_mouse_left_pressed[input_source] = mouse_left_pressed;

    // Shift 沿触发切换超电，超电未就绪时强制关闭
    if (chassis_fetch_data.supercap_state == 0u)
    {
        cap_enable_latched = 0u;
    }

    if (MouseKeyPressed(input_source, Key_Shift) && !shift_pressed_last)
    {
        if (chassis_fetch_data.supercap_state == 1u)
        {
            cap_enable_latched = !cap_enable_latched;
        }
    }
    shift_pressed_last = MouseKeyPressed(input_source, Key_Shift);
    chassis_cmd_send.cap_enable_flag = cap_enable_latched;

    chassis_cmd_send.ui_refresh_flag = MouseKeyPressed(input_source, Key_X);
    UpdateAutoAimStatus(tracking_enabled);
}

static rc_control_mode_e GetRemoteControlMode()
{
    if (switch_is_up(rc_data[TEMP].rc.swb))
    {
        return RC_CONTROL_MODE_MOUSEKEY;
    }
    if (switch_is_mid(rc_data[TEMP].rc.swb))
    {
        return RC_CONTROL_MODE_AUTO_AIM;
    }
    return RC_CONTROL_MODE_MANUAL;
}

static void RemoteControlSet()
{
    rc_control_mode_e current_rc_control_mode;
    uint8_t mousekey_mode_entered;

    PrepareRemoteControlDefaults();

    if (!RemoteControlReady())
    {
        if (last_rc_control_mode == RC_CONTROL_MODE_MOUSEKEY)
        {
            ResetFrictionSpeedSetpoint();
        }
        last_rc_control_mode = RC_CONTROL_MODE_UNKNOWN;
        ResetRemoteSdShootTrigger();
        ResetAutoAimFireWaitingVision();
        return;
    }

    current_rc_control_mode = GetRemoteControlMode();
    mousekey_mode_entered =
        (current_rc_control_mode == RC_CONTROL_MODE_MOUSEKEY &&
         last_rc_control_mode != RC_CONTROL_MODE_MOUSEKEY);
    if (current_rc_control_mode != last_rc_control_mode)
    {
        ResetRemoteSdShootTrigger();
        ResetAutoAimFireWaitingVision();
        if (current_rc_control_mode == RC_CONTROL_MODE_MOUSEKEY ||
            last_rc_control_mode == RC_CONTROL_MODE_MOUSEKEY)
        {
            ResetFrictionSpeedSetpoint();
        }
    }
    if (current_rc_control_mode == RC_CONTROL_MODE_MANUAL)
    {
        ResetAutoAimFireWaitingVision();
    }
    last_rc_control_mode = current_rc_control_mode;

    if (current_rc_control_mode == RC_CONTROL_MODE_MANUAL)
    {
        ManualRemoteControlSet();
    }
    else if (current_rc_control_mode == RC_CONTROL_MODE_AUTO_AIM)
    {
        AutoAimRemoteControlSet();
    }
    else
    {
        MouseKeySet(mousekey_mode_entered);
    }
    return;

    // RC离线后仅在“之前就是键鼠模式且图传在线”时允许继续键鼠接管
    if (0u)
    {
        MouseKeySet(0u);
    }
}

static uint8_t EmergencyHandlerflag = 0;
static uint8_t EmergencyHandleHoldingflag = 0;
static uint8_t RobotDeathStopFlag = 0;

static void HandleGimbalModeSwitch()
{
    if (!gimbal_mode_inited || gimbal_cmd_send.gimbal_mode != last_gimbal_mode)
    {
        // 根据切换后的模式选取不同的反馈源来刷新目标角，避免切换瞬间目标角突变
        if (gimbal_cmd_send.gimbal_mode == GIMBAL_ENCODER_MODE)
        {
            // 切换为吊射：
            //   Yaw → 继承当前编码器累积角（gimbal task ENCODER_MODE 以 MOTOR_FEED 控 Yaw）
            //   Pitch → 继承当前 IMU pitch（gimbal task 两种模式下 Pitch 均为 OTHER_FEED/IMU）
            gimbal_cmd_send.yaw   = gimbal_fetch_data.yaw_motor_total_angle;
            gimbal_cmd_send.pitch = -gimbal_fetch_data.gimbal_imu_data.Pitch;
        }
        else
        {
            // 切换为正常模式：均继承 IMU 欧拉角
            gimbal_cmd_send.yaw   = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
            gimbal_cmd_send.pitch = -gimbal_fetch_data.gimbal_imu_data.Pitch;
        }
        gimbal_mode_inited = 1;
    }

    last_gimbal_mode = gimbal_cmd_send.gimbal_mode;
}

/**
 * @brief  紧急停止,包括遥控器拨轮上拨打满/重要模块离线/双板通信失效/裁判判死等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler()
{
    const uint8_t rc_ready = RemoteControlReady();
#if defined(FRICTION_LINK_DIRECT_MODE)
    const uint8_t robot_dead = 0u;
#else
    const uint8_t robot_dead = (chassis_fetch_data.robot_alive_flag == 0u);
#endif

    // New remote: SA down stops the robot, SA up releases the deliberate stop.
    if (rc_ready)
    {
        if (switch_is_down(rc_data[TEMP].rc.swa))
        {
            if (!EmergencyHandlerflag)
                LOGERROR("[CMD] emergency stop! (deliberate)");
            EmergencyHandlerflag = 1u;
        }
        else
        {
            EmergencyHandlerflag = 0u;
            EmergencyHandleHoldingflag = 0u;
        }
    }

    // --- 被动急停：RC离线且不满足图传接管 / 双板CAN通信离线 / 裁判判死 ---
    // 条件消除后自动恢复，不进入手势恢复流程
    uint8_t forced_stop = 0;
    if (!rc_ready)
        forced_stop = 1;
#if defined(GIMBAL_BOARD) && !defined(FRICTION_LINK_DIRECT_MODE)
    if (!CANCommIsOnline(cmd_can_comm))
        forced_stop = 1;
#endif
    if (robot_dead)
    {
        forced_stop = 1;
        if (!RobotDeathStopFlag)
        {
            LOGWARNING("[CMD] forced stop: robot dead");
            RobotDeathStopFlag = 1;
        }
    }
    else if (RobotDeathStopFlag)
    {
        LOGINFO("[CMD] robot alive restored");
        RobotDeathStopFlag = 0;
    }

    // 任一停止条件成立时，下发安全指令
    if (EmergencyHandlerflag || forced_stop)
    {
        ResetRemoteSdShootTrigger();
        ResetAutoAimFireWaitingVision();
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
        gimbal_cmd_send.pitch = -gimbal_fetch_data.gimbal_imu_data.Pitch;
    }
    else
    {
        // 被动急停条件全部消除且无主动急停锁，自动恢复
        robot_state = ROBOT_READY;
    }

#if 0
    // Old DT7 latched emergency release gesture kept for future reference.
    if (!rc_online)
    {
        return;
    }

    uint8_t is_outer_eight = 0;
    if (rc_data[TEMP].rc.rocker_l1 <= -650 && rc_data[TEMP].rc.rocker_l_ <= -650 && 
        rc_data[TEMP].rc.rocker_r_ >= 650 && rc_data[TEMP].rc.rocker_r1 <= -650)
    {
        is_outer_eight = 1;
    }

    if (is_outer_eight && EmergencyHandlerflag)
    {
        gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
        EmergencyHandleHoldingflag = 1;
        LOGINFO("[CMD] emergency stop holding");
    }
    
    // 恢复常态逻辑 (摇杆回中)
    uint8_t is_centered = 0;
    if (rc_data[TEMP].rc.rocker_l1 >= -10 && rc_data[TEMP].rc.rocker_l_ >= -10 && 
        rc_data[TEMP].rc.rocker_r_ <= 10 && rc_data[TEMP].rc.rocker_r1 >= -10)
    {
        is_centered = 1;
    }

    if (EmergencyHandleHoldingflag && is_centered)
    {
        robot_state = ROBOT_READY;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        LOGINFO("[CMD] reinstate, robot ready");
        EmergencyHandlerflag = 0;
        EmergencyHandleHoldingflag = 0;
    }
#endif
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{
    // 从其他应用获取回传数据
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
#if defined(GIMBAL_BOARD) && !defined(FRICTION_LINK_DIRECT_MODE)
    chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif // GIMBAL_BOARD
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);

    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    CalcOffsetAngle();
    RemoteControlSet();
    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况
    // 放在控制量生成之后执行，保证切模式时目标角与当前反馈对齐
    ApplyHangingModeChassisDisable();
    HandleGimbalModeSwitch();
    // 同步底盘反馈给发射/视觉链路
    shoot_cmd_send.rest_heat = chassis_fetch_data.rest_heat;
    shoot_cmd_send.heat_limit = chassis_fetch_data.gun_heat_limit;
    shoot_cmd_send.cooling_rate = chassis_fetch_data.gun_cooling_value;
    shoot_cmd_send.gimbal_mode = gimbal_cmd_send.gimbal_mode;
    if (shoot_cmd_send.gimbal_mode == GIMBAL_ENCODER_MODE)
    {
        shoot_cmd_send.friction_mode = FRICTION_ON;
        shoot_cmd_send.friction_speed = HANGING_FRICTION_SPEED_DPS;
        shoot_cmd_send.bullet_speed_value = HANGING_BULLET_SPEED_MPS;
    }
    else
    {
        shoot_cmd_send.friction_speed = friction_speed_setpoint;
        shoot_cmd_send.bullet_speed_value = UINT8_TO_FLOAT(chassis_fetch_data.bullet_speed,
                                                           BULLET_SPEED_MIN,
                                                           BULLET_SPEED_MAX);
    }
    ApplyShootHeatLimit();

    // 同步UI态
    chassis_cmd_send.load_mode = shoot_cmd_send.load_mode;
    chassis_cmd_send.friction_mode = shoot_cmd_send.friction_mode;
    chassis_cmd_send.is_emergency_stop = (robot_state == ROBOT_STOP);
    chassis_cmd_send.friction_speed_target = shoot_fetch_data.friction_speed_target;
    chassis_cmd_send.target_id = 0;
    chassis_cmd_send.motor_online_status = BuildMotorOnlineStatus();

    // 设置视觉发送数据
    SP_Vision_Set_EnemyColor(chassis_fetch_data.enemy_color);
    SP_Vision_Set_BulletSpeed(GetVisionBulletSpeed());
    
    // Pitch 始终 IMU 域（重力系），无论 Yaw 是编码器还是 IMU 模式均统一限幅
    gimbal_cmd_send.pitch = LimitGimbalPitchCommand(gimbal_cmd_send.pitch);

    // 推送消息,双板通信,视觉通信等
#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#if defined(GIMBAL_BOARD) && !defined(FRICTION_LINK_DIRECT_MODE)
    CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);
#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
}
