#include "shoot.h"
#include "robot_def.h"
#include "friction_link.h"

#include "dji_motor.h"
#include "dmmotor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include <math.h>
#include "vofa.h"

static uint8_t video_lift_zero_locked = 0;
static float video_lift_zero_total_angle_deg = 0.0f;
static uint16_t video_lift_zero_ecd = 0u;
static float video_lift_boot_stable_start_ms = 0.0f;
static float video_lift_target_ref = 0.0f;
static gimbal_mode_e video_lift_last_gimbal_mode = GIMBAL_ZERO_FORCE;
static uint8_t video_lift_gimbal_mode_initialized = 0;



static float vofa_data[20]; // 用于调试的VOFA
/* 三角摩擦轮布局 */
#if defined(GIMBAL_BOARD)
#define FRICTION_MOTOR_NUM FRICTION_LINK_MOTOR_NUM
#else
#define FRICTION_MOTOR_NUM 3 // 摩擦轮数量
#endif
/* 拨弹盘单发参数: 6孔拨盘,单发旋转60度 */
#define LOADER_ONE_BULLET_DELTA_ANGLE 60.0f // 单次发弹对应的拨盘目标角增量,单位deg
/* 出弹方向: 正向填1.0f,反向填-1.0f */
#define LOADER_SHOOT_DIRECTION (-1.0f) // 拨盘朝出弹方向转动时的符号
/* 机械零位偏置(标定值): 弹链打满触限位时,反馈position约为1.75rad */
#define LOADER_HOME_OFFSET_RAD (1.75f) // 拨盘机械零位偏置,单位rad
#define LOADER_HOME_OFFSET_DEG (LOADER_HOME_OFFSET_RAD * RAD_2_DEGREE) // 零位偏置对应角度制,单位deg
/* 对齐死区,避免重复微抖 */
#define LOADER_ALIGN_EPSILON_DEG 0.05f // 角度对齐完成判据,单位deg
#define LOADER_DM_POSITION_SPAN_DEG (DM_P_SPAN * RAD_2_DEGREE) // DM电机单圈位置反馈跨度,单位deg
#define LOADER_DM_WRAP_THRESHOLD_DEG (DM_P_WRAP_THRESHOLD * RAD_2_DEGREE) // 绝对角度回绕阈值,单位deg
#define LOADER_FF_ENABLE_REMAINING_DEG 10.0f // 离目标较远时开启前馈的剩余角度阈值,单位deg
#define LOADER_PRE_TARGET_TORQUE_FF_NM (-5.0f) // 拨盘朝出弹方向推进时使用的扭矩前馈,单位Nm
#define LOADER_ONE_BULLET_DEADTIME_MS_DEFAULT 250.0f // 单发模式默认冷却时间,单位ms
#define VIDEO_LIFT_REDUCTION_RATIO 36.0f
#define VIDEO_LIFT_HANGING_DELTA_DEG ((3379.0f - 120.0f) / VIDEO_LIFT_REDUCTION_RATIO)
#define VIDEO_LIFT_COARSE_MOVE_THRESHOLD_DEG (180.0f / VIDEO_LIFT_REDUCTION_RATIO)
#define VIDEO_LIFT_COARSE_SPEED_DPS (10800.0f / VIDEO_LIFT_REDUCTION_RATIO)
#define VIDEO_LIFT_ENABLE_POWER_ON_RESET_TEST 1
#define VIDEO_LIFT_RESET_PUSH_DIRECTION (1.0f) // 上电时先朝编码器数值增大的方向轻推
#define VIDEO_LIFT_RESET_PUSH_SPEED_DPS (180.0f / VIDEO_LIFT_REDUCTION_RATIO) // 机构侧轻推速度,单位deg/s
#define VIDEO_LIFT_RESET_STABLE_SPEED_DPS (15.0f / VIDEO_LIFT_REDUCTION_RATIO) // 判定“静止”的机构侧速度阈值,单位deg/s
#define VIDEO_LIFT_RESET_STABLE_HOLD_MS 200.0f // 连续静止这么久后,把当前位置记为零点
#define VIDEO_LIFT_TEST_DELTA_TOTAL_ANGLE_DEG 3400.0f // 零点建立后,继续朝total_angle增大方向测试前进3000deg(电机侧)
#define VIDEO_LIFT_TEST_DELTA_DEG (VIDEO_LIFT_TEST_DELTA_TOTAL_ANGLE_DEG / VIDEO_LIFT_REDUCTION_RATIO)

#define FRICTION_FEEDFORWARD_NORMAL 40.0f
#define FRICTION_FEEDFORWARD_HANGING 60.0f // 吊射转速(30000)明显高于普通(22500)，增大基础前馈电流保障高转速不掉速

#define FRICTION_FIRE_READY_RATIO 0.80f // 允许开始单发检测时,摩擦轮转速需达到目标值的比例
#define FRICTION_FIRE_READY_MIN_SPEED_DPS 12000.0f // 摩擦轮开始允许发弹检测的最小绝对转速,单位deg/s
#define LOADER_FIRE_REACH_TIMEOUT_MS 250.0f // 发射后等待拨盘到达目标角的最长时间,单位ms
#define LOADER_FIRE_FAIL_REVERSE_DELTA_DEG 10.0f // 发射失败后回到发射前角度并额外反转的角度,单位deg
#define LOADER_RECOVER_TIMEOUT_MS 150.0f // 发射失败恢复阶段的最长允许时间,单位ms
#define LOADER_STATE_REACHED_EPSILON_DEG 2.0f // 状态机阶段切换使用的角度到位阈值,单位deg

typedef enum
{
    LOADER_SINGLE_STATE_IDLE = 0,        // 空闲,等待新的单发请求
    LOADER_SINGLE_STATE_WAIT_TARGET,     // 已发射,等待拨盘到达本发目标角
    LOADER_SINGLE_STATE_RECOVER_REVERSE, // 发射超时未到位,回到发射前角度并继续反转一段
} loader_single_state_e;

typedef enum
{
    VIDEO_LIFT_BOOT_STATE_PUSH_TO_STOP = 0, // 上电先轻推到机械止挡
    VIDEO_LIFT_BOOT_STATE_MOVE_TEST_TARGET, // 以止挡处为零点,朝total_angle增大方向前进3000deg(电机侧)
} video_lift_boot_state_e;

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
typedef enum
{
    FRICTION_PROFILE_NORMAL = 0,
    FRICTION_PROFILE_HANGING,
} friction_profile_e;

#if !defined(GIMBAL_BOARD)
static DJIMotorInstance *friction_motor[FRICTION_MOTOR_NUM];
#endif
static DJIMotorInstance *video_lift_motor; // 图传升降电机(M2006)
static DMMotorInstance *loader; // 拨盘电机(4310)
// static servo_instance *lid; 需要增加弹舱盖

static Publisher_t *shoot_pub;                  // 发射应用反馈发布者
static Shoot_Ctrl_Cmd_s shoot_cmd_recv;         // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;                 // 发射应用控制订阅者
static Shoot_Upload_Data_s shoot_feedback_data; // 发射应用反馈数据

static loader_mode_e last_loader_mode = LOAD_STOP; // 上一拍收到的原始拨盘控制模式
static uint8_t loader_ref_initialized = 0;         // 拨盘目标角是否已根据绝对位置完成初始化
static uint8_t loader_angle_valid = 0;             // 拨盘累计角反馈是否有效
static uint8_t loader_online_last = 0;             // 上一拍拨盘电机在线状态
static uint8_t loader_force_realign = 1;           // 是否需要先回到最近槽位再接受控制
static float loader_target_ref = 0.0f;    // 当前实际控制到的拨盘目标角
static float loader_confirmed_ref = 0.0f; // 仅在确认已出弹后才推进的已确认弹位
static float video_lift_angle_feedback_deg = 0.0f;       // 图传升降机构侧角度反馈,单位deg
static float video_lift_speed_feedback_deg_s = 0.0f;     // 图传升降机构侧角速度反馈,单位deg/s
static float loader_angle_feedback_deg = 0.0f;            // 拨盘累计角反馈,单位deg
static float loader_last_position_deg = 0.0f;             // 上一次绝对位置反馈,用于处理回绕,单位deg
static float loader_current_feedforward = 0.0f;           // 拨盘当前扭矩前馈
static float single_bullet_hibernate_time_ms = 0.0f;      // 上一次单发/重试启动时刻,单位ms
static float single_bullet_dead_time_ms = 0.0f;           // 两次单发请求之间的最小间隔,单位ms
static loader_single_state_e loader_single_state = LOADER_SINGLE_STATE_IDLE; // 单发检测状态机当前状态
static float loader_single_state_start_ms = 0.0f;         // 当前单发状态起始时刻,单位ms
static video_lift_boot_state_e video_lift_boot_state = VIDEO_LIFT_BOOT_STATE_PUSH_TO_STOP;

static PID_Init_Config_s friction_normal_speed_pid_config = {
    .Kp = 0.5f,
    .Ki = 0.03f,
    .Kd = 0.0f,
    .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_ChangingIntegrationRate | PID_OutputFilter,
    .CoefA = 200.0f,
    .CoefB = 200.0f,
    .IntegralLimit = 20.0f,
    .MaxOut = 15000.0f,
    .Output_LPF_RC = 0.01f,
};
static PID_Init_Config_s friction_hanging_speed_pid_config = {
    .Kp = 0.5f,
    .Ki = 0.03f,
    .Kd = 0.0f,
    .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_ChangingIntegrationRate | PID_OutputFilter,
    .CoefA = 200.0f,
    .CoefB = 200.0f,
    .IntegralLimit = 20.0f, // 提高一点积分限幅，防止高转速下积分不够用
    .MaxOut = 15000.0f,
    .Output_LPF_RC = 0.01f,
};
static friction_profile_e friction_profile = FRICTION_PROFILE_NORMAL;
static float friction_feedforward_enabled_value = FRICTION_FEEDFORWARD_NORMAL;
static float friction_feedforward = 0.0f; // 摩擦轮电流前馈

/**
 * @brief 将任意角度归一化到[0, 360)区间
 * @param angle_deg 输入角度,单位deg
 * @return 归一化后的角度,单位deg
 */
static float NormalizeTo360(float angle_deg)
{
    float wrapped = fmodf(angle_deg, 360.0f);
    if (wrapped < 0.0f)
    {
        wrapped += 360.0f;
    }
    return wrapped;
}

/**
 * @brief 将当前拨盘角度对齐到最近的弹位槽
 * @param current_angle_deg 当前累计角度,单位deg
 * @return 最近槽位的目标角,单位deg
 */
static float AlignToNearestLoaderSlot(float current_angle_deg)
{
    float phase = NormalizeTo360(current_angle_deg - LOADER_HOME_OFFSET_DEG);
    float remainder = fmodf(phase, LOADER_ONE_BULLET_DELTA_ANGLE);
    float delta;

    if (remainder <= LOADER_ALIGN_EPSILON_DEG ||
        (LOADER_ONE_BULLET_DELTA_ANGLE - remainder) <= LOADER_ALIGN_EPSILON_DEG)
    {
        delta = 0.0f;
    }
    else if (remainder < (LOADER_ONE_BULLET_DELTA_ANGLE * 0.5f))
    {
        delta = -remainder;
    }
    else if (remainder > (LOADER_ONE_BULLET_DELTA_ANGLE * 0.5f))
    {
        delta = LOADER_ONE_BULLET_DELTA_ANGLE - remainder;
    }
    else
    {
        delta = (LOADER_SHOOT_DIRECTION > 0.0f) ? (LOADER_ONE_BULLET_DELTA_ANGLE - remainder) : (-remainder);
    }
    return current_angle_deg + delta;
}

/**
 * @brief 根据DM电机绝对位置反馈更新拨盘累计角
 * @return 1表示更新成功,0表示当前反馈无效
 */
static uint8_t UpdateLoaderAngleByAbsolutePosition(void)
{
    float position_deg;
    float delta;

    if (!loader->measure.feed_valid)
    {
        return 0;
    }

    position_deg = loader->measure.position * RAD_2_DEGREE;
    if (!loader_angle_valid)
    {
        loader_last_position_deg = position_deg;
        loader_angle_feedback_deg = position_deg;
        loader_angle_valid = 1;
        return 1;
    }

    delta = position_deg - loader_last_position_deg;
    if (delta > LOADER_DM_WRAP_THRESHOLD_DEG)
    {
        delta -= LOADER_DM_POSITION_SPAN_DEG;
    }
    else if (delta < -LOADER_DM_WRAP_THRESHOLD_DEG)
    {
        delta += LOADER_DM_POSITION_SPAN_DEG;
    }

    loader_angle_feedback_deg += delta;
    loader_last_position_deg = position_deg;
    return 1;
}

/**
 * @brief 首次在线或重连后,根据绝对位置建立拨盘初始目标角
 */
static void InitLoaderRefByAbsolutePosition(void)
{
    if (loader_ref_initialized)
    {
        return;
    }

    if (!loader_angle_valid)
    {
        return;
    }

    loader_target_ref = AlignToNearestLoaderSlot(loader_angle_feedback_deg);
    loader_confirmed_ref = loader_target_ref;
    loader_ref_initialized = 1;
}

/**
 * @brief 同步设置全部摩擦轮的目标转速
 * @param ref 摩擦轮目标转速,单位deg/s
 */
static void SetFrictionRef(float ref)
{
#if defined(GIMBAL_BOARD)
    PID_Init_Config_s *active_speed_pid_config =
        (friction_profile == FRICTION_PROFILE_HANGING) ?
            &friction_hanging_speed_pid_config :
            &friction_normal_speed_pid_config;

    FrictionLinkSetCommand(active_speed_pid_config, ref);
#else
    for (uint8_t i = 0; i < FRICTION_MOTOR_NUM; i++)
    {
        DJIMotorSetRef(friction_motor[i], ref);
    }
#endif
    shoot_feedback_data.friction_speed_target = ref;
}

static uint8_t AreAllFrictionMotorsOnline(void)
{
#if defined(GIMBAL_BOARD)
    return FrictionLinkMotorsOnline();
#else
    for (uint8_t i = 0; i < FRICTION_MOTOR_NUM; i++)
    {
        if (!DaemonIsOnline(friction_motor[i]->daemon))
        {
            return 0u;
        }
    }

    return 1u;
#endif
}

static uint8_t GetShootMotorOnlineStatus(void)
{
    uint8_t status = 0u;

    if (AreAllFrictionMotorsOnline())
    {
        status |= MOTOR_STATUS_FRICTION_ONLINE;
    }

    if (DaemonIsOnline(loader->motor_daemon) && loader->measure.feed_valid)
    {
        status |= MOTOR_STATUS_LOADER_ONLINE;
    }

    return status;
}

static void ApplyFrictionProfile(friction_profile_e target_profile)
{
    PID_Init_Config_s *target_speed_pid_config;
    float target_feedforward_enabled_value;

    if (target_profile == FRICTION_PROFILE_HANGING)
    {
        target_speed_pid_config = &friction_hanging_speed_pid_config;
        target_feedforward_enabled_value = FRICTION_FEEDFORWARD_HANGING;
    }
    else
    {
        target_speed_pid_config = &friction_normal_speed_pid_config;
        target_feedforward_enabled_value = FRICTION_FEEDFORWARD_NORMAL;
    }

#if !defined(GIMBAL_BOARD)
    for (uint8_t i = 0; i < FRICTION_MOTOR_NUM; i++)
    {
        PIDInit(&friction_motor[i]->motor_controller.speed_PID, target_speed_pid_config);
    }
#else
    (void)target_speed_pid_config;
#endif

    friction_feedforward_enabled_value = target_feedforward_enabled_value;
    friction_feedforward = 0.0f;
    friction_profile = target_profile;
}

static void UpdateFrictionProfileByGimbalMode(void)
{
    friction_profile_e target_profile =
        (shoot_cmd_recv.gimbal_mode == GIMBAL_ENCODER_MODE) ? FRICTION_PROFILE_HANGING : FRICTION_PROFILE_NORMAL;

    if (target_profile != friction_profile)
    {
        ApplyFrictionProfile(target_profile);
    }
}

/**
 * @brief 完整清空单发确认状态,通常用于急停、离线和重连场景
 */
static void ResetLoaderSingleState(void)
{
    loader_confirmed_ref = loader_target_ref;
    loader_single_state = LOADER_SINGLE_STATE_IDLE;
    loader_single_state_start_ms = 0.0f;
}

/**
 * @brief 仅清空单发状态机的瞬时过程状态,保留当前角度目标与已确认弹位
 */
static void ClearLoaderSingleMotionState(void)
{
    loader_single_state = LOADER_SINGLE_STATE_IDLE;
    loader_single_state_start_ms = 0.0f;
}

/**
 * @brief 根据当前指令计算本拍摩擦轮目标转速
 * @return 摩擦轮目标转速,单位deg/s
 */
static float GetRequestedFrictionRef(void)
{
    if (shoot_cmd_recv.friction_mode != FRICTION_ON)
    {
        return 0.0f;
    }

    if (shoot_cmd_recv.friction_speed > 0u)
    {
        return (float)shoot_cmd_recv.friction_speed;
    }

    switch (shoot_cmd_recv.bullet_speed)
    {
    default:
        return 22500.0f;
    }
}

/**
 * @brief 计算三路摩擦轮当前绝对转速平均值
 * @return 平均转速,单位deg/s
 */
static float GetFrictionAverageSpeedAbs(void)
{
#if defined(GIMBAL_BOARD)
    return FrictionLinkAverageSpeedAbs();
#else
    float speed_sum = 0.0f;

    for (uint8_t i = 0; i < FRICTION_MOTOR_NUM; i++)
    {
        speed_sum += fabsf(friction_motor[i]->measure.speed_aps);
    }

    return speed_sum / (float)FRICTION_MOTOR_NUM;
#endif
}

/**
 * @brief 判断摩擦轮是否已经升到允许进行出弹检测的速度
 * @param friction_target_ref 当前摩擦轮目标转速,单位deg/s
 * @param friction_speed_abs 当前摩擦轮平均绝对转速,单位deg/s
 * @return 1表示已达到允许发弹检测的速度,0表示未达到
 */
static uint8_t IsFrictionReadyForFire(float friction_target_ref, float friction_speed_abs)
{
    float ready_threshold;

    if (fabsf(friction_target_ref) < 1.0f)
    {
        return 0;
    }

    ready_threshold = fmaxf(fabsf(friction_target_ref) * FRICTION_FIRE_READY_RATIO,
                            FRICTION_FIRE_READY_MIN_SPEED_DPS);
    return friction_speed_abs >= ready_threshold;
}

/**
 * @brief 以角度环控制拨盘到指定目标角,并按需要添加出弹方向前馈
 * @param target_ref 拨盘目标角,单位deg
 * @param enable_shoot_ff 1表示允许在推进阶段添加扭矩前馈,0表示不添加
 */
static void CommandLoaderAngleRef(float target_ref, uint8_t enable_shoot_ff)
{
    DMMotorOuterLoop(loader, ANGLE_LOOP);
    DMMotorSetRef(loader, target_ref);

    if (enable_shoot_ff)
    {
        float loader_remaining_deg = LOADER_SHOOT_DIRECTION * (target_ref - loader_angle_feedback_deg);
        if (loader_remaining_deg > LOADER_FF_ENABLE_REMAINING_DEG)
        {
            loader_current_feedforward = LOADER_PRE_TARGET_TORQUE_FF_NM;
        }
    }
}

static void ResetVideoLiftState(void)
{
    video_lift_zero_locked = 0;
    video_lift_zero_total_angle_deg = 0.0f;
    video_lift_zero_ecd = 0u;
    video_lift_boot_stable_start_ms = 0.0f;
    video_lift_target_ref = 0.0f;
    video_lift_angle_feedback_deg = 0.0f;
    video_lift_speed_feedback_deg_s = 0.0f;
    video_lift_boot_state = VIDEO_LIFT_BOOT_STATE_PUSH_TO_STOP;
    video_lift_last_gimbal_mode = GIMBAL_ZERO_FORCE;
    video_lift_gimbal_mode_initialized = 0;
}

static void UpdateVideoLiftFeedback(void)
{
    video_lift_speed_feedback_deg_s = video_lift_motor->measure.speed_aps / VIDEO_LIFT_REDUCTION_RATIO;

    if (video_lift_zero_locked)
    {
        video_lift_angle_feedback_deg =
            (video_lift_motor->measure.total_angle - video_lift_zero_total_angle_deg) / VIDEO_LIFT_REDUCTION_RATIO;
    }
    else
    {
        video_lift_angle_feedback_deg = 0.0f;
    }
}

static void CommandVideoLiftAngleRef(void)
{
    float angle_error;
    float target_ref;
    float now_ms;
    gimbal_mode_e current_gimbal_mode;

    if (!DaemonIsOnline(video_lift_motor->daemon))
    {
//         ResetVideoLiftState();
//         DJIMotorStop(video_lift_motor);
        return;
    }

//     DJIMotorEnable(video_lift_motor);

//     UpdateVideoLiftFeedback();

#if VIDEO_LIFT_ENABLE_POWER_ON_RESET_TEST
    if (video_lift_boot_state == VIDEO_LIFT_BOOT_STATE_PUSH_TO_STOP)
    {
        now_ms = DWT_GetTimeline_ms();
        if (fabsf(video_lift_speed_feedback_deg_s) <= VIDEO_LIFT_RESET_STABLE_SPEED_DPS)
        {
            if (video_lift_boot_stable_start_ms <= 0.0f)
            {
                video_lift_boot_stable_start_ms = now_ms;
            }

            if ((now_ms - video_lift_boot_stable_start_ms) >= VIDEO_LIFT_RESET_STABLE_HOLD_MS)
            {
                // 记录止挡处的原始编码器值,并把这里当作新的相对零点
                video_lift_zero_ecd = video_lift_motor->measure.ecd;
                video_lift_zero_total_angle_deg = video_lift_motor->measure.total_angle;
                video_lift_zero_locked = 1;
//                 UpdateVideoLiftFeedback();
                video_lift_boot_state = VIDEO_LIFT_BOOT_STATE_MOVE_TEST_TARGET;
            }
        }
        else
        {
            video_lift_boot_stable_start_ms = 0.0f;
        }

        if (video_lift_boot_state == VIDEO_LIFT_BOOT_STATE_PUSH_TO_STOP)
        {
            video_lift_target_ref = 0.0f;
            DJIMotorOuterLoop(video_lift_motor, SPEED_LOOP);
            DJIMotorSetRef(video_lift_motor, VIDEO_LIFT_RESET_PUSH_DIRECTION * VIDEO_LIFT_RESET_PUSH_SPEED_DPS);
            return;
        }
    }

    current_gimbal_mode = shoot_cmd_recv.gimbal_mode;
    if (!video_lift_gimbal_mode_initialized)
    {
        if (current_gimbal_mode == GIMBAL_ENCODER_MODE)
        {
            video_lift_target_ref += VIDEO_LIFT_RESET_PUSH_DIRECTION * VIDEO_LIFT_TEST_DELTA_DEG;
        }
        video_lift_gimbal_mode_initialized = 1;
    }
    else if (current_gimbal_mode == GIMBAL_ENCODER_MODE &&
             video_lift_last_gimbal_mode != GIMBAL_ENCODER_MODE)
    {
        video_lift_target_ref += VIDEO_LIFT_RESET_PUSH_DIRECTION * VIDEO_LIFT_TEST_DELTA_DEG;
    }
    else if (current_gimbal_mode != GIMBAL_ENCODER_MODE &&
             video_lift_last_gimbal_mode == GIMBAL_ENCODER_MODE)
    {
        video_lift_target_ref -= VIDEO_LIFT_RESET_PUSH_DIRECTION * VIDEO_LIFT_TEST_DELTA_DEG;
    }

    video_lift_last_gimbal_mode = current_gimbal_mode;
    target_ref = video_lift_target_ref;
#else
    if (!video_lift_zero_locked)
    {
        video_lift_zero_ecd = video_lift_motor->measure.ecd;
        video_lift_zero_total_angle_deg = video_lift_motor->measure.total_angle;
        video_lift_zero_locked = 1;
//         UpdateVideoLiftFeedback();
    }

    target_ref = (shoot_cmd_recv.gimbal_mode == GIMBAL_ENCODER_MODE) ?
                     (-VIDEO_LIFT_HANGING_DELTA_DEG) :
                     0.0f;
#endif

    video_lift_target_ref = target_ref;
    angle_error = target_ref - video_lift_angle_feedback_deg;

    if (fabsf(angle_error) > VIDEO_LIFT_COARSE_MOVE_THRESHOLD_DEG)
    {
        // 远距离位移先用恒速拉近，避免角度环速度上限过小导致“只抖不走”
        DJIMotorOuterLoop(video_lift_motor, SPEED_LOOP);
        DJIMotorSetRef(video_lift_motor,
                       (angle_error > 0.0f) ? VIDEO_LIFT_COARSE_SPEED_DPS : (-VIDEO_LIFT_COARSE_SPEED_DPS));
    }
    else
    {
        DJIMotorOuterLoop(video_lift_motor, ANGLE_LOOP);
        DJIMotorSetRef(video_lift_motor, target_ref);
    }
}

/**
 * @brief 初始化发射应用,包括摩擦轮电机、拨盘电机和消息通道
 */
void ShootInit()
{
#if defined(GIMBAL_BOARD)
    FrictionLinkInit();
#else
    // 三角布局摩擦轮(3508),ID: 1~3
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan2,
        },
        .controller_param_init_config = {
            .speed_PID = friction_normal_speed_pid_config,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedforward_flag = CURRENT_FEEDFORWARD,            
        },
        .controller_param_init_config.current_feedforward_ptr = &friction_feedforward,
        .motor_type = M3508};
    const Motor_Reverse_Flag_e friction_reverse[FRICTION_MOTOR_NUM] = {
        MOTOR_DIRECTION_NORMAL,
        MOTOR_DIRECTION_NORMAL,
        MOTOR_DIRECTION_NORMAL,
    };
    for (uint8_t i = 0; i < FRICTION_MOTOR_NUM; i++)
    {
        friction_config.can_init_config.tx_id = i + 1;
        friction_config.controller_setting_init_config.motor_reverse_flag = friction_reverse[i];
        friction_motor[i] = DJIMotorInit(&friction_config);
    }
#endif

    // 图传升降电机(M2006): CAN2, ID4, 机构侧角度环
//     Motor_Init_Config_s video_lift_config = {
//         .can_init_config = {
//             .can_handle = &hcan2,
//             .tx_id = 0x04,
//         },
//         .controller_param_init_config = {
//             .angle_PID = {
//                 .Kp = 2.5f,
//                 .Ki = 0.0f,
//                 .Kd = 0.03f,
//                 .DeadBand = 2.0f,
//                 .Improve = PID_Derivative_On_Measurement | PID_DerivativeFilter,
//                 .MaxOut = 900.0f,
//                 .Derivative_LPF_RC = 0.01f,
//             },
//             .speed_PID = {
//                 .Kp = 18.0f,
//                 .Ki = 0.0f,
//                 .Kd = 0.0f,
//                 .DeadBand = 5.0f,
//                 .Improve = PID_OutputFilter,
//                 .MaxOut = 10000.0f,
//                 .Output_LPF_RC = 0.02f,
//             },
//             .other_angle_feedback_ptr = &video_lift_angle_feedback_deg,
//             .other_speed_feedback_ptr = &video_lift_speed_feedback_deg_s,
//         },
//         .controller_setting_init_config = {
//             .angle_feedback_source = OTHER_FEED,
//             .speed_feedback_source = OTHER_FEED,
//             .outer_loop_type = ANGLE_LOOP,
//             .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
//             .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
//             .feedforward_flag = FEEDFORWARD_NONE,
//         },
//         .motor_type = M2006,
//     };
//     video_lift_motor = DJIMotorInit(&video_lift_config);
//     DJIMotorStop(video_lift_motor);

    // 拨盘电机(4310): 与云台4310使用相同ID,但在另一条CAN上
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 0x01,
            .rx_id = 0x00,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 70.0f,
                .Ki = 0.0f,
                .Kd = 0.8f,
                .Improve = PID_ChangingIntegrationRate | PID_Derivative_On_Measurement | PID_DerivativeFilter,
                .DeadBand = 0.0f,
                .MaxOut = 800.0f,
            },
            .speed_PID = {
                .Kp = 0.01f, // 彻底退回原厂值
                .Ki = 0.05f, 
                .Kd = 0.0f,
                .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter | PID_DerivativeFilter| PID_Derivative_On_Measurement, 
                .IntegralLimit = 4.0f,
                .MaxOut = 10.0f, // 仅放开最大输出力矩(原10.0f -> 14.0f)，允许电机在卡死时发出全部潜力
            },
            .other_angle_feedback_ptr = &loader_angle_feedback_deg,
            .current_feedforward_ptr = &loader_current_feedforward,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED, .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
            .feedforward_flag = CURRENT_FEEDFORWARD,
        },
        .motor_type = DM_4310,
    };
    loader = DMMotorInit(&loader_config);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/**
 * @brief 发射应用主任务
 *
 * 主要流程:
 * 1. 更新摩擦轮目标转速与拨盘在线状态
 * 2. 维护拨盘绝对角度与已确认弹位
 * 3. 执行单发状态机: 推弹到目标角,超时则回到发射前角度并额外反转解卡
 */
void ShootTask()
{
    uint8_t loader_online_now;
    uint8_t loader_allow_cmd_control = 0;
    loader_mode_e cmd_load_mode;
    loader_mode_e effective_load_mode;
    float shoot_now_ms = 0.0f;
    float friction_target_ref;
    float friction_speed_abs = 0.0f;

    // 从cmd获取控制数据
    SubGetMessage(shoot_sub, &shoot_cmd_recv);
    UpdateFrictionProfileByGimbalMode();
    loader_current_feedforward = 0.0f;
    friction_target_ref = GetRequestedFrictionRef();

    // 对shoot mode等于SHOOT_STOP的情况特殊处理,直接停止所有电机(紧急停止)
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        friction_target_ref = 0.0f;
#if !defined(GIMBAL_BOARD)
        for (uint8_t i = 0; i < FRICTION_MOTOR_NUM; i++)
        {
            DJIMotorStop(friction_motor[i]);
        }
#endif
        // 失能时只停 2006，不清空相对零点和目标，避免失能期间切模式后再次进入吊射继续累加
//         DJIMotorStop(video_lift_motor);
        DMMotorStop(loader);
        last_loader_mode = LOAD_STOP;
        loader_ref_initialized = 0;
        loader_angle_valid = 0;
        loader_online_last = 0;
        loader_force_realign = 1;
        single_bullet_hibernate_time_ms = 0.0f;
        single_bullet_dead_time_ms = 0.0f;
        ResetLoaderSingleState();
    }
    else // 恢复运行
    {
#if !defined(GIMBAL_BOARD)
        for (uint8_t i = 0; i < FRICTION_MOTOR_NUM; i++)
        {
            DJIMotorEnable(friction_motor[i]);
        }
#endif
//         DJIMotorEnable(video_lift_motor);
        DMMotorEnable(loader);
//         CommandVideoLiftAngleRef();
    }

    if (friction_target_ref > 0.0f)
    {
        friction_feedforward = friction_feedforward_enabled_value;
        SetFrictionRef(friction_target_ref);
    }
    else
    {
        friction_feedforward = 0.0f;
        SetFrictionRef(0.0f);
    }

#if defined(GIMBAL_BOARD)
    FrictionLinkTask();
#endif

    loader_online_now = (DaemonIsOnline(loader->motor_daemon) && loader->measure.feed_valid);

    if (!loader_online_now)
    {
        loader_online_last = 0;
        loader_ref_initialized = 0;
        loader_angle_valid = 0;
        loader_force_realign = 1;
        single_bullet_hibernate_time_ms = 0.0f;
        single_bullet_dead_time_ms = 0.0f;
        ResetLoaderSingleState();

        DMMotorOuterLoop(loader, SPEED_LOOP);
        DMMotorSetRef(loader, 0.0f);
    }
    else
    {
        if (!loader_online_last)
        {
            // 离线重连/上电第一次在线时,重建角度基准并抑制误触发
            loader_ref_initialized = 0;
            loader_angle_valid = 0;
            loader_force_realign = 1;
            last_loader_mode = shoot_cmd_recv.load_mode;
            ResetLoaderSingleState();
        }
        loader_online_last = 1;

        UpdateLoaderAngleByAbsolutePosition();
        InitLoaderRefByAbsolutePosition();

        if (!loader_ref_initialized)
        {
            DMMotorOuterLoop(loader, SPEED_LOOP);
            DMMotorSetRef(loader, 0.0f);
        }
        else if (loader_force_realign)
        {
            DMMotorOuterLoop(loader, ANGLE_LOOP);
            DMMotorSetRef(loader, loader_target_ref);

            if (fabsf(loader_target_ref - loader_angle_feedback_deg) <= LOADER_ALIGN_EPSILON_DEG)
            {
                loader_force_realign = 0;
            }
        }
        else
        {
            loader_allow_cmd_control = 1;
        }
    }

    if (loader_allow_cmd_control)
    {
        shoot_now_ms = DWT_GetTimeline_ms();
        cmd_load_mode = shoot_cmd_recv.load_mode;
        effective_load_mode = cmd_load_mode;
        friction_speed_abs = GetFrictionAverageSpeedAbs();

        // 单发请求只响应新的按下沿,按住不放不会在冷却结束后再次触发
        if (effective_load_mode == LOAD_1_BULLET && last_loader_mode == LOAD_1_BULLET)
        {
            effective_load_mode = LOAD_STOP;
        }

        if (loader_single_state == LOADER_SINGLE_STATE_IDLE &&
            single_bullet_hibernate_time_ms + single_bullet_dead_time_ms > shoot_now_ms &&
            effective_load_mode == LOAD_1_BULLET)
        {
            effective_load_mode = LOAD_STOP;
        }

        if (effective_load_mode == LOAD_REVERSE)
        {
            ClearLoaderSingleMotionState();
            DMMotorOuterLoop(loader, SPEED_LOOP);
            DMMotorSetRef(loader, -LOADER_SHOOT_DIRECTION * shoot_cmd_recv.shoot_rate * 360.0f * REDUCTION_RATIO_LOADER / NUM_PER_CIRCLE);
        }
        else
        {
            switch (loader_single_state)
            {
            case LOADER_SINGLE_STATE_WAIT_TARGET:
                CommandLoaderAngleRef(loader_target_ref, 1);
                if (fabsf(loader_target_ref - loader_angle_feedback_deg) <= LOADER_STATE_REACHED_EPSILON_DEG)
                {
                    loader_confirmed_ref = loader_target_ref;
                    ClearLoaderSingleMotionState();
                }
                else if ((shoot_now_ms - loader_single_state_start_ms) >= LOADER_FIRE_REACH_TIMEOUT_MS)
                {
                    loader_target_ref = loader_confirmed_ref - LOADER_SHOOT_DIRECTION * LOADER_FIRE_FAIL_REVERSE_DELTA_DEG;
                    loader_single_state = LOADER_SINGLE_STATE_RECOVER_REVERSE;
                    loader_single_state_start_ms = shoot_now_ms;
                    CommandLoaderAngleRef(loader_target_ref, 0);
                }
                break;
            case LOADER_SINGLE_STATE_RECOVER_REVERSE:
                CommandLoaderAngleRef(loader_target_ref, 0);
                if (fabsf(loader_target_ref - loader_angle_feedback_deg) <= LOADER_STATE_REACHED_EPSILON_DEG ||
                    (shoot_now_ms - loader_single_state_start_ms) >= LOADER_RECOVER_TIMEOUT_MS)
                {
                    ClearLoaderSingleMotionState();
                }
                break;
            default:
                switch (effective_load_mode)
                {
                case LOAD_STOP:
                    CommandLoaderAngleRef(loader_target_ref, 0);
                    break;
                case LOAD_1_BULLET:
                    if (IsFrictionReadyForFire(friction_target_ref, friction_speed_abs))
                    {
                        single_bullet_hibernate_time_ms = shoot_now_ms;
                        single_bullet_dead_time_ms = (shoot_cmd_recv.dead_time > 0.0f) ?
                                                         shoot_cmd_recv.dead_time :
                                                         LOADER_ONE_BULLET_DEADTIME_MS_DEFAULT;
                        loader_target_ref = loader_confirmed_ref + LOADER_SHOOT_DIRECTION * LOADER_ONE_BULLET_DELTA_ANGLE;
                        loader_single_state = LOADER_SINGLE_STATE_WAIT_TARGET;
                        loader_single_state_start_ms = shoot_now_ms;
                        CommandLoaderAngleRef(loader_target_ref, 1);
                    }
                    else
                    {
                        CommandLoaderAngleRef(loader_target_ref, 0);
                    }
                    break;
                default:
                    DMMotorOuterLoop(loader, SPEED_LOOP);
                    DMMotorSetRef(loader, 0.0f);
                    break;
                }
                break;
            }
        }
        last_loader_mode = cmd_load_mode;
    }
    else
    {
        // 基准未建立或正在回最近预置位期间,抑制边沿触发
        last_loader_mode = shoot_cmd_recv.load_mode;
    }
    // vofa_data[0] = friction_motor[0]->motor_controller.speed_PID.Pout;
    // vofa_data[1] = friction_motor[0]->motor_controller.speed_PID.Iout;
    // vofa_data[2] = friction_motor[0]->motor_controller.speed_PID.Err;
#if defined(GIMBAL_BOARD)
    vofa_data[3] = FrictionLinkAverageSpeedAbs();
    vofa_data[7] = (float)FrictionLinkMotorOnlineMask();
    vofa_data[11] = FrictionLinkIsOnline() ? 1.0f : 0.0f;
#else
    vofa_data[3] = friction_motor[0]->motor_controller.speed_PID.Measure;
    // vofa_data[4] = friction_motor[1]->motor_controller.speed_PID.Pout;
    // vofa_data[5] = friction_motor[1]->motor_controller.speed_PID.Iout;
    // vofa_data[6] = friction_motor[1]->motor_controller.speed_PID.Err;
    vofa_data[7] = friction_motor[1]->motor_controller.speed_PID.Measure;
    // vofa_data[8] = friction_motor[2]->motor_controller.speed_PID.Pout;
    // vofa_data[9] = friction_motor[2]->motor_controller.speed_PID.Iout;
    // vofa_data[10] = friction_motor[2]->motor_controller.speed_PID.Err;
    vofa_data[11] = friction_motor[2]->motor_controller.speed_PID.Measure;
#endif
    vofa_data[12] = friction_speed_abs;
    // vofa_data[13] = loader->measure.velocity;
    // vofa_data[14] = loader->measure.torque;


    vofa_justfloat_output(vofa_data, 15, &huart6);



    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡弹反馈
    shoot_feedback_data.motor_online_status = GetShootMotorOnlineStatus();
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}
