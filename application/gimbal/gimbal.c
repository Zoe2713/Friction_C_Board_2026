#include "gimbal.h"
#include "robot_def.h"
#include "LK9025.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "dmmotor.h"

static attitude_t *gimbal_IMU_data;
static LKMotorInstance *yaw_motor;
static DMMotorInstance *pitch_motor;

static Publisher_t *gimbal_pub;
static Subscriber_t *gimbal_sub;
static Gimbal_Upload_Data_s gimbal_feedback_data;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;
static float pitch_gravity_comp_ff = 2.0f;

#define YAW_GYRO_ANGLE_KP 0.6f
#define YAW_GYRO_ANGLE_KI 0.0f
#define YAW_GYRO_SPEED_KP 800.0f
#define YAW_GYRO_SPEED_KI 200.0f

#define YAW_HANGING_ANGLE_KP 0.7f
#define YAW_HANGING_ANGLE_KI 0.0f
#define YAW_HANGING_SPEED_KP 800.0f
#define YAW_HANGING_SPEED_KI 0.0f

#define GIMBAL_PITCH_DM_MOTOR_TYPE DM_4310
#define GIMBAL_PITCH_DM_TORQUE_MAX_OUT \
    ((GIMBAL_PITCH_DM_MOTOR_TYPE == DM_4340P) ? DM_4340P_T_MAX : DM_4310_T_MAX)

typedef enum
{
    YAW_PID_PROFILE_UNKNOWN = 0,
    YAW_PID_PROFILE_GYRO,
    YAW_PID_PROFILE_HANGING,
} yaw_pid_profile_e;

static yaw_pid_profile_e yaw_pid_profile = YAW_PID_PROFILE_UNKNOWN;


static uint8_t GetGimbalMotorOnlineStatus(void)
{
    uint8_t status = 0u;

    if (LKMotorIsOnline(yaw_motor))
    {
        status |= MOTOR_STATUS_YAW_ONLINE;
    }

    if (DaemonIsOnline(pitch_motor->motor_daemon) && pitch_motor->measure.feed_valid)
    {
        status |= MOTOR_STATUS_PITCH_ONLINE;
    }

    return status;
}








static gimbal_mode_e last_gimbal_mode = GIMBAL_ZERO_FORCE;

static void ApplyYawPidProfile(yaw_pid_profile_e profile)
{
    if (yaw_pid_profile == profile)
    {
        return;
    }

    if (profile == YAW_PID_PROFILE_HANGING)
    {
        yaw_motor->angle_PID.Kp = YAW_HANGING_ANGLE_KP;
        yaw_motor->angle_PID.Ki = YAW_HANGING_ANGLE_KI;
        yaw_motor->speed_PID.Kp = YAW_HANGING_SPEED_KP;
        yaw_motor->speed_PID.Ki = YAW_HANGING_SPEED_KI;
    }
    else
    {
        yaw_motor->angle_PID.Kp = YAW_GYRO_ANGLE_KP;
        yaw_motor->angle_PID.Ki = YAW_GYRO_ANGLE_KI;
        yaw_motor->speed_PID.Kp = YAW_GYRO_SPEED_KP;
        yaw_motor->speed_PID.Ki = YAW_GYRO_SPEED_KI;
    }

    yaw_motor->angle_PID.Iout = 0.0f;
    yaw_motor->angle_PID.ITerm = 0.0f;
    yaw_motor->speed_PID.Iout = 0.0f;
    yaw_motor->speed_PID.ITerm = 0.0f;
    yaw_pid_profile = profile;
}

void GimbalInit()
{
    gimbal_IMU_data = INS_Init();

    // YAW LK9025
    Motor_Init_Config_s yaw_motor_config = {
        .can_init_config.can_handle = &hcan1,
        .can_init_config.tx_id = 0x01,
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = YAW_GYRO_ANGLE_KP,
                .Ki = YAW_GYRO_ANGLE_KI,
                .Kd = 0,
                .IntegralLimit = 10,
                .CoefA = 7.5f,
                .CoefB = 0.5f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement | PID_ChangingIntegrationRate,
                .MaxOut = 80,
            },
            .speed_PID = {
                .Kp = YAW_GYRO_SPEED_KP,
                .Ki = YAW_GYRO_SPEED_KI,
                .Kd = 0,
                .IntegralLimit = 1000.0f,
                .CoefA = 2.0f,
                .CoefB = 2.0f,
                .Output_LPF_RC = 0.001f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement | PID_ChangingIntegrationRate | PID_OutputFilter,
                .MaxOut = 2000,
            },
            .other_angle_feedback_ptr = &gimbal_IMU_data->YawTotalAngle,
            .other_speed_feedback_ptr = &gimbal_IMU_data->Gyro[2],
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = LK9025,
    };

    // PITCH DM4310. Change GIMBAL_PITCH_DM_MOTOR_TYPE to DM_4340P after the hardware swap.
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 0x01,
            .rx_id = 0x00,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 1.3f,
                .Ki = 1.0f,
                .Kd = 0.015f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement | PID_ChangingIntegrationRate | PID_DerivativeFilter,
                .IntegralLimit = 10,
                .CoefB = 1.5f,
                .CoefA = 2.5f,
                .MaxOut = 50.0f,
                .Derivative_LPF_RC = 0.001f,
            },
            .speed_PID = {
                .Kp = 1.0f,
                .Ki = 0.5f,
                .Kd = 0,
                .CoefB = 0.6f,
                .CoefA = 0.6f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_ChangingIntegrationRate,
                .IntegralLimit = 4.5f,
                .MaxOut = GIMBAL_PITCH_DM_TORQUE_MAX_OUT,
            },

            .other_angle_feedback_ptr = &gimbal_IMU_data->Pitch,
            .other_speed_feedback_ptr = (&gimbal_IMU_data->Gyro[0]),
            .current_feedforward_ptr = &pitch_gravity_comp_ff,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .feedforward_flag = CURRENT_FEEDFORWARD,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
        },
        .motor_type = GIMBAL_PITCH_DM_MOTOR_TYPE,
    };

    yaw_motor = LKMotorInit(&yaw_motor_config);
    pitch_motor = DMMotorInit(&pitch_config);

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

void GimbalTask()
{
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    switch (gimbal_cmd_recv.gimbal_mode)
    {
    case GIMBAL_ZERO_FORCE:
        LKMotorStop(yaw_motor);
        DMMotorStop(pitch_motor);
        break;

    case GIMBAL_GYRO_MODE:
        LKMotorEnable(yaw_motor);
        DMMotorEnable(pitch_motor);
        ApplyYawPidProfile(YAW_PID_PROFILE_GYRO);

        if (last_gimbal_mode == GIMBAL_ENCODER_MODE)
        {
            // 对于 Yaw 轴，需要重置积分并可能切换回陀螺仪参数（现在仅 pitch 需要切换，yaw 保持通用设计）
            yaw_motor->angle_PID.Iout = 0.0f;
            yaw_motor->speed_PID.Iout = 0.0f;
            yaw_motor->speed_PID.Output_LPF_RC = 0.001f;
        }

        yaw_motor->motor_settings.angle_feedback_source = OTHER_FEED;
        yaw_motor->motor_settings.speed_feedback_source = OTHER_FEED;
        pitch_motor->motor_settings.angle_feedback_source = OTHER_FEED;
        pitch_motor->motor_settings.speed_feedback_source = OTHER_FEED;
        pitch_motor->other_speed_feedback_ptr = &gimbal_IMU_data->Gyro[0];
        pitch_motor->current_feedforward_ptr = &pitch_gravity_comp_ff; // 恢复重力系前馈
        pitch_motor->motor_settings.feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE;
        pitch_motor->motor_settings.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
        LKMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw);
        DMMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
        break;

    case GIMBAL_ENCODER_MODE:
        LKMotorEnable(yaw_motor);
        DMMotorEnable(pitch_motor);
        ApplyYawPidProfile(YAW_PID_PROFILE_HANGING);

        // 只要是在编码器模式，就在底层动态将 IMU 坐标的目标翻译成单台电机需要的机械坐标
        LKMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw);
        
        if (last_gimbal_mode != GIMBAL_ENCODER_MODE)
        {
            yaw_motor->angle_PID.Iout = 0.0f;
            yaw_motor->speed_PID.Iout = 0.0f;
            yaw_motor->speed_PID.Output_LPF_RC = 0.01f;
        }

        yaw_motor->motor_settings.angle_feedback_source = MOTOR_FEED;
        yaw_motor->motor_settings.speed_feedback_source = MOTOR_FEED;
        
        // Pitch 轴维持 IMU 模式配置
        pitch_motor->motor_settings.angle_feedback_source = OTHER_FEED;
        pitch_motor->motor_settings.speed_feedback_source = OTHER_FEED;
        pitch_motor->other_speed_feedback_ptr = &gimbal_IMU_data->Gyro[0];
        pitch_motor->motor_settings.feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE;
        pitch_motor->motor_settings.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
        
        DMMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
        break;

    default:
        break;
    }

    gimbal_feedback_data.gimbal_imu_data = *gimbal_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = yaw_motor->measure.angle_single_round;
    gimbal_feedback_data.yaw_motor_total_angle = yaw_motor->measure.total_angle;
    gimbal_feedback_data.pitch_motor_total_angle = pitch_motor->measure.total_angle;
    gimbal_feedback_data.motor_online_status = GetGimbalMotorOnlineStatus();
    last_gimbal_mode = gimbal_cmd_recv.gimbal_mode;

    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}
