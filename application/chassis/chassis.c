/**
 * @file chassis.c
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 底盘应用,负责接收robot_cmd的控制命令并根据命令进行运动学解算,得到输出
 *        注意底盘采取右手系,对于平面视图,底盘纵向运动的正前方为x正方向;横向运动的右侧为y正方向
 *
 * @version 0.1
 * @date 2022-12-04
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "chassis.h"
#include "robot_def.h"
#include "power_control.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"
#include "servo_motor.h"
#include "buzzer.h"

#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"

/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长

#define SQRT2 1.41421356237f
#define CHASSIS_REFEREE_FALLBACK_POWER_LIMIT_W 40.0f
#define CHASSIS_BUFFER_ENERGY_TARGET_J 50.0f
#define CHASSIS_SUPERCAP_POWER_BOOST_W 80.0f
#define CHASSIS_SUPERCAP_REFEREE_MARGIN_W 5.0f
#define CHASSIS_CATERPILLAR_MOTOR_ENABLED 0
#define CHASSIS_SERVO_ENABLED 0

/* 实机参数从robot_def.h读取 */
static const float kWheelToCoreDistance[4] = {
    CHASSIS_FORCE_WHEEL_TO_CORE_LF_M,
    CHASSIS_FORCE_WHEEL_TO_CORE_LB_M,
    CHASSIS_FORCE_WHEEL_TO_CORE_RB_M,
    CHASSIS_FORCE_WHEEL_TO_CORE_RF_M,
};

/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */
#ifdef CHASSIS_BOARD // 如果是底盘板,使用板载IMU获取底盘转动角速度
#include "can_comm.h"
#include "ins_task.h"
static CANCommInstance *chasiss_can_comm; // 双板通信CAN comm
static BuzzzerInstance *chassis_buzzer;   // 底盘蜂鸣器
static uint16_t alarm_counter = 0;        // 双板通信离线报警计数
attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD
#ifdef ONE_BOARD
static Publisher_t *chassis_pub;                    // 用于发布底盘的数据
static Subscriber_t *chassis_sub;                   // 用于订阅底盘的控制命令
#endif                                              // !ONE_BOARD
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;         // 底盘接收到的控制命令
#if CHASSIS_SERVO_ENABLED
static ServoInstance *servo_left, *servo_right;            // 两个舵机实例 left right
#endif
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数据

static PIDInstance buffer_PID;    // 用于底盘的缓冲能量PID
static PIDInstance gimbal_follow; // 云台跟随PID

static PIDInstance chassis_vx_pid;
static PIDInstance chassis_vy_pid;
static PIDInstance chassis_vw_pid;

static referee_info_t *referee_data;       // 用于获取裁判系统的数据
static Referee_Interactive_info_t ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI
static SuperCapInstance *super_cap_instance; // 超级电容实例

static DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb; // left right forward back

#if CHASSIS_CATERPILLAR_MOTOR_ENABLED
static DJIMotorInstance *motor_left, *motor_right; // 履带电机, left right
#endif


/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static float chassis_vx, chassis_vy;                    // 将云台系的速度投影到底盘
static float Now_Velocity_X, Now_Velocity_Y, Now_Omega; // 当前底盘速度估计

static float target_omega[4];
static float now_omega[4];
static float force_x, force_y, torque_omega;
static float wheel_tau_nm[4];
static float tempforce[4];
static uint8_t chassis_drive_offline_stop = 0u;

static float GetRefereeChassisPowerLimit(void)
{
    float power_limit = CHASSIS_REFEREE_FALLBACK_POWER_LIMIT_W;

    if (referee_data == NULL)
    {
        return power_limit;
    }

    if (referee_data->GameRobotState.chassis_power_limit > 0u)
    {
        power_limit = (float)referee_data->GameRobotState.chassis_power_limit;
    }

    return power_limit;
}

static float GetChassisBufferPowerOffset(void)
{
    float power_offset = 0.0f;

    if (referee_data == NULL)
    {
        return power_offset;
    }

    power_offset = PIDCalculate(&buffer_PID, (float)referee_data->PowerHeatData.buffer_energy, CHASSIS_BUFFER_ENERGY_TARGET_J);
    if (power_offset < 0.0f)
    {
        power_offset = 0.0f;
    }

    return power_offset;
}

static uint8_t AreAllChassisDriveMotorsOnline(void)
{
    return (uint8_t)(DaemonIsOnline(motor_lf->daemon) &&
                     DaemonIsOnline(motor_lb->daemon) &&
                     DaemonIsOnline(motor_rb->daemon) &&
                     DaemonIsOnline(motor_rf->daemon));
}

static uint8_t GetChassisMotorOnlineStatus(void)
{
    return AreAllChassisDriveMotorsOnline() ? MOTOR_STATUS_CHASSIS_ONLINE : 0u;
}

static void ForceChassisZeroForce(void)
{
    chassis_cmd_recv.chassis_mode = CHASSIS_ZERO_FORCE;
    chassis_cmd_recv.vx = 0.0f;
    chassis_cmd_recv.vy = 0.0f;
    chassis_cmd_recv.wz = 0.0f;
    chassis_cmd_recv.chassis_rotate_speed = 0.0f;
}

static void ComputeTargetWheelOmega(float vx, float vy, float wz, float out_omega_wheel[4])
{
    float s0 = vx + vy + wz * kWheelToCoreDistance[0];
    float s1 = vx - vy + wz * kWheelToCoreDistance[1];
    float s2 = -vx - vy + wz * kWheelToCoreDistance[2];
    float s3 = -vx + vy + wz * kWheelToCoreDistance[3];

    out_omega_wheel[0] = s0 / CHASSIS_FORCE_WHEEL_RADIUS_M;
    out_omega_wheel[1] = s1 / CHASSIS_FORCE_WHEEL_RADIUS_M;
    out_omega_wheel[2] = s2 / CHASSIS_FORCE_WHEEL_RADIUS_M;
    out_omega_wheel[3] = s3 / CHASSIS_FORCE_WHEEL_RADIUS_M;
}

static void EstimateSpeed()
{
    // 轮切向线速度: [deg/s] -> [rad/s] -> [m/s]
    const float aps2wheel_ms = (DEGREE_2_RAD / CHASSIS_FORCE_REDUCTION_RATIO_WHEEL) * CHASSIS_FORCE_WHEEL_RADIUS_M;

    float s[4];
    s[0] = motor_lf->measure.speed_aps * aps2wheel_ms;
    s[1] = motor_lb->measure.speed_aps * aps2wheel_ms;
    s[2] = motor_rb->measure.speed_aps * aps2wheel_ms;
    s[3] = motor_rf->measure.speed_aps * aps2wheel_ms;

    // 麦轮逆运动学
    Now_Velocity_Y = (s[0] - s[1] - s[2] + s[3]) * 0.25f;
    Now_Velocity_X = (s[0] + s[1] - s[2] - s[3]) * 0.25f;

    Now_Omega = 0.25f * (s[0] / kWheelToCoreDistance[0] +
                         s[1] / kWheelToCoreDistance[1] +
                         s[2] / kWheelToCoreDistance[2] +
                         s[3] / kWheelToCoreDistance[3]);
}

static void ChassisOutputDynamic()
{
    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    {
        chassis_vx_pid.Iout = 0;
        chassis_vy_pid.Iout = 0;
        chassis_vw_pid.Iout = 0;
        force_x = 0;
        force_y = 0;
        torque_omega = 0;
    }
    else
    {
        force_x = PIDCalculate(&chassis_vx_pid, Now_Velocity_X, chassis_vx);
        force_y = PIDCalculate(&chassis_vy_pid, Now_Velocity_Y, chassis_vy);
        torque_omega = PIDCalculate(&chassis_vw_pid, Now_Omega, chassis_cmd_recv.wz);
    }

    ComputeTargetWheelOmega(chassis_vx, chassis_vy, chassis_cmd_recv.wz, target_omega);

    const float motor_to_wheel_radps = (DEGREE_2_RAD / CHASSIS_FORCE_REDUCTION_RATIO_WHEEL);
    now_omega[0] = motor_lf->measure.speed_aps * motor_to_wheel_radps;
    now_omega[1] = motor_lb->measure.speed_aps * motor_to_wheel_radps;
    now_omega[2] = motor_rb->measure.speed_aps * motor_to_wheel_radps;
    now_omega[3] = motor_rf->measure.speed_aps * motor_to_wheel_radps;

    wheel_tau_nm[0] = ((force_x + force_y) * 0.25f + torque_omega / (4.0f * kWheelToCoreDistance[0])) * CHASSIS_FORCE_WHEEL_RADIUS_M +
                      CHASSIS_FORCE_WHEEL_SPEED_LIMIT_DAMP * (target_omega[0] - now_omega[0]);
    wheel_tau_nm[1] = ((force_x - force_y) * 0.25f + torque_omega / (4.0f * kWheelToCoreDistance[1])) * CHASSIS_FORCE_WHEEL_RADIUS_M +
                      CHASSIS_FORCE_WHEEL_SPEED_LIMIT_DAMP * (target_omega[1] - now_omega[1]);
    wheel_tau_nm[2] = ((-force_x - force_y) * 0.25f + torque_omega / (4.0f * kWheelToCoreDistance[2])) * CHASSIS_FORCE_WHEEL_RADIUS_M +
                      CHASSIS_FORCE_WHEEL_SPEED_LIMIT_DAMP * (target_omega[2] - now_omega[2]);
    wheel_tau_nm[3] = ((-force_x + force_y) * 0.25f + torque_omega / (4.0f * kWheelToCoreDistance[3])) * CHASSIS_FORCE_WHEEL_RADIUS_M +
                      CHASSIS_FORCE_WHEEL_SPEED_LIMIT_DAMP * (target_omega[3] - now_omega[3]);

    tempforce[0] = (wheel_tau_nm[0] / CHASSIS_FORCE_MOTOR_TORQUE_CONST_OUT) * 1000.0f;
    tempforce[1] = (wheel_tau_nm[1] / CHASSIS_FORCE_MOTOR_TORQUE_CONST_OUT) * 1000.0f;
    tempforce[2] = (wheel_tau_nm[2] / CHASSIS_FORCE_MOTOR_TORQUE_CONST_OUT) * 1000.0f;
    tempforce[3] = (wheel_tau_nm[3] / CHASSIS_FORCE_MOTOR_TORQUE_CONST_OUT) * 1000.0f;

    for (uint8_t i = 0; i < 4; ++i)
    {
        LIMIT_MIN_MAX(tempforce[i], -15000.0f, 15000.0f);
    }

    DJIMotorSetRef(motor_lf, tempforce[0]);
    DJIMotorSetRef(motor_lb, tempforce[1]);
    DJIMotorSetRef(motor_rb, tempforce[2]);
    DJIMotorSetRef(motor_rf, tempforce[3]);
}

void ChassisInit()
{
    // 四个轮子的参数一样,改tx_id和反转标志位即可
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan2,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 4.5f,
                .Ki = 0.0f,
                .Kd = 0.01f,
                .IntegralLimit = 3000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement | PID_OutputFilter,
                .MaxOut = 15000,
                .Output_LPF_RC = 0.3f,
                
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = OPEN_LOOP,
            .close_loop_type = OPEN_LOOP,
        },
        .motor_type = M3508,
    };

    // 按 Hero2024 实机映射：LF=1, LB=2, RB=4, RF=3
    chassis_motor_config.can_init_config.tx_id = 1;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_lf = PowerControlInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 2;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_lb = PowerControlInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 4;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_rb = PowerControlInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 3;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_rf = PowerControlInit(&chassis_motor_config);

#if CHASSIS_CATERPILLAR_MOTOR_ENABLED
    // 履带电机
    Motor_Init_Config_s caterpillar_motor_config = {
        .can_init_config.can_handle = &hcan2,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 4.5f,
                .Ki = 0.0f,
                .Kd = 0.05f,
                .IntegralLimit = 3000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement | PID_OutputFilter,
                .MaxOut = 12000,
                .Output_LPF_RC = 0.3f,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
        },
        .motor_type = M3508,

    };

    caterpillar_motor_config.can_init_config.tx_id = 5;
    caterpillar_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_left = DJIMotorInit(&caterpillar_motor_config);

    caterpillar_motor_config.can_init_config.tx_id = 6;
    caterpillar_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_right = DJIMotorInit(&caterpillar_motor_config);
#endif
    PID_Init_Config_s follow_gimbal_config = {
        .Kp = 0.6f,
        .Ki = 0.0f,
        .Kd = 0.001f,
        .Output_LPF_RC = 0.04f,
        .Derivative_LPF_RC = 0.04f,
        .IntegralLimit = 100,
        .CoefA = 5,
        .CoefB = 6,
        .DeadBand = 0,
        .Improve = PID_DerivativeFilter | PID_Derivative_On_Measurement | PID_OutputFilter |
                   PID_ChangingIntegrationRate | PID_Trapezoid_Intergral | PID_Integral_Limit,
        .MaxOut = 15,
    };
    PIDInit(&gimbal_follow, &follow_gimbal_config);

    PID_Init_Config_s Buffer_pid_conf = {
        .Kp = 5.0f,
        .Ki = 0.0f,
        .Kd = 0.1f,
        .Output_LPF_RC = 0.01f,
        .Derivative_LPF_RC = 0.01f,
        .IntegralLimit = 100.0f,
        .CoefA = 5.0f,
        .CoefB = 6.0f,
        .Improve = PID_DerivativeFilter | PID_Derivative_On_Measurement | PID_OutputFilter |
                   PID_ChangingIntegrationRate | PID_Trapezoid_Intergral | PID_Integral_Limit,
        .MaxOut = 30.0f,
    };
    PIDInit(&buffer_PID, &Buffer_pid_conf);

    PID_Init_Config_s vx_pid_conf = {
        .Kp = 60.0f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Output_LPF_RC = 0.005f,
        .Derivative_LPF_RC = 0.005f,
        .IntegralLimit = 30,
        .CoefA = 1,
        .CoefB = 1,
        .DeadBand = 0,
        .Improve = PID_OutputFilter | PID_ChangingIntegrationRate | PID_Trapezoid_Intergral | PID_Integral_Limit,
        .MaxOut = 100,
    };
    PIDInit(&chassis_vx_pid, &vx_pid_conf);

    PID_Init_Config_s vy_pid_conf = {
        .Kp = 60.0f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Output_LPF_RC = 0.005f,
        .Derivative_LPF_RC = 0.005f,
        .IntegralLimit = 30,
        .CoefA = 1,
        .CoefB = 1,
        .DeadBand = 0,
        .Improve = PID_OutputFilter | PID_ChangingIntegrationRate | PID_Trapezoid_Intergral | PID_Integral_Limit,
        .MaxOut = 100,
    };
    PIDInit(&chassis_vy_pid, &vy_pid_conf);

    PID_Init_Config_s wz_pid_conf = {
        .Kp = 30.0f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Output_LPF_RC = 0.005f,
        .Derivative_LPF_RC = 0.005f,
        .IntegralLimit = 30,
        .CoefA = 1,
        .CoefB = 1,
        .DeadBand = 0,
        .Improve = PID_OutputFilter | PID_ChangingIntegrationRate | PID_Trapezoid_Intergral | PID_Integral_Limit,
        .MaxOut = 50,
    };
    PIDInit(&chassis_vw_pid, &wz_pid_conf);

    referee_data = UITaskInit(&huart6, &ui_data); // 裁判系统初始化,会同时初始化UI

    // 超级电容链路接口先铺好,当前阶段暂不启用真实初始化
    SuperCap_Init_Config_s supercap_config = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x50,
            .rx_id = 0x51,
        },
    };
    super_cap_instance = SuperCapInit(&supercap_config);

#if CHASSIS_SERVO_ENABLED
    // 左右舵机引脚交换测试
    // 原来：Left->CH1, Right->CH2
    // 现在：Left->CH2, Right->CH1
    Servo_Init_Config_s servo_conf = {
        .pwm_init_config = {
            .htim = &htim1,
            .channel = TIM_CHANNEL_2,
            .period = 0.02f,
            .dutyratio = 0.0f,
        },
        .servo_type = PWM_Servo,
        .servo_id = 0,
        .max_angle = 300.0f,
    };
    servo_left = ServoInit(&servo_conf);

    servo_conf.pwm_init_config.channel = TIM_CHANNEL_1;
    servo_conf.servo_id = 1;
    servo_conf.pwm_init_config.dutyratio = 0.0f;
    servo_right = ServoInit(&servo_conf);

    // 上电后先停 PWM，避免舵机立即上力。
    PWMStop(servo_left->pwm_instance);
    PWMStop(servo_right->pwm_instance);
#endif
#ifdef CHASSIS_BOARD
    Chassis_IMU_data = INS_Init(); // 底盘IMU初始化

    Buzzer_config_s buzzer_config = {
        .alarm_level = ALARM_LEVEL_MEDIUM,
        .octave = OCTAVE_7,
        .loudness = 0.8f,
    };
    chassis_buzzer = BuzzerRegister(&buzzer_config);

    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
        .daemon_count = 50,
    };
    chasiss_can_comm = CANCommInit(&comm_conf); // can comm初始化
#endif // CHASSIS_BOARD

#ifdef ONE_BOARD
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif
}

/* 机器人底盘控制核心任务 */
void ChassisTask()
{
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chasiss_can_comm);
    AlarmSetStatus(chassis_buzzer, ALARM_OFF);
    if (!CANCommIsOnline(chasiss_can_comm))
    {
        chassis_cmd_recv.chassis_mode = CHASSIS_ZERO_FORCE;
        chassis_cmd_recv.motor_online_status = 0u;
        alarm_counter++;
        if (alarm_counter > 50)
        {
            AlarmSetStatus(chassis_buzzer, ALARM_ON);
            if (alarm_counter > 100)
            {
                alarm_counter = 0;
            }
        }
        else
        {
            AlarmSetStatus(chassis_buzzer, ALARM_OFF);
        }
    }
    else
    {
        alarm_counter = 0;
    }
#endif

    uint8_t chassis_motor_status = GetChassisMotorOnlineStatus();
    if ((chassis_motor_status & MOTOR_STATUS_CHASSIS_ONLINE) == 0u)
    {
        ForceChassisZeroForce();
        if (!chassis_drive_offline_stop)
        {
            LOGERROR("[chassis] drive motor offline, chassis zero force");
            chassis_drive_offline_stop = 1u;
        }
    }
    else if (chassis_drive_offline_stop)
    {
        LOGINFO("[chassis] drive motors recovered");
        chassis_drive_offline_stop = 0u;
    }

    // 底盘实际限功率与发送给超电的裁判功率基线分开计算，
    // 避免把超电功率增益再次下发给超电模块。
    float referee_power_limit = GetRefereeChassisPowerLimit();
    float chassis_power_limit = referee_power_limit;

    if ((super_cap_instance != NULL) && (super_cap_instance->cap_msg.SuperCapReady == READY))
    {
        if (chassis_cmd_recv.cap_enable_flag != 0u)
        {
            chassis_power_limit += CHASSIS_SUPERCAP_POWER_BOOST_W;
        }
    }
    else
    {
        chassis_power_limit -= GetChassisBufferPowerOffset();
        if (chassis_power_limit < 0.0f)
        {
            chassis_power_limit = 0.0f;
        }
    }
    SetPowerLimit(chassis_power_limit);

    // 同步超电控制帧：使能位恒为开启，功率限制保持裁判系统基线。
    if (super_cap_instance != NULL)
    {
        uint8_t cap_power_limit = (uint8_t)CLAMP(referee_power_limit - CHASSIS_SUPERCAP_REFEREE_MARGIN_W, 0.0f, 255.0f);
        SuperCapSetPowerLimit(super_cap_instance, cap_power_limit);
        SuperCapEnable(super_cap_instance);
    }

#if CHASSIS_SERVO_ENABLED
    static uint8_t servo_active = 0;

    if (chassis_cmd_recv.claw_state == 1)
    {
        if (servo_active == 0)
        {
            servo_active = 1;
            PWMStart(servo_left->pwm_instance);
            PWMStart(servo_right->pwm_instance);
        }
        ServoSetAngle(servo_left, 100.0f);
        ServoSetAngle(servo_right, 110.0f);
    }
    else if (servo_active)
    {
        ServoSetAngle(servo_left, 190.0f);
        ServoSetAngle(servo_right, 20.0f);
    }
#endif

    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    {
        DJIMotorStop(motor_lf);
        DJIMotorStop(motor_rf);
        DJIMotorStop(motor_lb);
        DJIMotorStop(motor_rb);
#if CHASSIS_CATERPILLAR_MOTOR_ENABLED
        DJIMotorStop(motor_left);
        DJIMotorStop(motor_right);
#endif
    }
    else
    {
        DJIMotorEnable(motor_lf);
        DJIMotorEnable(motor_rf);
        DJIMotorEnable(motor_lb);
        DJIMotorEnable(motor_rb);
#if CHASSIS_CATERPILLAR_MOTOR_ENABLED
        if(chassis_cmd_recv.chassis_mode == CHASSIS_CATERPILLAR)
        {
            DJIMotorEnable(motor_left);
            DJIMotorEnable(motor_right);
        }
        else
        { // 非履带模式停止履带
             DJIMotorStop(motor_left);
             DJIMotorStop(motor_right);
        }
#endif
    }

    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_NO_FOLLOW:
        // 保持robot_cmd下发的wz，不做覆盖（便于底盘测试）
        break;

    case CHASSIS_FOLLOW_GIMBAL_YAW:
        chassis_cmd_recv.wz = -PIDCalculate(&gimbal_follow, chassis_cmd_recv.offset_angle, 0.0f);
        break;

    case CHASSIS_ROTATE:
        if (chassis_cmd_recv.chassis_rotate_speed > 0)
            chassis_cmd_recv.wz = chassis_cmd_recv.chassis_rotate_speed;
        else
            chassis_cmd_recv.wz = 12.0f;
        break;

    case CHASSIS_CATERPILLAR:
#if CHASSIS_CATERPILLAR_MOTOR_ENABLED
        // 履带模式, 控制履带电机旋转
        // 假设履带电机控制速度，单位与其他电机统一(比如rpm或线性速度映射)
        // 这里的 vx 单位通常是 m/s，需要转换为电机的控制量
        // 如果 motor_left/right 是 M3508，speed_PID 目标值通常是 rpm
        // 这里做一个简单的映射，假设 Vx=1.0m/s 对应 3000rpm (需要根据实际机械结构调整)
        {
            float caterpillar_speed = chassis_cmd_recv.vx * 24000.0f; 
            DJIMotorSetRef(motor_left, caterpillar_speed);
            DJIMotorSetRef(motor_right, -1.0f*caterpillar_speed);
        }
#endif
        chassis_cmd_recv.wz = -PIDCalculate(&gimbal_follow, chassis_cmd_recv.offset_angle, 0.0f);
        break;

    default:
        break;
    }

    // 将云台坐标系速度映射到底盘坐标系
    float cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    float sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_vx = chassis_cmd_recv.vx * cos_theta - chassis_cmd_recv.vy * sin_theta;
    chassis_vy = chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;

    EstimateSpeed();
    ChassisOutputDynamic();

    // 回传给cmd的数据（用于视觉/热量/急停联动）
    float bullet_speed = referee_data->ShootData.bullet_speed;
    LIMIT_MIN_MAX(bullet_speed, BULLET_SPEED_MIN, BULLET_SPEED_MAX);

    chassis_feedback_data.gimbal_pitch_compensation = FLOAT_TO_UINT8(0.0f, GIMBAL_PITCH_COMP_MIN, GIMBAL_PITCH_COMP_MAX);
    chassis_feedback_data.gun_cooling_value = referee_data->GameRobotState.shooter_barrel_cooling_value;
    chassis_feedback_data.gun_heat_limit = referee_data->GameRobotState.shooter_barrel_heat_limit;
    if (chassis_feedback_data.gun_heat_limit > referee_data->PowerHeatData.shooter_42mm_barrel_heat)
    {
        chassis_feedback_data.rest_heat = chassis_feedback_data.gun_heat_limit -
                                          referee_data->PowerHeatData.shooter_42mm_barrel_heat;
    }
    else
    {
        chassis_feedback_data.rest_heat = 0u;
    }
    chassis_feedback_data.bullet_speed = FLOAT_TO_UINT8(bullet_speed, BULLET_SPEED_MIN, BULLET_SPEED_MAX);
    chassis_feedback_data.game_status = referee_data->GameState.game_progress;
    chassis_feedback_data.enemy_color = referee_data->GameRobotState.robot_id > 7 ? 1 : 0;
    chassis_feedback_data.robot_alive_flag = referee_data->GameRobotState.power_management_gimbal_output;
    chassis_feedback_data.supercap_state = 0u;
    chassis_feedback_data.motor_online_status = chassis_motor_status;

    if (super_cap_instance != NULL)
    {
        chassis_feedback_data.supercap_state = (super_cap_instance->cap_msg.SuperCapReady == READY) ? 1u : 0u;
    }

    // UI 数据通路
    ui_data.chassis_mode = chassis_cmd_recv.chassis_mode;
    ui_data.loader_mode = chassis_cmd_recv.load_mode;
    ui_data.friction_mode = chassis_cmd_recv.friction_mode;
    ui_data.vision_mode = chassis_cmd_recv.auto_aim_mode;
    ui_data.vision_status = chassis_cmd_recv.auto_aim_status;
    ui_data.shoot_rate_mode = chassis_cmd_recv.shoot_rate_mode;
    ui_data.offset_angle = chassis_cmd_recv.offset_angle;
    ui_data.cap_enable_flag = chassis_cmd_recv.cap_enable_flag;
    ui_data.robot_state = (chassis_cmd_recv.is_emergency_stop || chassis_drive_offline_stop) ? ROBOT_STOP : ROBOT_READY;
    ui_data.shoot_heat = referee_data->PowerHeatData.shooter_42mm_barrel_heat;
    ui_data.shoot_heat_limit = referee_data->GameRobotState.shooter_barrel_heat_limit;
    ui_data.ui_mode = chassis_cmd_recv.ui_refresh_flag;
    ui_data.motor_online_status = (uint8_t)(chassis_cmd_recv.motor_online_status & ~MOTOR_STATUS_CHASSIS_ONLINE);
    ui_data.motor_online_status |= chassis_motor_status;
    if (super_cap_instance != NULL)
    {
        ui_data.Chassis_Power_Data.super_cap_state = super_cap_instance->cap_msg.SuperCapState;
        ui_data.Chassis_Power_Data.super_cap_ready = super_cap_instance->cap_msg.SuperCapReady;
        ui_data.Chassis_Power_Data.supercap_energy_percent = super_cap_instance->cap_msg.SuperCapEnergy;
    }
    else
    {
        ui_data.Chassis_Power_Data.super_cap_state = CAN_OFFLINE;
        ui_data.Chassis_Power_Data.super_cap_ready = UNREADY;
        ui_data.Chassis_Power_Data.supercap_energy_percent = 0;
    }
    ui_data.friction_speed_target = chassis_cmd_recv.friction_speed_target;
    ui_data.target_id = chassis_cmd_recv.target_id;

#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    if (CANCommIsOnline(chasiss_can_comm))
    {
        CANCommSend(chasiss_can_comm, (void *)&chassis_feedback_data);
    }
#endif

    // 周期下发超电CAN控制帧，避免总线占用过高。
    if (super_cap_instance != NULL)
    {
        static uint8_t supercap_send_div = 0u;
        if (supercap_send_div >= 1u)
        {
            SuperCapSend(super_cap_instance);
            supercap_send_div = 0u;
        }
        else
        {
            supercap_send_div++;
        }
    }
}
