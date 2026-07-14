#include "LK9025.h"
#include "stdlib.h"
#include "general_def.h"
#include "daemon.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "can.h"  // for hcan1

static uint8_t idx;
static LKMotorInstance *lkmotor_instance[LK_MOTOR_MX_CNT] = {NULL};

/**
 * @brief 电机反馈报文解析
 *
 * @param _instance 发生中断的caninstance
 */
static void LKMotorDecode(CANInstance *_instance)
{
    LKMotorInstance *motor = (LKMotorInstance *)_instance->id; // 通过caninstance保存的father id获取对应的motorinstance
    LKMotor_Measure_t *measure = &motor->measure;
    uint8_t *rx_buff = _instance->rx_buff;

    // 处理各种命令的回复，喂狗保持在线
    // 0x9B清除错误, 0x9D读取状态, 0x30/0x31 PID相关, 0x88使能, 0x80停止
    if (rx_buff[0] == 0x9B || rx_buff[0] == 0x9D || rx_buff[0] == 0x30 || 
        rx_buff[0] == 0x31 || rx_buff[0] == 0x88 || rx_buff[0] == 0x80)
    {
        DaemonReload(motor->daemon);
        return;
    }

    // 只处理0xA1扭矩控制的回复，更新测量数据
    if (rx_buff[0] != 0xA1)
        return;  // 忽略其他命令的回复

    DaemonReload(motor->daemon); // 喂狗
    measure->feed_dt = DWT_GetDeltaT(&measure->feed_dwt_cnt);

    measure->last_ecd = measure->ecd;
    measure->ecd = (uint16_t)((rx_buff[7] << 8) | rx_buff[6]);

    measure->angle_single_round = ECD_ANGLE_COEF_LK * measure->ecd;

    measure->speed_rads = (1 - SPEED_SMOOTH_COEF_LK) * measure->speed_rads +
                          DEGREE_2_RAD * SPEED_SMOOTH_COEF_LK * (float)((int16_t)(rx_buff[5] << 8 | rx_buff[4]));

    measure->real_current = (1 - CURRENT_SMOOTH_COEF) * measure->real_current +
                            CURRENT_SMOOTH_COEF * (float)((int16_t)(rx_buff[3] << 8 | rx_buff[2]));

    measure->temperature = rx_buff[1];

    if (measure->ecd - measure->last_ecd > 32768)
        measure->total_round--;
    else if (measure->ecd - measure->last_ecd < -32768)
        measure->total_round++;
    measure->total_angle = measure->total_round * 360 + measure->angle_single_round;
}

static void LKMotorLostCallback(void *motor_ptr)
{
    LKMotorInstance *motor = (LKMotorInstance *)motor_ptr;
    LOGWARNING("[LKMotor] motor lost, id: %d", motor->motor_can_ins->tx_id);
}

LKMotorInstance *LKMotorInit(Motor_Init_Config_s *config)
{
    LKMotorInstance *motor = (LKMotorInstance *)malloc(sizeof(LKMotorInstance));
    memset(motor, 0, sizeof(LKMotorInstance));

    motor->motor_settings = config->controller_setting_init_config;
    PIDInit(&motor->current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&motor->speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&motor->angle_PID, &config->controller_param_init_config.angle_PID);
    motor->other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    motor->other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;

    config->can_init_config.id = motor;
    config->can_init_config.can_module_callback = LKMotorDecode;
    config->can_init_config.rx_id = 0x140 + config->can_init_config.tx_id;  // 电机反馈ID: 0x141, 0x142...
    config->can_init_config.tx_id = 0x140 + config->can_init_config.tx_id;  // 单电机命令ID: 0x141, 0x142...
    motor->motor_can_ins = CANRegister(&config->can_init_config);
    
    LKMotorEnable(motor);
    DWT_GetDeltaT(&motor->measure.feed_dwt_cnt);
    lkmotor_instance[idx++] = motor;

    Daemon_Init_Config_s daemon_config = {
        .callback = LKMotorLostCallback,
        .owner_id = motor,
        .reload_count = 20, // 200ms，增加超时时间防止误判离线
    };
    motor->daemon = DaemonRegister(&daemon_config);

    return motor;
}

/* 使用单电机扭矩控制命令(0xA1)发送数据 */
void LKMotorControl()
{
    float pid_measure, pid_ref;
    int16_t set;
    LKMotorInstance *motor;
    LKMotor_Measure_t *measure;
    Motor_Control_Setting_s *setting;

    // 简化初始化：只发送使能命令一次
    static uint8_t init_done = 0;
    static uint32_t init_tick = 0;
    
    if (!init_done && idx > 0)
    {
        if (init_tick == 0)
        {
            init_tick = DWT_GetTimeline_ms();
            // 发送使能命令
            for (size_t i = 0; i < idx; ++i)
            {
                motor = lkmotor_instance[i];
                motor->motor_can_ins->tx_buff[0] = 0x88;  // 运行命令
                motor->motor_can_ins->tx_buff[1] = 0x00;
                motor->motor_can_ins->tx_buff[2] = 0x00;
                motor->motor_can_ins->tx_buff[3] = 0x00;
                motor->motor_can_ins->tx_buff[4] = 0x00;
                motor->motor_can_ins->tx_buff[5] = 0x00;
                motor->motor_can_ins->tx_buff[6] = 0x00;
                motor->motor_can_ins->tx_buff[7] = 0x00;
                CANTransmit(motor->motor_can_ins, 1.0f);
            }
            return;
        }
        else if (DWT_GetTimeline_ms() - init_tick > 100)
        {
            init_done = 1;
        }
        else
        {
            return;
        }
    }

    for (size_t i = 0; i < idx; ++i)
    {
        motor = lkmotor_instance[i];
        measure = &motor->measure;
        setting = &motor->motor_settings;
        pid_ref = motor->pid_ref;
        if (setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            pid_ref *= -1;

        if ((setting->close_loop_type & ANGLE_LOOP) && setting->outer_loop_type == ANGLE_LOOP)
        {
            if (setting->angle_feedback_source == OTHER_FEED && motor->other_angle_feedback_ptr != NULL)
                pid_measure = *motor->other_angle_feedback_ptr;
            else
                pid_measure = measure->total_angle;  // MOTOR_FEED下使用连续总角度,避免跨圈跳变
            pid_ref = PIDCalculate(&motor->angle_PID, pid_measure, pid_ref);
            if ((setting->feedforward_flag & SPEED_FEEDFORWARD) && motor->speed_feedforward_ptr != NULL)
                pid_ref += *motor->speed_feedforward_ptr;
        }

        if ((setting->close_loop_type & SPEED_LOOP) && setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP))
        {
            if (setting->speed_feedback_source == OTHER_FEED && motor->other_speed_feedback_ptr != NULL)
                pid_measure = *motor->other_speed_feedback_ptr;
            else
                pid_measure = measure->speed_rads;
            pid_ref = PIDCalculate(&motor->speed_PID, pid_measure, pid_ref);
            if ((setting->feedforward_flag & CURRENT_FEEDFORWARD) && motor->current_feedforward_ptr != NULL)
                pid_ref += *motor->current_feedforward_ptr;
        }

        if (setting->close_loop_type & CURRENT_LOOP)
        {
            pid_ref = PIDCalculate(&motor->current_PID, measure->real_current, pid_ref);
        }

        if (motor->stop_flag == MOTOR_STOP)
            set = 0;
        else
        {
            LIMIT_MIN_MAX(pid_ref, I_MIN, I_MAX);
            set = (int16_t)pid_ref;
        }

        // 使用单电机扭矩控制命令 0xA1
        // 数据格式: [0xA1, 0x00, 0x00, 0x00, iqControl_L, iqControl_H, 0x00, 0x00]
        motor->motor_can_ins->tx_buff[0] = 0xA1;  // 扭矩闭环控制命令
        motor->motor_can_ins->tx_buff[1] = 0x00;
        motor->motor_can_ins->tx_buff[2] = 0x00;
        motor->motor_can_ins->tx_buff[3] = 0x00;
        motor->motor_can_ins->tx_buff[4] = (uint8_t)(set & 0xFF);         // iqControl低字节
        motor->motor_can_ins->tx_buff[5] = (uint8_t)((set >> 8) & 0xFF);  // iqControl高字节
        motor->motor_can_ins->tx_buff[6] = 0x00;
        motor->motor_can_ins->tx_buff[7] = 0x00;
        
        CANTransmit(motor->motor_can_ins, 1.5f);
    }
}

void LKMotorStop(LKMotorInstance *motor)
{
    if (motor->stop_flag == MOTOR_STOP)
        return;

    motor->angle_PID.Iout = 0.0f;
    motor->speed_PID.Iout = 0.0f;
    motor->current_PID.Iout = 0.0f;
    motor->pid_ref = 0.0f;
    motor->stop_flag = MOTOR_STOP;
}

void LKMotorEnable(LKMotorInstance *motor)
{
    if (motor->stop_flag == MOTOR_ENALBED)
        return;

    motor->stop_flag = MOTOR_ENALBED;
}

void LKMotorSetRef(LKMotorInstance *motor, float ref)
{
    motor->pid_ref = ref;
}

uint8_t LKMotorIsOnline(LKMotorInstance *motor)
{
    return DaemonIsOnline(motor->daemon);
}
