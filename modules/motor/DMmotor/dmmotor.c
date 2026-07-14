#include "dmmotor.h"
#include "memory.h"
#include "general_def.h"
#include "user_lib.h"
#include "cmsis_os.h"
#include "string.h"
#include "daemon.h"
#include "stdlib.h"
#include "bsp_log.h"

static uint8_t idx;
static DMMotorInstance *dm_motor_instance[DM_MOTOR_CNT];
static osThreadId dm_task_handle[DM_MOTOR_CNT];
/* 两个用于将uint值和float值进行映射的函数,在设定发送值和解析反馈值时使用 */
static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

static void DMMotorApplyModelParam(DMMotorInstance *motor, Motor_Type_e motor_type)
{
    motor->motor_type = motor_type;

    switch (motor_type)
    {
    case DM_4340P:
        motor->position_min = DM_4340P_P_MIN;
        motor->position_max = DM_4340P_P_MAX;
        motor->velocity_min = DM_4340P_V_MIN;
        motor->velocity_max = DM_4340P_V_MAX;
        motor->torque_min = DM_4340P_T_MIN;
        motor->torque_max = DM_4340P_T_MAX;
        break;

    case DM_4310:
    default:
        motor->motor_type = DM_4310;
        motor->position_min = DM_4310_P_MIN;
        motor->position_max = DM_4310_P_MAX;
        motor->velocity_min = DM_4310_V_MIN;
        motor->velocity_max = DM_4310_V_MAX;
        motor->torque_min = DM_4310_T_MIN;
        motor->torque_max = DM_4310_T_MAX;
        break;
    }

    motor->position_span = motor->position_max - motor->position_min;
    motor->position_wrap_threshold = motor->position_span * 0.5f;
}

void DMMotorSetMode(DMMotor_Mode_e cmd, DMMotorInstance *motor)
{
    memset(motor->motor_can_instace->tx_buff, 0xff, 7);  // 发送电机指令的时候前面7bytes都是0xff
    motor->motor_can_instace->tx_buff[7] = (uint8_t)cmd; // 最后一位是命令id
    CANTransmit(motor->motor_can_instace, 1);
}

static void DMMotorDecode(CANInstance *motor_can)
{
    uint16_t tmp; // 用于暂存解析值,稍后转换成float数据,避免多次创建临时变量
    uint8_t *rxbuff = motor_can->rx_buff;
    DMMotorInstance *motor = (DMMotorInstance *)motor_can->id;
    DM_Motor_Measure_s *measure = &(motor->measure); // 将can实例中保存的id转换成电机实例的指针
    float position_new;
    float position_delta;

    DaemonReload(motor->motor_daemon);
    measure->id = rxbuff[0] & 0x0F;         // 低 4 位是控制器 ID
    measure->state = (rxbuff[0] >> 4) & 0x0F;  // ERR 存储在 state 字段

    tmp = (uint16_t)((rxbuff[1] << 8) | rxbuff[2]);
    position_new = uint_to_float(tmp, motor->position_min, motor->position_max, 16);

    if (!measure->feed_valid)
    {
        measure->position = position_new;
        measure->last_position = position_new;
        measure->total_round = 0;
        measure->feed_valid = 1;
    }
    else
    {
        measure->last_position = measure->position;
        measure->position = position_new;
        position_delta = measure->position - measure->last_position;

        // 多圈角度计算
        if (position_delta > motor->position_wrap_threshold)
            measure->total_round--;
        else if (position_delta < -motor->position_wrap_threshold)
            measure->total_round++;
    }

    tmp = (uint16_t)((rxbuff[3] << 4) | rxbuff[4] >> 4);
    measure->velocity = uint_to_float(tmp, motor->velocity_min, motor->velocity_max, 12);

    tmp = (uint16_t)(((rxbuff[4] & 0x0f) << 8) | rxbuff[5]);
    measure->torque = uint_to_float(tmp, motor->torque_min, motor->torque_max, 12);

    measure->T_Mos = (float)rxbuff[6];
    measure->T_Rotor = (float)rxbuff[7];
    measure->total_angle = measure->position + measure->total_round * motor->position_span;

    measure->total_angle = measure->total_angle * RAD_2_DEGREE;
    measure->velocity = measure->velocity * RAD_2_DEGREE;
}

static void DMMotorLostCallback(void *motor_ptr)
{
    DMMotorInstance *motor = (DMMotorInstance *)motor_ptr;
    uint16_t can_bus = motor->motor_can_instace->can_handle == &hcan1 ? 1 : 2;
    LOGWARNING("[DMmotor] Motor lost, can bus [%d] , id [%d]", can_bus, motor->motor_can_instace->tx_id);
}
void DMMotorCaliEncoder(DMMotorInstance *motor)
{
    DMMotorSetMode(DM_CMD_ZERO_POSITION, motor);
    DWT_Delay(0.1);
}
DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config)
{
    DMMotorInstance *motor = (DMMotorInstance *)malloc(sizeof(DMMotorInstance));
    memset(motor, 0, sizeof(DMMotorInstance));
    DMMotorApplyModelParam(motor, config->motor_type);

    motor->motor_settings = config->controller_setting_init_config;
    PIDInit(&motor->current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&motor->speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&motor->angle_PID, &config->controller_param_init_config.angle_PID);
    motor->other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    motor->other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;
    motor->speed_feedforward_ptr = config->controller_param_init_config.speed_feedforward_ptr;
    motor->current_feedforward_ptr = config->controller_param_init_config.current_feedforward_ptr;

    config->can_init_config.can_module_callback = DMMotorDecode;
    config->can_init_config.id = motor;
    motor->motor_can_instace = CANRegister(&config->can_init_config);

    Daemon_Init_Config_s conf = {
        .callback = DMMotorLostCallback,
        .owner_id = motor,
        .reload_count = 10,
    };
    motor->motor_daemon = DaemonRegister(&conf);

    DMMotorEnable(motor);
    DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
    // DWT_Delay(0.1);
    // DMMotorCaliEncoder(motor);
    // DWT_Delay(0.1);
    dm_motor_instance[idx++] = motor;
    return motor;
}

void DMMotorSetRef(DMMotorInstance *motor, float ref)
{
    motor->pid_ref = ref;
}

void DMMotorEnable(DMMotorInstance *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}

void DMMotorStop(DMMotorInstance *motor) // 不使用使能模式是因为需要收到反馈
{
    motor->angle_PID.Iout = 0;
    motor->speed_PID.Iout = 0;
    motor->current_PID.Iout = 0;
    motor->pid_ref = 0;
    motor->stop_flag = MOTOR_STOP;
}

void DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e type)
{
    motor->motor_settings.outer_loop_type = type;
}

//@Todo: 目前只实现了力控，更多位控PID等请自行添加
void DMMotorTask(void const *argument)
{
    float pid_ref, set;
    DMMotorInstance *motor = (DMMotorInstance *)argument;
    DM_Motor_Measure_s *measure = &motor->measure;
    Motor_Control_Setting_s *setting = &motor->motor_settings;
    // CANInstance *motor_can = motor->motor_can_instace;
    // uint16_t tmp;
    DMMotor_Send_s motor_send_mailbox;
    float pid_measure; // 电机PID测量值和设定值
    while (1)
    {
        if(motor->measure.state == 0x00)
        {
            DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
            osDelay(20);
        }
        if(motor->measure.state != 0x00&&motor->measure.state != 0x01)
        {
            DMMotorSetMode(DM_CMD_CLEAR_ERROR, motor);
            osDelay(20);
            DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
            osDelay(20);
        }
        pid_ref = motor->pid_ref;
        if (setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            pid_ref *= -1; // 设置反转
        if ((setting->close_loop_type & ANGLE_LOOP) && setting->outer_loop_type == ANGLE_LOOP)
        {
            if (setting->angle_feedback_source == OTHER_FEED)
            {
                pid_measure = *motor->other_angle_feedback_ptr;
            }
            else
                pid_measure = measure->total_angle;
            // 更新pid_ref进入下一个环
            pid_ref = PIDCalculate(&motor->angle_PID, pid_measure, pid_ref);
        }
        if ((setting->close_loop_type & SPEED_LOOP) && (setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP)))
        {
            if ((setting->feedforward_flag & SPEED_FEEDFORWARD) && motor->speed_feedforward_ptr != NULL)
                pid_ref += *motor->speed_feedforward_ptr;

            if (setting->speed_feedback_source == OTHER_FEED)
                pid_measure = *motor->other_speed_feedback_ptr;
            else // MOTOR_FEED
                pid_measure = measure->velocity;
            // 更新pid_ref进入下一个环
            pid_ref = PIDCalculate(&motor->speed_PID, pid_measure, pid_ref);
        }
        if ((setting->feedforward_flag & CURRENT_FEEDFORWARD) && motor->current_feedforward_ptr != NULL)
            pid_ref += *motor->current_feedforward_ptr;
        
        if (setting->feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE)
            pid_ref *= -1;

        set = pid_ref;

        LIMIT_MIN_MAX(set, motor->torque_min, motor->torque_max);
        motor_send_mailbox.position_des = float_to_uint(0, motor->position_min, motor->position_max, 16);
        motor_send_mailbox.velocity_des = float_to_uint(0, motor->velocity_min, motor->velocity_max, 12);
        motor_send_mailbox.torque_des = float_to_uint(set, motor->torque_min, motor->torque_max, 12);
        motor_send_mailbox.Kp = 0;
        motor_send_mailbox.Kd = 0;

        if (motor->stop_flag == MOTOR_STOP)
            motor_send_mailbox.torque_des = float_to_uint(0, motor->torque_min, motor->torque_max, 12);

        motor->motor_can_instace->tx_buff[0] = (uint8_t)(motor_send_mailbox.position_des >> 8);
        motor->motor_can_instace->tx_buff[1] = (uint8_t)(motor_send_mailbox.position_des);
        motor->motor_can_instace->tx_buff[2] = (uint8_t)(motor_send_mailbox.velocity_des >> 4);
        motor->motor_can_instace->tx_buff[3] = (uint8_t)(((motor_send_mailbox.velocity_des & 0xF) << 4) | (motor_send_mailbox.Kp >> 8));
        motor->motor_can_instace->tx_buff[4] = (uint8_t)(motor_send_mailbox.Kp);
        motor->motor_can_instace->tx_buff[5] = (uint8_t)(motor_send_mailbox.Kd >> 4);
        motor->motor_can_instace->tx_buff[6] = (uint8_t)(((motor_send_mailbox.Kd & 0xF) << 4) | (motor_send_mailbox.torque_des >> 8));
        motor->motor_can_instace->tx_buff[7] = (uint8_t)(motor_send_mailbox.torque_des);
        
        CANTransmit(motor->motor_can_instace, 1);

        osDelay(1);
    }
}
void DMMotorControlInit()
{
    char dm_task_name[5] = "dm";
    // 遍历所有电机实例,创建任务
    if (!idx)
        return;
    for (size_t i = 0; i < idx; i++)
    {
        char dm_id_buff[2] = {0};
        __itoa(i, dm_id_buff, 10);
        strcat(dm_task_name, dm_id_buff);
        osThreadDef(dm_task_name, DMMotorTask, osPriorityNormal, 0, 128);
        dm_task_handle[i] = osThreadCreate(osThread(dm_task_name), dm_motor_instance[i]);
    }
}
