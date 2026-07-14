#include "friction_board.h"

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "can_comm.h"
#include "dji_motor.h"
#include "friction_link.h"
#include "robot_def.h"
#include "vofa.h"

#include <math.h>
#include <string.h>

#define FRICTION_BOARD_MOTOR_CAN (&hcan1)
#define FRICTION_BOARD_COMM_CAN  (&hcan2)
#define FRICTION_BOARD_MAX_TARGET_DPS 40000.0f
#define FRICTION_BOARD_MAX_PID_OUT 30000.0f
#define FRICTION_BOARD_ENABLE_THRESHOLD_DPS 1.0f
#define FRICTION_BOARD_FEEDFORWARD_NORMAL 40.0f
#define FRICTION_BOARD_FEEDFORWARD_HIGH_SPEED 60.0f
#define FRICTION_BOARD_HIGH_SPEED_THRESHOLD_DPS 26000.0f
#define FRICTION_BOARD_TEST_ONLY_MOTOR_ID 0u
#define FRICTION_BOARD_VOFA_PERIOD_MS 20.0f

static DJIMotorInstance *friction_motor[FRICTION_LINK_MOTOR_NUM];
static CANCommInstance *friction_board_comm;
static FrictionLinkCommand_s friction_cmd;
static FrictionLinkFeedback_s friction_feedback;
static FrictionLinkPidConfig_s applied_speed_pid_link;
static uint8_t applied_speed_pid_valid;
static float friction_board_current_feedforward;
static float friction_feedback_last_send_ms;
static float friction_vofa_last_send_ms;
static float friction_vofa_data[15];

static PID_Init_Config_s friction_default_speed_pid_config = {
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

static const Motor_Reverse_Flag_e friction_motor_reverse[FRICTION_LINK_MOTOR_NUM] = {
    MOTOR_DIRECTION_REVERSE, // ID1
    MOTOR_DIRECTION_NORMAL,  // ID2
    MOTOR_DIRECTION_NORMAL,  // ID3
    MOTOR_DIRECTION_REVERSE, // ID4
    MOTOR_DIRECTION_NORMAL,  // ID5
    MOTOR_DIRECTION_NORMAL,  // ID6
};

static uint8_t FrictionBoardPidConfigValid(const FrictionLinkPidConfig_s *pid)
{
    if (!isfinite(pid->Kp) ||
        !isfinite(pid->Ki) ||
        !isfinite(pid->Kd) ||
        !isfinite(pid->MaxOut) ||
        !isfinite(pid->DeadBand) ||
        !isfinite(pid->IntegralLimit) ||
        !isfinite(pid->CoefA) ||
        !isfinite(pid->CoefB) ||
        !isfinite(pid->Output_LPF_RC) ||
        !isfinite(pid->Derivative_LPF_RC))
    {
        return 0u;
    }

    if ((pid->Improve & ~0xffu) != 0u)
    {
        return 0u;
    }

    return (pid->MaxOut > 0.0f) && (pid->MaxOut <= FRICTION_BOARD_MAX_PID_OUT);
}

static uint8_t FrictionBoardCommandValid(const FrictionLinkCommand_s *cmd)
{
    if (!FrictionBoardPidConfigValid(&cmd->speed_pid))
    {
        return 0u;
    }

    if (!isfinite(cmd->target_speed_dps))
    {
        return 0u;
    }

    if (fabsf(cmd->target_speed_dps) > FRICTION_BOARD_MAX_TARGET_DPS)
    {
        return 0u;
    }

    return 1u;
}

static uint8_t FrictionBoardMotorInTestScope(uint8_t index)
{
    if (FRICTION_BOARD_TEST_ONLY_MOTOR_ID == 0u)
    {
        return 1u;
    }

    return (uint8_t)(index == (FRICTION_BOARD_TEST_ONLY_MOTOR_ID - 1u));
}

static float FrictionBoardFeedforwardForTarget(float target_speed_dps)
{
    if (fabsf(target_speed_dps) >= FRICTION_BOARD_HIGH_SPEED_THRESHOLD_DPS)
    {
        return FRICTION_BOARD_FEEDFORWARD_HIGH_SPEED;
    }

    return FRICTION_BOARD_FEEDFORWARD_NORMAL;
}

static void FrictionBoardApplyPidIfChanged(const FrictionLinkPidConfig_s *pid_link)
{
    PID_Init_Config_s pid_config;

    if (applied_speed_pid_valid &&
        memcmp(&applied_speed_pid_link, pid_link, sizeof(applied_speed_pid_link)) == 0)
    {
        return;
    }

    FrictionLinkUnpackPidConfig(&pid_config, pid_link);

    for (uint8_t i = 0; i < FRICTION_LINK_MOTOR_NUM; i++)
    {
        PIDInit(&friction_motor[i]->motor_controller.speed_PID, &pid_config);
    }

    applied_speed_pid_link = *pid_link;
    applied_speed_pid_valid = 1u;
}

static void FrictionBoardStopAll(void)
{
    for (uint8_t i = 0; i < FRICTION_LINK_MOTOR_NUM; i++)
    {
        DJIMotorStop(friction_motor[i]);
    }
}

static void FrictionBoardSetAllRef(float ref)
{
    for (uint8_t i = 0; i < FRICTION_LINK_MOTOR_NUM; i++)
    {
        if (FrictionBoardMotorInTestScope(i))
        {
            DJIMotorEnable(friction_motor[i]);
            DJIMotorSetRef(friction_motor[i], ref);
        }
        else
        {
            DJIMotorStop(friction_motor[i]);
        }
    }
}

static void FrictionBoardUpdateFeedback(uint8_t command_online)
{
    float speed_sum = 0.0f;
    uint8_t speed_count = 0u;
    uint8_t mask = 0u;

    for (uint8_t i = 0; i < FRICTION_LINK_MOTOR_NUM; i++)
    {
        if (DaemonIsOnline(friction_motor[i]->daemon))
        {
            mask |= (uint8_t)(1u << i);
        }

        if (FrictionBoardMotorInTestScope(i))
        {
            speed_sum += fabsf(friction_motor[i]->measure.speed_aps);
            speed_count++;
        }
    }

    friction_feedback.average_speed_abs_dps = (speed_count > 0u) ? (speed_sum / (float)speed_count) : 0.0f;
    friction_feedback.motor_online_mask = mask;
    friction_feedback.command_online = command_online ? 1u : 0u;
}

static void FrictionBoardSendFeedbackIfDue(void)
{
    float now_ms = DWT_GetTimeline_ms();

    if ((now_ms - friction_feedback_last_send_ms) >= FRICTION_LINK_PERIOD_MS)
    {
        CANCommSend(friction_board_comm, (uint8_t *)&friction_feedback);
        friction_feedback_last_send_ms = now_ms;
    }
}

static void FrictionBoardVofaOutputIfDue(uint8_t command_online)
{
    float now_ms = DWT_GetTimeline_ms();

    if ((now_ms - friction_vofa_last_send_ms) < FRICTION_BOARD_VOFA_PERIOD_MS)
    {
        return;
    }

    friction_vofa_data[0] = friction_cmd.target_speed_dps;

    for (uint8_t i = 0; i < FRICTION_LINK_MOTOR_NUM; i++)
    {
        const float raw_speed = friction_motor[i]->measure.speed_aps;
        friction_vofa_data[1u + i] = fabsf(raw_speed);
        friction_vofa_data[7u + i] = raw_speed;
    }

    friction_vofa_data[13] = command_online ? 1.0f : 0.0f;
    friction_vofa_data[14] = (float)friction_feedback.motor_online_mask;

    vofa_justfloat_output(friction_vofa_data, 15, &huart6);
    friction_vofa_last_send_ms = now_ms;
}

void FrictionBoardInit(void)
{
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = FRICTION_BOARD_MOTOR_CAN,
        },
        .controller_param_init_config = {
            .speed_PID = friction_default_speed_pid_config,
            .current_feedforward_ptr = &friction_board_current_feedforward,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedforward_flag = CURRENT_FEEDFORWARD,
        },
        .motor_type = M3508,
    };
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = FRICTION_BOARD_COMM_CAN,
            .tx_id = FRICTION_LINK_BOARD_TX_ID,
            .rx_id = FRICTION_LINK_GIMBAL_TX_ID,
        },
        .send_data_len = sizeof(FrictionLinkFeedback_s),
        .recv_data_len = sizeof(FrictionLinkCommand_s),
        .daemon_count = FRICTION_LINK_DAEMON_COUNT,
    };

    memset(&friction_cmd, 0, sizeof(friction_cmd));
    memset(&friction_feedback, 0, sizeof(friction_feedback));
    memset(&applied_speed_pid_link, 0, sizeof(applied_speed_pid_link));
    applied_speed_pid_valid = 0u;
    friction_board_current_feedforward = 0.0f;
    friction_feedback_last_send_ms = 0.0f;
    friction_vofa_last_send_ms = 0.0f;

    for (uint8_t i = 0; i < FRICTION_LINK_MOTOR_NUM; i++)
    {
        friction_config.can_init_config.tx_id = i + 1u;
        friction_config.controller_setting_init_config.motor_reverse_flag = friction_motor_reverse[i];
        friction_motor[i] = DJIMotorInit(&friction_config);
        DJIMotorStop(friction_motor[i]);
    }

    friction_board_comm = CANCommInit(&comm_conf);
    LOGINFO("[friction_board] tx[0x%x] rx[0x%x]", FRICTION_LINK_BOARD_TX_ID, FRICTION_LINK_GIMBAL_TX_ID);
}

void FrictionBoardTask(void)
{
    uint8_t command_online = 0u;

    if (friction_board_comm != NULL && CANCommIsOnline(friction_board_comm))
    {
        memcpy(&friction_cmd, CANCommGet(friction_board_comm), sizeof(friction_cmd));
        command_online = FrictionBoardCommandValid(&friction_cmd);
    }

    if (command_online && fabsf(friction_cmd.target_speed_dps) > FRICTION_BOARD_ENABLE_THRESHOLD_DPS)
    {
        friction_board_current_feedforward = FrictionBoardFeedforwardForTarget(friction_cmd.target_speed_dps);
        FrictionBoardApplyPidIfChanged(&friction_cmd.speed_pid);
        FrictionBoardSetAllRef(friction_cmd.target_speed_dps);
    }
    else
    {
        friction_board_current_feedforward = 0.0f;
        FrictionBoardStopAll();
    }

    FrictionBoardUpdateFeedback(command_online);
    FrictionBoardSendFeedbackIfDue();
    FrictionBoardVofaOutputIfDue(command_online);
}
