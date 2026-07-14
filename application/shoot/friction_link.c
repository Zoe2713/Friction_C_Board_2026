#include "friction_link.h"

#include <string.h>

void FrictionLinkPackPidConfig(FrictionLinkPidConfig_s *dst, const PID_Init_Config_s *src)
{
    dst->Kp = src->Kp;
    dst->Ki = src->Ki;
    dst->Kd = src->Kd;
    dst->MaxOut = src->MaxOut;
    dst->DeadBand = src->DeadBand;
    dst->Improve = (uint32_t)src->Improve;
    dst->IntegralLimit = src->IntegralLimit;
    dst->CoefA = src->CoefA;
    dst->CoefB = src->CoefB;
    dst->Output_LPF_RC = src->Output_LPF_RC;
    dst->Derivative_LPF_RC = src->Derivative_LPF_RC;
}

void FrictionLinkUnpackPidConfig(PID_Init_Config_s *dst, const FrictionLinkPidConfig_s *src)
{
    dst->Kp = src->Kp;
    dst->Ki = src->Ki;
    dst->Kd = src->Kd;
    dst->MaxOut = src->MaxOut;
    dst->DeadBand = src->DeadBand;
    dst->Improve = (PID_Improvement_e)src->Improve;
    dst->IntegralLimit = src->IntegralLimit;
    dst->CoefA = src->CoefA;
    dst->CoefB = src->CoefB;
    dst->Output_LPF_RC = src->Output_LPF_RC;
    dst->Derivative_LPF_RC = src->Derivative_LPF_RC;
}

#if defined(GIMBAL_BOARD)

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "can_comm.h"

static CANCommInstance *friction_link_comm;
static FrictionLinkCommand_s friction_link_cmd;
static FrictionLinkFeedback_s friction_link_feedback;
static float friction_link_last_send_ms;

void FrictionLinkInit(void)
{
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = FRICTION_LINK_GIMBAL_TX_ID,
            .rx_id = FRICTION_LINK_BOARD_TX_ID,
        },
        .send_data_len = sizeof(FrictionLinkCommand_s),
        .recv_data_len = sizeof(FrictionLinkFeedback_s),
        .daemon_count = FRICTION_LINK_DAEMON_COUNT,
    };

    memset(&friction_link_cmd, 0, sizeof(friction_link_cmd));
    memset(&friction_link_feedback, 0, sizeof(friction_link_feedback));
    friction_link_last_send_ms = 0.0f;
    friction_link_comm = CANCommInit(&comm_conf);
    LOGINFO("[friction_link] gimbal tx[0x%x] rx[0x%x]", FRICTION_LINK_GIMBAL_TX_ID, FRICTION_LINK_BOARD_TX_ID);
}

void FrictionLinkSetCommand(const PID_Init_Config_s *speed_pid,
                            float target_speed_dps)
{
    if (speed_pid != NULL)
    {
        FrictionLinkPackPidConfig(&friction_link_cmd.speed_pid, speed_pid);
    }

    friction_link_cmd.target_speed_dps = target_speed_dps;
}

void FrictionLinkTask(void)
{
    float now_ms;

    if (friction_link_comm == NULL)
    {
        return;
    }

    if (CANCommIsOnline(friction_link_comm))
    {
        memcpy(&friction_link_feedback,
               CANCommGet(friction_link_comm),
               sizeof(friction_link_feedback));
    }
    else
    {
        memset(&friction_link_feedback, 0, sizeof(friction_link_feedback));
    }

    now_ms = DWT_GetTimeline_ms();
    if ((now_ms - friction_link_last_send_ms) >= FRICTION_LINK_PERIOD_MS)
    {
        CANCommSend(friction_link_comm, (uint8_t *)&friction_link_cmd);
        friction_link_last_send_ms = now_ms;
    }
}

uint8_t FrictionLinkIsOnline(void)
{
    return (friction_link_comm != NULL) && CANCommIsOnline(friction_link_comm);
}

uint8_t FrictionLinkMotorsOnline(void)
{
    return FrictionLinkIsOnline() &&
           ((friction_link_feedback.motor_online_mask & FRICTION_LINK_ALL_MOTORS_MASK) == FRICTION_LINK_ALL_MOTORS_MASK);
}

float FrictionLinkAverageSpeedAbs(void)
{
    return FrictionLinkIsOnline() ? friction_link_feedback.average_speed_abs_dps : 0.0f;
}

uint8_t FrictionLinkMotorOnlineMask(void)
{
    return FrictionLinkIsOnline() ? friction_link_feedback.motor_online_mask : 0u;
}

#else

void FrictionLinkInit(void)
{
}

void FrictionLinkSetCommand(const PID_Init_Config_s *speed_pid,
                            float target_speed_dps)
{
    (void)speed_pid;
    (void)target_speed_dps;
}

void FrictionLinkTask(void)
{
}

uint8_t FrictionLinkIsOnline(void)
{
    return 0u;
}

uint8_t FrictionLinkMotorsOnline(void)
{
    return 0u;
}

float FrictionLinkAverageSpeedAbs(void)
{
    return 0.0f;
}

uint8_t FrictionLinkMotorOnlineMask(void)
{
    return 0u;
}

#endif
