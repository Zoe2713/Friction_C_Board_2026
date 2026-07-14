#ifndef FRICTION_LINK_H
#define FRICTION_LINK_H

#include "controller.h"
#include <stdint.h>

/* Friction CAN link on CAN2:
 *   GIMBAL_BOARD   -> FRICTION_BOARD command  : 0x320
 *   FRICTION_BOARD -> GIMBAL_BOARD feedback   : 0x321
 */
#define FRICTION_LINK_GIMBAL_TX_ID 0x320u
#define FRICTION_LINK_BOARD_TX_ID  0x321u
#define FRICTION_LINK_PERIOD_MS    5.0f
#define FRICTION_LINK_DAEMON_COUNT 100u
#define FRICTION_LINK_MOTOR_NUM    6u
#define FRICTION_LINK_ALL_MOTORS_MASK ((uint8_t)((1u << FRICTION_LINK_MOTOR_NUM) - 1u))

#pragma pack(1)
typedef struct
{
    float Kp;
    float Ki;
    float Kd;
    float MaxOut;
    float DeadBand;
    uint32_t Improve;
    float IntegralLimit;
    float CoefA;
    float CoefB;
    float Output_LPF_RC;
    float Derivative_LPF_RC;
} FrictionLinkPidConfig_s;

typedef struct
{
    FrictionLinkPidConfig_s speed_pid;
    float target_speed_dps;
} FrictionLinkCommand_s;

typedef struct
{
    float average_speed_abs_dps;
    uint8_t motor_online_mask;
    uint8_t command_online;
    uint8_t reserved[2];
} FrictionLinkFeedback_s;
#pragma pack()

_Static_assert(sizeof(FrictionLinkCommand_s) == 48, "FrictionLinkCommand_s ABI changed");
_Static_assert(sizeof(FrictionLinkFeedback_s) == 8, "FrictionLinkFeedback_s ABI changed");

void FrictionLinkPackPidConfig(FrictionLinkPidConfig_s *dst, const PID_Init_Config_s *src);
void FrictionLinkUnpackPidConfig(PID_Init_Config_s *dst, const FrictionLinkPidConfig_s *src);

void FrictionLinkInit(void);
void FrictionLinkSetCommand(const PID_Init_Config_s *speed_pid,
                            float target_speed_dps);
void FrictionLinkTask(void);
uint8_t FrictionLinkIsOnline(void);
uint8_t FrictionLinkMotorsOnline(void);
float FrictionLinkAverageSpeedAbs(void);
uint8_t FrictionLinkMotorOnlineMask(void);

#endif
