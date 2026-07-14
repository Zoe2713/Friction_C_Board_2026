/*
 * @Descripttion:
 * @version:
 * @Author: Chenfu
 * @Date: 2022-12-02 21:32:47
 * @LastEditTime: 2022-12-05 15:29:49
 */
#include "super_cap.h"
#include "memory.h"
#include "stdlib.h"
#include "bsp_log.h"
static SuperCapInstance *super_cap_instance = NULL; // 可以由app保存此指针
static DaemonInstance *super_cap_daemon_instance;



static void SuperCapLostCallback(void *cap_ptr)
{
    SuperCapInstance *cap = (SuperCapInstance *)cap_ptr;
    LOGWARNING("SuperCap Lost");
    super_cap_instance->cap_online = 0;
    memset(&cap->cap_msg, 0, sizeof(SuperCap_Msg_s));
}

void SuperCapSetPowerLimit(SuperCapInstance *cap, uint8_t power_limit)
{
    cap->cap_tx_msg.PowerLimit = power_limit;
}


void SuperCapEnable(SuperCapInstance *cap)
{
    cap->cap_tx_msg.Enable = 1;
}
void SuperCapDisable(SuperCapInstance *cap)
{
    cap->cap_tx_msg.Enable = 0;
}


static void SuperCapRxCallback(CANInstance *_instance)
{
    DaemonReload(super_cap_daemon_instance);
    uint8_t *rxbuff;
    SuperCap_Msg_s *Msg;
    rxbuff = _instance->rx_buff;
    Msg = &super_cap_instance->cap_msg;
    Msg->SuperCapReady = (uint8_t)rxbuff[0];
    Msg->SuperCapState = (uint8_t)rxbuff[1];
    Msg->SuperCapEnergy = (uint8_t)rxbuff[2];
    Msg->ChassisPower = (uint8_t)rxbuff[5];
    super_cap_instance->cap_online = 1;
    Msg->VoltageBat = rxbuff[4]/10.0f;
}

SuperCapInstance *SuperCapInit(SuperCap_Init_Config_s *supercap_config)
{
    super_cap_instance = (SuperCapInstance *)malloc(sizeof(SuperCapInstance));
    memset(super_cap_instance, 0, sizeof(SuperCapInstance));
    
    supercap_config->can_config.can_module_callback = SuperCapRxCallback;
    super_cap_instance->can_ins = CANRegister(&supercap_config->can_config);
    Daemon_Init_Config_s conf = {
        .callback = SuperCapLostCallback,
        .owner_id = NULL,
        .reload_count = 10,
    };
    super_cap_daemon_instance = DaemonRegister(&conf);
    return super_cap_instance;
}

void SuperCapSend(SuperCapInstance *instance)
{
    SuperCap_TX_Msg_s *msg = &instance->cap_tx_msg;
    instance->can_ins->tx_buff[0] = msg->Enable;
    instance->can_ins->tx_buff[1] = 0; // 保留位
    instance->can_ins->tx_buff[2] = msg->PowerLimit;
    memset(&instance->can_ins->tx_buff[3], 0, 5);
    CANTransmit(instance->can_ins,1);
}
