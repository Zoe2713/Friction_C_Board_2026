/*
 * @Descripttion:
 * @version:
 * @Author: Chenfu
 * @Date: 2022-12-02 21:32:47
 * @LastEditTime: 2022-12-05 15:25:46
 */
#ifndef SUPER_CAP_H
#define SUPER_CAP_H

#include "bsp_can.h"
#include "daemon.h"
#include "robot_def.h"

#pragma pack(1)
typedef struct
{
    uint8_t SuperCapEnergy;//超级电容可用能量：0-100%
    uint8_t ChassisPower; //底盘实时功率：0-255。绝大多数情况下，底盘功率只会运行在200W内，超出200W的基本都是瞬时的，可以忽略，所以uint8就够用了
    SuperCapReadyTypeDef SuperCapReady;//超级电容【可用标志】：1为可用，0为不可用
    SuperCapStateTypeDef SuperCapState;//超级电容【状态标志】：各个状态对应的状态码查看E_SuperCapState枚举。
    float VoltageBat; //通过超级电容监控电池电压*10，
} SuperCap_Msg_s;

typedef struct 
{
    uint8_t Enable ; //超级电容使能 1使能 0失能
    uint8_t reserved ; //保留位
    uint8_t PowerLimit;  //裁判系统功率限制
} SuperCap_TX_Msg_s;

#pragma pack()

/* 超级电容实例 */
typedef struct
{
    CANInstance *can_ins; // CAN实例
    SuperCap_Msg_s cap_msg; // 超级电容信息
    SuperCap_TX_Msg_s cap_tx_msg; 
    DaemonInstance* cap_daemon;
    uint8_t cap_online;
} SuperCapInstance;

/* 超级电容初始化配置 */
typedef struct
{
    CAN_Init_Config_s can_config;
} SuperCap_Init_Config_s;

/**
 * @brief 初始化超级电容
 * 
 * @param supercap_config 超级电容初始化配置
 * @return SuperCapInstance* 超级电容实例指针
 */
SuperCapInstance *SuperCapInit(SuperCap_Init_Config_s *supercap_config);

/**
 * @brief 发送超级电容控制信息
 * 
 * @param instance 超级电容实例
 * @param data 超级电容控制信息
 */
void SuperCapSend(SuperCapInstance *instance);

/**
 * @brief 设置超级电容功率限制
 * 
 * @param cap 超级电容实例
 * @param power_limit 功率限制 裁判系统
 */
void SuperCapSetPowerLimit(SuperCapInstance *cap, uint8_t power_limit);


/**
 * @brief 使能超级电容
 * 
 * @param cap 超级电容实例
 */
void SuperCapEnable(SuperCapInstance *cap);

/**
 * @brief 失能超级电容
 * 
 * @param cap 超级电容实例
 */
void SuperCapDisable(SuperCapInstance *cap);

#endif // !SUPER_CAP_Hd
