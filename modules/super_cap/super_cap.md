

# 超级电容模块文档

## 概述
超级电容模块为步兵机器人提供了管理和控制超级电容系统的接口。它通过CAN总线与超级电容控制器通信，实现电源管理、充电控制和状态监控功能。

## 功能特点
- 初始化超级电容通信
- 启用/禁用超级电容功能
- 根据裁判系统要求设置功率限制
- 配置充电/放电模式
- 监控超级电容能量水平、底盘功率和运行状态
- 通过超级电容监控电池电压
- 检测连接丢失并处理错误状态

## 硬件接口
该模块通过CAN总线与超级电容控制器通信，发送控制命令并接收状态更新。

## 数据结构

### SuperCapStateTypeDef
表示超级电容各种状态的枚举：
- `DISCHARGE (0)`: 放电状态
- `CHARGE (1)`: 充电状态
- `WAIT (2)`: 等待状态
- `SOFRSTART_PROTECTION (3)`: 软启动保护
- `OCP_PROTECTION (4)`: 过流保护
- `OVP_BAT_PROTECTION (5)`: 电池过压保护
- `UVP_BAT_PROTECTION (6)`: 电池欠压保护
- `UVP_CAP_PROTECTION (7)`: 电容欠压保护
- `OTP_PROTECTION (8)`: 过温保护

### SuperCapReadyTypeDef
表示超级电容可用状态的枚举：
- `UNREADY (0)`: 未准备好使用
- `READY (1)`: 准备就绪可使用

### SuperCap_Msg_s
包含从超级电容接收的状态信息的结构体：
- `SuperCapEnergy`: 可用能量百分比（0-100%）
- `ChassisPower`: 实时底盘功率消耗（0-255W）
- `SuperCapReady`: 可用性标志（1=可用，0=不可用）
- `SuperCapState`: 当前状态（参见SuperCapStateTypeDef）
- `VoltageBat`: 通过超级电容监测的电池电压

### SuperCap_TX_Msg_s
包含发送到超级电容的控制参数的结构体：
- `Charge`: 充电控制标志（1=充电，0=放电）
- `Enable`: 启用标志（1=启用，0=禁用）
- `PowerLimit`: 来自裁判系统的功率限制
- `Dead`: 机器人死亡状态标志（未使用）
- `PowerLimitAfterOffset`: 调整后的功率限制值

### SuperCapInstance
超级电容的主实例结构：
- `can_ins`: 用于通信的CAN实例
- `cap_msg`: 接收到的状态信息
- `cap_tx_msg`: 要发送的控制参数
- `cap_daemon`: 连接监控的看门狗

### SuperCap_Init_Config_s
初始化配置结构：
- `can_config`: CAN总线配置

## API函数

### SuperCapInit
初始化超级电容模块并注册CAN回调。

### SuperCapSend
通过CAN向超级电容发送控制命令。

### SuperCapSetPowerLimit
根据裁判系统约束设置超级电容的功率限制。

### SuperCapSetChargeMode
配置电容的充电模式（充电/放电）。

### SuperCapEnable
启用超级电容功能。

### SuperCapDisable
禁用超级电容功能。

## 使用示例