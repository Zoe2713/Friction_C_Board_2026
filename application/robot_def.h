/**
 * @file robot_def.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */
#pragma once // 可以用#pragma once代替#ifndef ROBOT_DEF_H(header guard)
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "sp_vision.h"
#include <stddef.h>
#include "stdint.h"

/* Board role selection.
 * Preferred: choose the role from the build system:
 *   make BOARD=friction   -> FRICTION_BOARD, receives 0x320 and drives friction motors
 *   make BOARD=gimbal     -> GIMBAL_BOARD, sends 0x320 and receives 0x321 feedback
 *
 * Keep the fallback as FRICTION_BOARD so old IDE builds still work, but do not
 * uncomment board macros here when using Makefile BOARD=...
 */
// #define ONE_BOARD
// #define CHASSIS_BOARD
// #define GIMBAL_BOARD
// #define FRICTION_BOARD

#if !defined(ONE_BOARD) && !defined(CHASSIS_BOARD) && !defined(GIMBAL_BOARD) && !defined(FRICTION_BOARD)
#define FRICTION_BOARD
#pragma message "No board role macro selected; defaulting to FRICTION_BOARD. Use make BOARD=gimbal for the sender board."
#endif
#define VISION_USE_VCP  // 使用虚拟串口发送视觉数据
// #define VISION_USE_UART // 使用串口发送视觉数据

// Data compression macros
// Clamp value to range
#define CLAMP(val, min, max) (((val) < (min)) ? (min) : (((val) > (max)) ? (max) : (val)))

// Compress float to uint8_t with specified range and clamping
// Precision = (max - min) / 255
#define FLOAT_TO_UINT8(val, min, max) \
    ((uint8_t)((((CLAMP((val), (min), (max))) - (min)) / ((max) - (min))) * 255.0f))

// Decompress uint8_t to float with specified range
#define UINT8_TO_FLOAT(val, min, max) \
    ((((float)(val)) / 255.0f) * ((max) - (min)) + (min))

// Specific ranges
#define BULLET_SPEED_MIN 10.0f
#define BULLET_SPEED_MAX 20.0f
// Precision: 10 / 255 ≈ 0.039 m/s

#define GIMBAL_PITCH_COMP_MIN -45.0f
#define GIMBAL_PITCH_COMP_MAX 45.0f
#define MOTOR_STATUS_CHASSIS_ONLINE  (1u << 0)
#define MOTOR_STATUS_LOADER_ONLINE   (1u << 1)
#define MOTOR_STATUS_FRICTION_ONLINE (1u << 2)
#define MOTOR_STATUS_YAW_ONLINE      (1u << 3)
#define MOTOR_STATUS_PITCH_ONLINE    (1u << 4)
#define MOTOR_STATUS_ALL_ONLINE      (MOTOR_STATUS_CHASSIS_ONLINE | MOTOR_STATUS_LOADER_ONLINE | \
                                      MOTOR_STATUS_FRICTION_ONLINE | MOTOR_STATUS_YAW_ONLINE | \
                                      MOTOR_STATUS_PITCH_ONLINE)
// Precision: 90 / 255 ≈ 0.35 degrees

/* 机器人重要参数定义,注意根据不同机器人进行修改,浮点数需要以.0或f结尾,无符号以u结尾 */
// 云台参数
#define YAW_CHASSIS_ALIGN_ECD 4540  // 云台和底盘对齐指向相同方向时的电机编码器值,若对云台有机械改动需要修改
#define YAW_ECD_GREATER_THAN_4096 1 // ALIGN_ECD值是否大于4096,是为1,否为0;用于计算云台偏转角度
#define PITCH_HORIZON_ECD 3412      // 云台处于水平位置时编码器值,若对云台有机械改动需要修改
#define PITCH_MAX_ANGLE 0           // 云台竖直方向最大角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
#define PITCH_MIN_ANGLE 0           // 云台竖直方向最小角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
// 发射参数
#define ONE_BULLET_DELTA_ANGLE 36    // 发射一发弹丸拨盘转动的距离,由机械设计图纸给出
#define REDUCTION_RATIO_LOADER 36.0f // 2006拨盘电机的减速比,英雄需要修改为3508的19.0f
#define NUM_PER_CIRCLE 10            // 拨盘一圈的装载量
// 机器人底盘修改的参数,单位为mm(毫米)
#define WHEEL_BASE 350              // 纵向轴距(前进后退方向)
#define TRACK_WIDTH 300             // 横向轮距(左右平移方向)
#define CENTER_GIMBAL_OFFSET_X 0    // 云台旋转中心距底盘几何中心的距离,前后方向,云台位于正中心时默认设为0
#define CENTER_GIMBAL_OFFSET_Y 0    // 云台旋转中心距底盘几何中心的距离,左右方向,云台位于正中心时默认设为0
#define RADIUS_WHEEL 60             // 轮子半径
#define REDUCTION_RATIO_WHEEL 19.0f // 电机减速比,因为编码器量测的是转子的速度而不是输出轴的速度故需进行转换

/* 底盘力控算法实机参数(Hero2024已验证)，单位均为SI */
#define CHASSIS_FORCE_WHEEL_RADIUS_M 0.07625f
#define CHASSIS_FORCE_REDUCTION_RATIO_WHEEL 13.0f
// 根据 WHEEL_BASE 350 和 TRACK_WIDTH 300 计算: sqrt(0.175^2 + 0.15^2) approx 0.2305
#define CHASSIS_FORCE_WHEEL_TO_CORE_LF_M 0.2305f
#define CHASSIS_FORCE_WHEEL_TO_CORE_LB_M 0.2305f
#define CHASSIS_FORCE_WHEEL_TO_CORE_RB_M 0.2305f
#define CHASSIS_FORCE_WHEEL_TO_CORE_RF_M 0.2305f
#define CHASSIS_FORCE_WHEEL_SPEED_LIMIT_DAMP 0.035f
#define CHASSIS_FORCE_MOTOR_TORQUE_CONST_OUT 0.3f

#define GYRO2GIMBAL_DIR_YAW 1   // 陀螺仪数据相较于云台的yaw的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_PITCH 1 // 陀螺仪数据相较于云台的pitch的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_ROLL 1  // 陀螺仪数据相较于云台的roll的方向,1为相同,-1为相反

// 检查是否出现主控板定义冲突,只允许一个开发板定义存在,否则编译会自动报错
#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) ||       \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||        \
    (defined(ONE_BOARD) && defined(FRICTION_BOARD)) ||      \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD)) ||    \
    (defined(CHASSIS_BOARD) && defined(FRICTION_BOARD)) ||  \
    (defined(GIMBAL_BOARD) && defined(FRICTION_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

#pragma pack(1) // 压缩结构体,取消字节对齐,下面的数据都可能被传输
/* -------------------------基本控制模式和数据类型定义-------------------------*/
/**
 * @brief 这些枚举类型和结构体会作为CMD控制数据和各应用的反馈数据的一部分
 *
 */
// 机器人状态
typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_READY,
} Robot_Status_e;

// 应用状态
typedef enum
{
    APP_OFFLINE = 0,
    APP_ONLINE,
    APP_ERROR,
} App_Status_e;

// 底盘模式设置
/**
 * @brief 后续考虑修改为云台跟随底盘,而不是让底盘去追云台,云台的惯量比底盘小.
 *
 */
typedef enum
{
    CHASSIS_ZERO_FORCE = 0,    // 电流零输入
    CHASSIS_ROTATE,            // 小陀螺模式
    CHASSIS_NO_FOLLOW,         // 不跟随，允许全向平移
    CHASSIS_FOLLOW_GIMBAL_YAW, // 跟随模式，底盘叠加角度环控制
    CHASSIS_RE_ROTATE,         // 复位旋转模式
    CHASSIS_ROTATE_REMOTE,     // 遥控器降速版小陀螺模式
    CHASSIS_CATERPILLAR,       // 履带模式,登岛模式
} chassis_mode_e;

// 云台控制维度
typedef enum
{
    YAW_ANGLE,
    PITCH_ANGLE,
} gimbal_control_e;

// 云台模式设置
typedef enum
{
    GIMBAL_ZERO_FORCE = 0, // 电流零输入
    GIMBAL_FREE_MODE,      // 云台自由运动模式,即与底盘分离(底盘此时应为NO_FOLLOW)反馈值为电机total_angle;似乎可以改为全部用IMU数据?
    GIMBAL_GYRO_MODE,      // 云台陀螺仪反馈模式,反馈值为陀螺仪pitch,total_yaw_angle,底盘可以为小陀螺和跟随模式
    GIMBAL_ENCODER_MODE,   // 吊射模式,使用电机自身编码器角度反馈
} gimbal_mode_e;

// 发射模式设置
typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;
typedef enum
{
    FRICTION_OFF = 0, // 摩擦轮关闭
    FRICTION_ON,      // 摩擦轮开启
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0, // 弹舱盖打开
    LID_CLOSE,    // 弹舱盖关闭
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,  // 停止发射
    LOAD_REVERSE,   // 反转
    LOAD_1_BULLET,  // 单发
    LOAD_3_BULLET,  // 三发
    LOAD_BURSTFIRE, // 连发
    LOAD_BURSTFIRE_1, // 连发-角度环模式
    WAITING_VISION,   // 等待视觉锁定
} loader_mode_e;

// 攻击力度模式
typedef enum
{
    NORMAL = 0, // 正常模式
    VIOLENT,    // 狂暴模式
    SLOW,       // 减速模式
} attack_mode_e;

// 视觉模式UI状态
typedef enum
{
    UNLOCK = 0,   // 未开启自瞄或视觉未锁定
    CONVERGE = 1, // 视觉锁定过程中，正在校准
    LOCK = 2,     // 视觉锁定
    OFFLINE = 3,  // 视觉离线
} vision_mode_e;

// 热量控制模式
typedef enum
{
    HOLD = 0,   // 保守模式
    FIGHT = 1,  // 激进模式
} Heat_mode_e;

// UI刷新模式
typedef enum
{
    UI_KEEP,    // 保持不变
    UI_REFRESH, // 刷新UI
} ui_mode_e;

// 定时器激活模式
typedef enum
{
    TIM_ACTIVE_5  = 2, // 5Hz激活
    TIM_ACTIVE_15 = 1, // 15Hz激活
    TIM_INACTIVE  = 0, // 不激活
} time_mode_e;

// 隧道模式
typedef enum
{
    TUNNEL_ON  = 1, // 隧道开启
    TUNNEL_OFF = 0, // 隧道关闭
} tunnel_mode_e;

// 自瞄模式
typedef enum
{
    AUTO_AIM_NORMAL = 0, // 普通自瞄
    AUTO_AIM_BUFF,       // 符文自瞄
} AutoAim_Mode_e;

// 自瞄状态反馈
typedef enum
{
    AUTO_AIM_OFFLINE = 0, // 离线
    AUTO_AIM_NOT_FOUND,   // 未识别
    AUTO_AIM_LOCKED_NO_TRACK, // 锁定未跟踪
    AUTO_AIM_LOCKED_TRACKING, // 锁定跟踪
} AutoAim_Status_e;

// 射频模式
typedef enum
{
    SHOOT_RATE_LOW = 0, // 低频
    SHOOT_RATE_HIGH,    // 高频
} Shoot_Rate_Mode_e;

typedef enum
{
  DISCHARGE = 0,
  CHARGE = 1,
  WAIT = 2,
  SOFRSTART_PROTECTION = 3,
  OVER_LOAD_PROTECTTION = 4,
  OVP_BAT_PROTECTION = 5,
  UVP_BAT_PROTECTION = 6,
  UVP_CAP_PROTECTION = 7,
  OTP_PROTECTION = 8,
  BOOM_PROTECTION = 9,
  CAN_OFFLINE = 10,
} SuperCapStateTypeDef;

typedef enum
{
  UNREADY = 0,
  READY = 1,
} SuperCapReadyTypeDef;

typedef struct
{
    SuperCapStateTypeDef super_cap_state;
    SuperCapReadyTypeDef super_cap_ready;
    uint8_t supercap_energy_percent;
} Chassis_Power_Data_s;

/* ----------------CMD应用发布的控制数据,应当由gimbal/chassis/shoot订阅---------------- */
/**
 * @brief 对于双板情况,遥控器和pc在云台,裁判系统在底盘
 *
 */
// cmd发布的底盘控制数据,由chassis订阅
// 注意：此结构体通过 CAN comm 传输，总大小必须 <= CAN_COMM_MAX_BUFFSIZE(60)
// 只保留底盘应用实际读取的字段，云台侧专属数据不在此传输
typedef struct
{
    // 运动控制 (24 bytes, float 保持4字节对齐)
    float vx;                           // 前进方向速度
    float vy;                           // 横移方向速度
    float wz;                           // 旋转速度(跟随PID输出或小陀螺)
    float offset_angle;                 // 底盘与云台前向夹角
    float chassis_rotate_speed;         // 小陀螺转速(rad/s)
    float friction_speed_target;        // 摩擦轮目标转速(UI显示)

    // 状态位 (4 bytes)
    uint8_t chassis_mode:3;         // chassis_mode_e
    uint8_t claw_state:2;           // 0: Reset, 1: 90 Deg
    uint8_t cap_enable_flag:1;      // 超级电容使能位
    uint8_t ui_refresh_flag:1;      // UI刷新请求
    uint8_t shoot_rate_mode:1;      // Shoot_Rate_Mode_e
    uint8_t auto_aim_mode:1;        // AutoAim_Mode_e
    uint8_t auto_aim_status:2;      // AutoAim_Status_e
    uint8_t load_mode:3;            // loader_mode_e
    uint8_t friction_mode:1;        // friction_mode_e
    uint8_t is_emergency_stop:1;    // 急停标志
    uint8_t reserved:2;             // 保留位,用于后续扩展
    uint8_t target_id;      // 视觉目标ID,0为无目标,1-4为对应目标
    uint8_t motor_online_status;
} Chassis_Ctrl_Cmd_s;

_Static_assert(CHASSIS_CATERPILLAR <= 0x7, "Chassis_Ctrl_Cmd_s.chassis_mode bitfield overflow");
_Static_assert(SHOOT_RATE_HIGH <= 0x1, "Chassis_Ctrl_Cmd_s.shoot_rate_mode bitfield overflow");
_Static_assert(AUTO_AIM_BUFF <= 0x1, "Chassis_Ctrl_Cmd_s.auto_aim_mode bitfield overflow");
_Static_assert(AUTO_AIM_LOCKED_TRACKING <= 0x3, "Chassis_Ctrl_Cmd_s.auto_aim_status bitfield overflow");
_Static_assert(WAITING_VISION <= 0x7, "Chassis_Ctrl_Cmd_s.load_mode bitfield overflow");
_Static_assert(FRICTION_ON <= 0x1, "Chassis_Ctrl_Cmd_s.friction_mode bitfield overflow");
_Static_assert(sizeof(Chassis_Ctrl_Cmd_s) == 29, "Chassis_Ctrl_Cmd_s ABI changed");
_Static_assert(offsetof(Chassis_Ctrl_Cmd_s, chassis_rotate_speed) % sizeof(float) == 0,
               "Chassis_Ctrl_Cmd_s.chassis_rotate_speed must stay aligned");
_Static_assert(offsetof(Chassis_Ctrl_Cmd_s, friction_speed_target) % sizeof(float) == 0,
               "Chassis_Ctrl_Cmd_s.friction_speed_target must stay aligned");

// cmd发布的云台控制数据,由gimbal订阅
typedef struct
{ // 云台角度控制
    float yaw;
    float pitch;
    float chassis_rotate_wz;
    float yaw_speed;

    gimbal_mode_e gimbal_mode;
    uint8_t auto_aim_enabled;
} Gimbal_Ctrl_Cmd_s;

// cmd发布的发射控制数据,由shoot订阅
typedef struct
{
    shoot_mode_e shoot_mode;        // 发射总开关
    loader_mode_e load_mode;        // 拨盘模式
    lid_mode_e lid_mode;            // 弹舱盖
    friction_mode_e friction_mode;  // 摩擦轮开关
    Bullet_Speed_e bullet_speed;    // 弹速档位枚举
    uint16_t rest_heat;             // 剩余枪口热量
    uint16_t heat_limit;            // 热量上限
    uint16_t cooling_rate;          // 冷却速率
    float shoot_rate;               // 连续发射射频,单位发/秒
    float bullet_speed_value;       // 实际弹速值,单位m/s
    float bullet_speed_measure;     // 测量弹速
    float dead_time;                // 发射冷却时间(单发使用)
    uint16_t friction_speed;        // 摩擦轮转速
    uint8_t intellgent_shoot_mode;  // 智能发射模式
    gimbal_mode_e gimbal_mode;      // 图传升降跟随吊射模式
} Shoot_Ctrl_Cmd_s;

/* ----------------gimbal/shoot/chassis发布的反馈数据----------------*/
/**
 * @brief 由cmd订阅,其他应用也可以根据需要获取.
 *
 */

typedef struct
{
    uint16_t rest_heat;           // 剩余枪口热量
    uint16_t gun_cooling_value; // 当前枪口冷却值
    uint16_t gun_heat_limit; // 当前枪口热量限制
    uint8_t gimbal_pitch_compensation; // Compressed: -45.0 to 45.0 deg
    uint8_t bullet_speed;        // Compressed: 15.0 to 30.0 m/s
    uint8_t game_status; // 游戏状态 4为开始
    uint8_t enemy_color :1 ;   // 0 for blue, 1 for red
    uint8_t robot_alive_flag :1; // 机器人是否存活,1为存活,0为死亡
    uint8_t supercap_state :1; // 超级电容可用状态: 0未就绪/离线,1可用
    uint8_t reserved :5;       // 保留位,用于后续扩展
    uint8_t motor_online_status;
} Chassis_Upload_Data_s;

_Static_assert(sizeof(Chassis_Upload_Data_s) == 11, "Chassis_Upload_Data_s ABI changed");
_Static_assert(offsetof(Chassis_Upload_Data_s, rest_heat) % sizeof(uint16_t) == 0,
               "Chassis_Upload_Data_s.rest_heat must stay aligned");
_Static_assert(offsetof(Chassis_Upload_Data_s, gun_cooling_value) % sizeof(uint16_t) == 0,
               "Chassis_Upload_Data_s.gun_cooling_value must stay aligned");
_Static_assert(offsetof(Chassis_Upload_Data_s, gun_heat_limit) % sizeof(uint16_t) == 0,
               "Chassis_Upload_Data_s.gun_heat_limit must stay aligned");

typedef struct
{
    attitude_t gimbal_imu_data;
    float yaw_motor_single_round_angle;
    float yaw_motor_total_angle;
    float pitch_motor_total_angle;
    uint8_t motor_online_status;
} Gimbal_Upload_Data_s;

typedef struct
{
    float friction_speed_target;
    uint8_t motor_online_status;
} Shoot_Upload_Data_s;
//自定义控制器状态
typedef enum
{
    CONTROLLER_OFFLINE = 0, // 离线
    CONTROLLER_ONLINE,
    CONTROLLER_ERROR_STOP   // 急停模式
}custom_controller_status_e;// 自定义控制器状态
#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)

#endif // !ROBOT_DEF_H
