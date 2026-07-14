/**
 * @file referee_protocol.h
 * @author kidneygood (you@domain.com)
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */

#ifndef referee_protocol_H
#define referee_protocol_H

#include "stdint.h"

/****************************宏定义部分****************************/

#define REFEREE_SOF 0xA5 // 起始字节,协议固定为0xA5
#define Robot_Red 0
#define Robot_Blue 1
#define Communicate_Data_LEN 5 // 自定义交互数据长度，该长度决定了我方发送和他方接收，自定义交互数据协议更改时只需要更改此宏定义即可

#pragma pack(1)

/****************************通信协议格式****************************/

/* 通信协议格式偏移，枚举类型,代替#define声明 */
typedef enum
{
	FRAME_HEADER_Offset = 0,
	CMD_ID_Offset = 5,
	DATA_Offset = 7,
} JudgeFrameOffset_e;

/* 通信协议长度 */
typedef enum
{
	LEN_HEADER = 5, // 帧头长
	LEN_CMDID = 2,	// 命令码长度
	LEN_TAIL = 2,	// 帧尾CRC16

	LEN_CRC8 = 4, // 帧头CRC8校验长度=帧头+数据长+包序号
} JudgeFrameLength_e;

/****************************帧头****************************/
/****************************帧头****************************/

/* 帧头偏移 */
typedef enum
{
	SOF = 0,		 // 起始位
	DATA_LENGTH = 1, // 帧内数据长度,根据这个来获取数据长度
	SEQ = 3,		 // 包序号
	CRC8 = 4		 // CRC8
} FrameHeaderOffset_e;

/* 帧头定义 */
typedef struct
{
	uint8_t SOF;
	uint16_t DataLength;
	uint8_t Seq;
	uint8_t CRC8;
} xFrameHeader;

/****************************cmd_id命令码说明****************************/
/****************************cmd_id命令码说明****************************/

/* 命令码ID,用来判断接收的是什么数据 */
typedef enum
{
	ID_game_state = 0x0001,				   // 比赛状态数据
	ID_game_result = 0x0002,			   // 比赛结果数据
	ID_game_robot_HP = 0x0003,			   // 机器人血量数据(原survivors)
	ID_event_data = 0x0101,				   // 场地事件数据
	ID_referee_warning = 0x0104,		   // 裁判警告数据
	ID_dart_info = 0x0105,				   // 飞镖发射相关数据
	ID_game_robot_state = 0x0201,		   // 机器人性能体系数据
	ID_power_heat_data = 0x0202,		   // 实时底盘缓冲能量和射击热量数据
	ID_game_robot_pos = 0x0203,			   // 机器人位置数据
	ID_buff_musk = 0x0204,				   // 机器人增益和底盘能量数据
	ID_robot_hurt = 0x0206,				   // 伤害状态数据
	ID_shoot_data = 0x0207,				   // 实时射击数据
	ID_projectile_allowance = 0x0208,	   // 允许发弹量
	ID_rfid_status = 0x0209,			   // 机器人RFID模块状态
	ID_dart_client_cmd = 0x020A,		   // 飞镖选手端指令数据
	ID_ground_robot_position = 0x020B,	   // 地面机器人位置数据
	ID_radar_mark_data = 0x020C,		   // 雷达标记进度数据
	ID_sentry_info = 0x020D,			   // 哨兵自主决策信息同步
	ID_radar_info = 0x020E,				   // 雷达自主决策信息同步
	ID_student_interactive = 0x0301,	   // 机器人间交互数据
} CmdID_e;

/* 命令码数据段长,根据官方协议来定义长度，还有自定义数据长度 */
typedef enum
{
	LEN_game_state = 11,						 // 0x0001
	LEN_game_result = 1,						 // 0x0002
	LEN_game_robot_HP = 16,						 // 0x0003 (从32改为16，仅己方数据)
	LEN_event_data = 4,							 // 0x0101
	LEN_referee_warning = 3,					 // 0x0104
	LEN_dart_info = 3,							 // 0x0105
	LEN_game_robot_state = 13,					 // 0x0201
	LEN_power_heat_data = 14,					 // 0x0202 (从16改为14)
	LEN_game_robot_pos = 12,					 // 0x0203 (根据协议，只有x,y,yaw三个float，共12字节)
	LEN_buff_musk = 8,							 // 0x0204 (从6改为8)
	LEN_robot_hurt = 1,							 // 0x0206
	LEN_shoot_data = 7,							 // 0x0207
	LEN_projectile_allowance = 6,				 // 0x0208
	LEN_rfid_status = 5,						 // 0x0209
	LEN_dart_client_cmd = 6,					 // 0x020A
	LEN_ground_robot_position = 40,				 // 0x020B
	LEN_radar_mark_data = 2,					 // 0x020C
	LEN_sentry_info = 6,						 // 0x020D
	LEN_radar_info = 1,							 // 0x020E
	LEN_receive_data = 6 + Communicate_Data_LEN, // 0x0301

} JudgeDataLength_e;

/****************************接收数据的详细说明****************************/
/****************************接收数据的详细说明****************************/

/* ID: 0x0001  Byte:  11    比赛状态数据（固定以1Hz频率发送） */
typedef  struct 
{ 
 uint8_t game_type : 4;         // 位域[3:0] - 比赛类型：1=超级对抗赛，2=高校单项赛，3=人工智能挑战赛，4=高校联盟赛3V3，5=高校联盟赛步兵对抗
 uint8_t game_progress : 4;     // 位域[7:4] - 比赛阶段：0=未开始，1=准备，2=裁判系统自检，3=倒计时，4=比赛中，5=结算中
 uint16_t stage_remain_time;    // 当前阶段剩余时间（单位：秒）
 uint64_t SyncTimeStamp;        // UNIX时间戳，当机器人正确连接到NTP服务器后生效
} ext_game_state_t;

/* ID: 0x0002  Byte:  1    比赛结果数据（比赛结束时发送） */
typedef struct
{
	uint8_t winner;  // 比赛结果：0=平局，1=红方胜利，2=蓝方胜利
} ext_game_result_t;

/* ID: 0x0003  Byte:  16    机器人血量数据(仅己方) */
typedef struct
{
	uint16_t self_1_robot_HP;      // 己方1号英雄机器人血量
	uint16_t self_2_robot_HP;      // 己方2号工程机器人血量
	uint16_t self_3_robot_HP;      // 己方3号步兵机器人血量
	uint16_t self_4_robot_HP;      // 己方4号步兵机器人血量
	uint16_t reserved;             // 保留位
	uint16_t self_7_robot_HP;      // 己方7号哨兵机器人血量
	uint16_t self_outpost_HP;      // 己方前哨站血量
	uint16_t self_base_HP;         // 己方基地血量
} ext_game_robot_HP_t;

/* ID: 0x0101  Byte:  4    场地事件数据 */
typedef struct
{
	uint32_t event_type;
} ext_event_data_t;

/* ID: 0x0104  Byte:  3    裁判警告数据（己方判罚时触发，其余时间以1Hz频率发送） */
typedef struct
{
	uint8_t level;              // 己方最后一次受到判罚的等级：1=双方黄牌，2=黄牌，3=红牌，4=判负
	uint8_t offending_robot_id; // 违规机器人ID（判负和双方黄牌时为0，红1机器人ID=1，蓝1机器人ID=101）
	uint8_t count;              // 违规机器人对应判罚等级的违规次数（开局默认为0）
} ext_referee_warning_t;

/* ID: 0x0105  Byte:  3    飞镖发射相关数据（固定以1Hz频率发送） */
typedef struct
{
	uint8_t dart_remaining_time; // 己方飞镖发射剩余时间（单位：秒）
	uint16_t dart_info;          // 飞镖信息位域（16bit）
	                              // bit 0-2：最近一次己方飞镖击中的目标（3bit，0=未击中，1=前哨站，2=基地固定，3=基地随机固定，4=基地随机移动，5=基地末端移动）
	                              // bit 3-5：对方最近被击中的目标累计被击中计次数（3bit，开局默认0，至多为4）
	                              // bit 6-7：飞镖此时选定的击打目标（2bit，开局/未选定为0，基地固定=1，基地随机固定=2，基地随机移动=3，基地末端移动=4）
	                              // bit 8-15：保留
} ext_dart_info_t;

/* ID: 0X0201  Byte: 13    机器人状态数据（主控模块发送，固定以10Hz频率发送） */
typedef struct
{
	uint8_t robot_id;                        // 本机器人ID
	uint8_t robot_level;                     // 机器人等级
	uint16_t current_HP;                     // 机器人当前血量
	uint16_t maximum_HP;                     // 机器人血量上限
	uint16_t shooter_barrel_cooling_value;   // 机器人射击热量每秒冷却值
	uint16_t shooter_barrel_heat_limit;      // 机器人射击热量上限
	uint16_t chassis_power_limit;            // 机器人底盘功率上限
	uint8_t power_management_gimbal_output : 1;      // 位域[0] - 云台输出状态（1位），0=无输出，1=24V输出
	uint8_t power_management_chassis_output : 1;     // 位域[1] - 底盘输出状态（1位），0=无输出，1=24V输出
	uint8_t power_management_shooter_output : 1;     // 位域[2] - 发射机构输出状态（1位），0=无输出，1=24V输出
} ext_game_robot_state_t;

/* ID: 0X0202  Byte: 14    实时底盘缓冲能量和射击热量数据（主控模块发送，固定以10Hz频率发送） */
typedef struct
{
	uint16_t reserved1;                     // 保留位
	uint16_t reserved2;                     // 保留位
	uint32_t reserved3;                     // 保留位
	uint16_t buffer_energy;                 // 缓冲能量（单位：J）
	uint16_t shooter_17mm_1_barrel_heat;    // 第1个17mm发射机构的射击热量
	uint16_t shooter_42mm_barrel_heat;      // 42mm发射机构的射击热量
} ext_power_heat_data_t;

/* ID: 0x0203  Byte: 12    机器人位置数据（固定以1Hz频率发送） */
typedef struct
{
	float x;     // 本机器人位置x坐标，单位：m
	float y;     // 本机器人位置y坐标，单位：m
	float yaw;   // 本机器人测速模块的朝向，单位：度，正北为0度
} ext_game_robot_pos_t;

/* ID: 0x0204  Byte:  8    机器人增益和底盘能量数据（固定以3Hz频率发送） */
typedef struct
{
	uint8_t recovery_buff;          // 机器人回血增益（百分比），值为10表示每秒恢复血量上限的10%
	uint16_t cooling_buff;          // 机器人射击热量冷却增益具体值（直接值），值为x表示热量冷却增加x/s
	uint8_t defence_buff;           // 机器人防御增益（百分比），值为50表示50%防御增益
	uint8_t vulnerability_buff;     // 机器人负防御增益（百分比），值为30表示-30%防御增益
	uint16_t attack_buff;           // 机器人攻击增益（百分比），值为50表示50%攻击增益
	uint8_t energy_feedback;        // 机器人剩余能量值反馈（以16进制标识），仅在剩余能量<50%时反馈，其余默认为0x00
	                                 // bit 0：能量≥125%时为1，其余情况为0
	                                 // bit 1：能量≥100%时为1，其余情况为0
	                                 // bit 2：能量≥50%时为1，其余情况为0
	                                 // bit 3：能量≥30%时为1，其余情况为0
	                                 // bit 4：能量≥15%时为1，其余情况为0
	                                 // bit 5：能量≥5%时为1，其余情况为0
	                                 // bit 6：能量≥1%时为1，其余情况为0
	                                 // bit 7：保留
} ext_buff_musk_t;

/* ID: 0x0206  Byte:  1    伤害状态数据 */
typedef struct
{
	uint8_t armor_id : 4;   // 位域[3:0] - 装甲板ID，占4位，标识击中的装甲位置
	uint8_t hurt_type : 4;  // 位域[7:4] - 伤害类型，占4位，标识伤害类别
} ext_robot_hurt_t;

/* ID: 0x0207  Byte:  7    实时射击数据（弹丸发射后发送） */
typedef struct
{
	uint8_t bullet_type;    // 弹丸类型：bit1=17mm弹丸，bit2=42mm弹丸
	uint8_t shooter_id;     // 发射机构ID：1=17mm发射机构，2=保留，3=42mm发射机构
	uint8_t bullet_freq;    // 弹丸射频（单位：Hz）
	float bullet_speed;     // 弹丸初速度（单位：m/s）
} ext_shoot_data_t;

/* ID: 0x0208  Byte:  6    允许发弹量（固定以10Hz频率发送） */
typedef struct
{
	uint16_t projectile_allowance_17mm;     // 机器人自身拥有的17mm弹丸允许发弹量
	uint16_t projectile_allowance_42mm;     // 42mm弹丸允许发弹量
	uint16_t remaining_gold_coin;           // 剩余金币数量
	// 注意：协议表1-17中第6字节还有一个2字节的字段：
	// 堡垒增益点提供的储备17mm弹丸允许发弹量（该值与机器人是否实际占领堡垒无关）
} ext_projectile_allowance_t;

/* ID: 0x0209  Byte:  5    机器人RFID模块状态（固定以3Hz频率发送） */
typedef struct
{
	uint32_t rfid_status;                   // RFID卡检测状态位域（32bit位域）
	                                         // bit 0：己方基地增益点是否已检测到RFID卡
	                                         // bit 1：己方中央高地增益点
	                                         // bit 2：对方中央高地增益点
	                                         // bit 3：己方梯形高地增益点
	                                         // bit 4：对方梯形高地增益点
	                                         // bit 5：己方地形跨越增益点（飞坡）靠近己方一侧飞坡前
	                                         // bit 6：己方地形跨越增益点（飞坡）靠近己方一侧飞坡后
	                                         // bit 7：对方地形跨越增益点（飞坡）靠近对方一侧飞坡前
	                                         // bit 8：对方地形跨越增益点（飞坡）靠近对方一侧飞坡后
	                                         // bit 9：己方地形跨越增益点（中央高地下方）
	                                         // bit 10：己方地形跨越增益点（中央高地上方）
	                                         // bit 11：对方地形跨越增益点（中央高地下方）
	                                         // bit 12：对方地形跨越增益点（中央高地上方）
	                                         // bit 13：己方地形跨越增益点（公路下方）
	                                         // bit 14：己方地形跨越增益点（公路上方）
	                                         // bit 15：对方地形跨越增益点（公路下方）
	                                         // bit 16：对方地形跨越增益点（公路上方）
	                                         // bit 17：己方堡垒增益点
	                                         // bit 18：己方前哨站增益点
	                                         // bit 19：己方与资源区不重叠的补给区/RMUL补给区
	                                         // bit 20：己方与资源区重叠的补给区
	                                         // bit 21：己方装配增益点
	                                         // bit 22：对方装配增益点
	                                         // bit 23：中心增益点（仅RMUL适用）
	                                         // bit 24：对方堡垒增益点
	                                         // bit 25：对方前哨站增益点
	                                         // bit 26：己方地形跨越增益点（隧道）靠近己方一侧公路区下方
	                                         // bit 27：己方地形跨越增益点（隧道）靠近己方一侧公路区上方
	                                         // bit 28：己方地形跨越增益点（隧道）靠近己方梯形高地较低处
	                                         // bit 29：己方地形跨越增益点（隧道）靠近己方梯形高地较高处
	                                         // bit 30：对方地形跨越增益点（隧道）靠近对方一侧公路区下方
	                                         // bit 31：对方地形跨越增益点（隧道）靠近对方一侧公路区上方
	uint8_t rfid_status_extra;              // 扩展RFID状态
	                                         // bit 0：对方地形跨越增益点（隧道）靠近对方梯形高地较低处
	                                         // bit 1：对方地形跨越增益点（隧道）靠近对方梯形高地较高处
} ext_rfid_status_t;

/* ID: 0x020A  Byte:  6    飞镖选手端指令数据（固定以3Hz频率发送） */
typedef struct
{
	uint8_t dart_launch_opening_status;     // 飞镖发射站当前状态：0=已开启，1=关闭，2=正在开启或关闭中
	uint8_t reserved;                       // 保留位
	uint16_t target_change_time;            // 切换击打目标时的比赛剩余时间（单位：秒），无/未切换时默认为0
	uint16_t operate_launch_cmd_time;       // 最后一次操作手确定发射指令时的比赛剩余时间（单位：秒），初始值为0
} ext_dart_client_cmd_t;

/* ID: 0x020B  Byte: 40    地面机器人位置数据（发送给哨兵，固定以1Hz频率发送） */
typedef struct
{
	float hero_x;                           // 己方英雄机器人位置x坐标（单位：m）
	float hero_y;                           // 己方英雄机器人位置y坐标（单位：m）
	float engineer_x;                       // 己方工程机器人位置x坐标（单位：m）
	float engineer_y;                       // 己方工程机器人位置y坐标（单位：m）
	float standard_3_x;                     // 己方3号步兵机器人位置x坐标（单位：m）
	float standard_3_y;                     // 己方3号步兵机器人位置y坐标（单位：m）
	float standard_4_x;                     // 己方4号步兵机器人位置x坐标（单位：m）
	float standard_4_y;                     // 己方4号步兵机器人位置y坐标（单位：m）
	float reserved1;                        // 保留位
	float reserved2;                        // 保留位
	// 坐标系说明：场地围挡在红方补给站附近的交点为原点，
	// 沿场地长边向蓝方为X轴正方向，沿场地短边向红方停机坪为Y轴正方向
} ext_ground_robot_position_t;

/* ID: 0x020C  Byte:  2    雷达标记进度数据（固定以1Hz频率发送） */
typedef struct
{
	uint16_t mark_progress_status;          // 雷达标记进度状态位域（16bit）
	                                         // bit 0：对方1号英雄机器人易伤情况（被标记进度≥100时=1，否则=0）
	                                         // bit 1：对方2号工程机器人易伤情况
	                                         // bit 2：对方3号步兵机器人易伤情况
	                                         // bit 3：对方4号步兵机器人易伤情况
	                                         // bit 4：对方哨兵机器人易伤情况
	                                         // bit 5：己方1号英雄机器人特殊标识情况（被标记进度≥50时=1，否则=0）
	                                         // bit 6：己方2号工程机器人特殊标识情况
	                                         // bit 7：己方3号步兵机器人特殊标识情况
	                                         // bit 8：己方4号步兵机器人特殊标识情况
	                                         // bit 9：己方哨兵机器人特殊标识情况
	                                         // bit 10-15：保留
} ext_radar_mark_data_t;

/* ID: 0x020D  Byte:  6    哨兵自主决策信息同步（固定以1Hz频率发送） */
typedef struct
{
	uint32_t sentry_info;                   // 哨兵决策信息位域（32bit）
	                                         // bit 0-10：除远程兑换外，哨兵机器人成功兑换的允许发弹量（11bit）
	                                         // bit 11-14：哨兵机器人成功远程兑换允许发弹量的次数（4bit，开局为0，至多为4）
	                                         // bit 15-18：哨兵机器人成功远程兑换血量的次数（4bit，开局为0）
	                                         // bit 19：哨兵机器人当前是否可以确认免费复活（1bit，1表示可以）
	                                         // bit 20：哨兵机器人当前是否可以兑换立即复活（1bit，1表示可以）
	                                         // bit 21-30：哨兵机器人当前若兑换立即复活需要花费的金币数（10bit）
	                                         // bit 31：保留
	uint16_t sentry_info_extra;             // 哨兵扩展信息（16bit）
	                                         // bit 0-1：哨兵成功兑换的发弹量值（不含远程兑换）（2bit）
	                                         // bit 2-3：哨兵远程兑换发弹量的次数（2bit）
	                                         // bit 4-7：哨兵远程兑换血量的次数（4bit）
	                                         // bit 8-11：未定义
	                                         // bit 12-13：哨兵当前姿态（2bit，1=进攻，2=防御，3=移动）
	                                         // bit 14：己方能量机关是否能够进入正在激活状态（1bit，1表示可激活）
	                                         // bit 15：保留
} ext_sentry_info_t;

/* ID: 0x020E  Byte:  1    雷达自主决策信息同步（固定以1Hz频率发送） */
typedef struct
{
	uint8_t radar_info;                     // 雷达决策信息（8bit位域）
	                                         // bit 0-1：雷达是否拥有触发双倍易伤的机会（2bit，开局为0，至多为2）
	                                         // bit 2：对方是否正在被触发双倍易伤（1bit，0=未触发，1=正在触发）
	                                         // bit 3-4：己方加密等级/对方干扰波难度等级（2bit，开局为1，最高为3）
	                                         // bit 5：当前是否可以修改密钥（1bit，1=可修改）
	                                         // bit 6-7：保留
} ext_radar_info_t;

/****************************机器人交互数据****************************/
/****************************机器人交互数据****************************/
/* 发送的内容数据段最大为 113 检测是否超出大小限制?实际上图形段不会超，数据段最多30个，也不会超*/
/* 交互数据头结构 */
typedef struct
{
	uint16_t data_cmd_id; // 由于存在多个内容 ID，但整个cmd_id 上行频率最大为 10Hz，请合理安排带宽。注意交互部分的上行频率
	uint16_t sender_ID;
	uint16_t receiver_ID;
} ext_student_interactive_header_data_t;

/* 机器人id */
typedef enum
{
	// 红方机器人ID
	RobotID_RHero = 1,
	RobotID_REngineer = 2,
	RobotID_RStandard1 = 3,
	RobotID_RStandard2 = 4,
	RobotID_RStandard3 = 5,
	RobotID_RAerial = 6,
	RobotID_RSentry = 7,
	RobotID_RRadar = 9,
	// 蓝方机器人ID
	RobotID_BHero = 101,
	RobotID_BEngineer = 102,
	RobotID_BStandard1 = 103,
	RobotID_BStandard2 = 104,
	RobotID_BStandard3 = 105,
	RobotID_BAerial = 106,
	RobotID_BSentry = 107,
	RobotID_BRadar = 109,
} Robot_ID_e;

/* 交互数据ID */
typedef enum
{
	UI_Data_ID_Del = 0x100,
	UI_Data_ID_Draw1 = 0x101,
	UI_Data_ID_Draw2 = 0x102,
	UI_Data_ID_Draw5 = 0x103,
	UI_Data_ID_Draw7 = 0x104,
	UI_Data_ID_DrawChar = 0x110,

	/* 自定义交互数据部分 */
	Communicate_Data_ID = 0x0200,

} Interactive_Data_ID_e;
/* 交互数据长度 */
typedef enum
{
	Interactive_Data_LEN_Head = 6,
	UI_Operate_LEN_Del = 2,
	UI_Operate_LEN_PerDraw = 15,
	UI_Operate_LEN_DrawChar = 15 + 30,

	/* 自定义交互数据部分 */
	// Communicate_Data_LEN = 5,

} Interactive_Data_Length_e;

/****************************自定义交互数据****************************/
/*
	学生机器人间通信 cmd_id 0x0301，内容 ID:0x0200~0x02FF
	自定义交互数据 机器人间通信：0x0301。
	发送频率：上限 10Hz
*/
// 自定义交互数据协议，可更改，更改后需要修改最上方宏定义数据长度的值
typedef struct
{
	uint8_t data[Communicate_Data_LEN]; // 数据段,n需要小于113
} robot_interactive_data_t;

// 机器人交互信息_发送
typedef struct
{
	xFrameHeader FrameHeader;
	uint16_t CmdID;
	ext_student_interactive_header_data_t datahead;
	robot_interactive_data_t Data; // 数据段
	uint16_t frametail;
} Communicate_SendData_t;
// 机器人交互信息_接收
typedef struct
{
	ext_student_interactive_header_data_t datahead;
	robot_interactive_data_t Data; // 数据段
} Communicate_ReceiveData_t;

/****************************UI交互数据****************************/

/* 图形数据 - UI交互数据结构体（用于选手端绘制图形） */
typedef struct
{
	uint8_t graphic_name[3];                           // 图形名称（3字节），用于删除、修改等操作中作为索引
	// ===== 图形配置1：第一个32bit =====
	uint32_t operate_tpye : 3;                         // 位域[2:0] - 图形操作（3bit）：0=无操作，1=增加，2=修改，3=删除
	uint32_t graphic_tpye : 3;                         // 位域[5:3] - 图形类型（3bit）：0=直线，1=矩形，2=圆，3=椭圆，4=圆弧，5=浮点数，6=整型数，7=字符
	uint32_t layer : 4;                                // 位域[9:6] - 图层（4bit），范围0-9
	uint32_t color : 4;                                // 位域[13:10] - 颜色（4bit）：0=主色，1=黄色，2=绿色，3=橙色，4=紫红色，5=粉色，6=青色，7=黑色，8=白色
	uint32_t start_angle : 9;                          // 位域[22:14] - 起始角度（9bit）：用于圆弧，范围0-360度（12点钟方向为0度，顺时针）
	uint32_t end_angle : 9;                            // 位域[31:23] - 结束角度（9bit）：用于圆弧，范围0-360度
	// ===== 图形配置2：第二个32bit =====
	uint32_t width : 10;                               // 位域[9:0] - 线宽（10bit），单位：像素，建议字体大小与线宽比例为10:1
	uint32_t start_x : 11;                             // 位域[20:11] - 起点/圆心X坐标（11bit），范围0-2047
	uint32_t start_y : 11;                             // 位域[31:21] - 起点/圆心Y坐标（11bit），范围0-2047
	// ===== 图形配置3：第三个32bit（根据图形类型含义不同） =====
	uint32_t radius : 10;                              // 位域[9:0]：圆的半径/椭圆长半轴（10bit，像素），或浮点数字体大小/整数字体大小
	uint32_t end_x : 11;                               // 位域[20:11]：直线/矩形终点/对角顶点X坐标，或椭圆/圆弧X半轴长度
	uint32_t end_y : 11;                               // 位域[31:21]：直线/矩形终点/对角顶点Y坐标，或椭圆/圆弧Y半轴长度
	// 坐标系说明：(0,0)为屏幕左下角，(1920,1080)为屏幕右上角
	// 图形细节参数说明：
	// - 直线：width=线宽，start_x/y=起点，end_x/y=终点
	// - 矩形：width=线宽，start_x/y=矩形圆心，end_x/y=对角顶点
	// - 正圆：width=线宽，start_x/y=圆心，radius=半径
	// - 椭圆：width=线宽，start_x/y=椭圆中心，end_x/y=半轴长度
	// - 圆弧：width=线宽，start_x/y=圆心，start_angle/end_angle=圆弧范围，end_x/y=半轴长度
	// - 浮点数：width=线宽，radius=字体大小，end_x/y=实际显示值（需除以1000）
	// - 整型数：width=线宽，radius=字体大小，end_x/y=32位整型数值
	// - 字符串：width=线宽，radius=字体大小，其他字段用于显示参数
} Graph_Data_t;

typedef struct
{
	Graph_Data_t Graph_Control;             // 图形配置（与Graph_Data_t相同）
	uint8_t show_Data[30];                  // 字符串数据（最多30字节），用于显示字符/文本内容
} String_Data_t; // 打印字符串数据结构体

/* 删除操作 */
typedef enum
{
	UI_Data_Del_NoOperate = 0,   // 空操作，不执行删除
	UI_Data_Del_Layer = 1,       // 删除指定图层
	UI_Data_Del_ALL = 2,         // 删除全部图层，后面的参数已经不重要
} UI_Delete_Operate_e;

/* 图形配置参数__图形操作 */
typedef enum
{
	UI_Graph_ADD = 1,     // 新增图形
	UI_Graph_Change = 2,  // 修改已存在的图形
	UI_Graph_Del = 3,     // 删除指定图形
} UI_Graph_Operate_e;

/* 图形配置参数__图形类型 */
typedef enum
{
	UI_Graph_Line = 0,       // 直线
	UI_Graph_Rectangle = 1,  // 矩形
	UI_Graph_Circle = 2,     // 整圆
	UI_Graph_Ellipse = 3,    // 椭圆
	UI_Graph_Arc = 4,        // 圆弧
	UI_Graph_Float = 5,      // 浮点型数值
	UI_Graph_Int = 6,        // 整形数值
	UI_Graph_Char = 7,       // 字符型
} UI_Graph_Type_e;

/* 图形配置参数__图形颜色 */
typedef enum
{
	UI_Color_Main = 0,           // 红蓝主色（己方颜色）
	UI_Color_Yellow = 1,         // 黄色
	UI_Color_Green = 2,          // 绿色
	UI_Color_Orange = 3,         // 橙色
	UI_Color_Purplish_red = 4,   // 紫红色
	UI_Color_Pink = 5,           // 粉色
	UI_Color_Cyan = 6,           // 青色
	UI_Color_Black = 7,          // 黑色
	UI_Color_White = 8,          // 白色
} UI_Graph_Color_e;

#pragma pack()

#endif
