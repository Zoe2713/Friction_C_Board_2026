/**
 * @file tuchuan_protocol.h
 * @author kidneygood (you@domain.com)
 * @author MeroTearn
 * @version 0.1
 * @date 2025-03-19
 *
 * @copyright Copyright (c) HNU YueLu EC 2022
 * @copyright Copyright (c) JNU SHARK 2025
 *
 *
 */
#ifndef RV_protocol_H
#define RV_protocol_H
#include "stdint.h"
#include "main.h"
#include "usart.h"

/****************************图传遥控器相关定义****************************/
// 用于遥控器数据读取,遥控器数据是一个大小为2的数组
// 使用 #ifndef 保护,避免与 remote_control.h 重复定义
#ifndef LAST
#define LAST 1
#endif
#ifndef TEMP
#define TEMP 0
#endif

// 获取按键操作
#ifndef KEY_PRESS
#define KEY_PRESS 0
#endif
#ifndef KEY_STATE
#define KEY_STATE 1
#endif
#ifndef KEY_PRESS_WITH_CTRL
#define KEY_PRESS_WITH_CTRL 1
#endif
#ifndef KEY_PRESS_WITH_SHIFT
#define KEY_PRESS_WITH_SHIFT 2
#endif

// 检查接收值是否出错
#ifndef RC_CH_VALUE_MIN
#define RC_CH_VALUE_MIN ((uint16_t)364)
#endif
#ifndef RC_CH_VALUE_OFFSET
#define RC_CH_VALUE_OFFSET ((uint16_t)1024)
#endif
#ifndef RC_CH_VALUE_MAX
#define RC_CH_VALUE_MAX ((uint16_t)1684)
#endif

#define MOUSE_VALUE_MIN -32768
#define MOUSE_VALUE_MAX 32767
#define MOUSE_VALUE_STOP 0

/* ----------------------- RC Switch Definition----------------------------- */
// 三个判断cns开关状态的宏
#define switchCNS_is_s(s) (s == switch_cns_s)
#define switchCNS_is_n(s) (s == switch_cns_n)
#define switchCNS_is_c(s) (s == switch_cns_c)
#define Key_left_is_on(s) (s == 1)
#define Key_right_is_on(s) (s == 1)

/* ----------------------- PC Key Definition-------------------------------- */
#ifndef Key_W
#define Key_W 0
#endif
#ifndef Key_S
#define Key_S 1
#endif
#ifndef Key_D
#define Key_D 2
#endif
#ifndef Key_A
#define Key_A 3
#endif
#ifndef Key_Shift
#define Key_Shift 4
#endif
#ifndef Key_Ctrl
#define Key_Ctrl 5
#endif
#ifndef Key_Q
#define Key_Q 6
#endif
#ifndef Key_E
#define Key_E 7
#endif
#ifndef Key_R
#define Key_R 8
#endif
#ifndef Key_F
#define Key_F 9
#endif
#ifndef Key_G
#define Key_G 10
#endif
#ifndef Key_Z
#define Key_Z 11
#endif
#ifndef Key_X
#define Key_X 12
#endif
#ifndef Key_C
#define Key_C 13
#endif
#ifndef Key_V
#define Key_V 14
#endif
#ifndef Key_B
#define Key_B 15
#endif

#define switch_cns_c 0
#define switch_cns_n 1
#define switch_cns_s 2

/****************************自定义控制器状态****************************/
#if !defined(ROBOT_DEF_H) && !defined(CUSTOM_CONTROLLER_STATUS_E_DEFINED)
#define CUSTOM_CONTROLLER_STATUS_E_DEFINED
typedef enum
{
    CONTROLLER_OFFLINE = 0, // 离线
    CONTROLLER_ONLINE,
    CONTROLLER_ERROR_STOP   // 急停模式
} custom_controller_status_e;
#endif

/****************************图传链路协议定义****************************/
#define VT_SOF 0xA5 // 起始字节,协议固定为0xA5
#pragma pack(1)
/****************************通信协议格式****************************/
/* 通信协议格式偏移，枚举类型,代替#define声明 */
typedef enum
{
	FRAME_HEADER_Offset = 0,//帧头
	CMD_ID_Offset = 5,//cmd_id
	DATA_Offset = 7,//数据起始位置
} CommunicationProtocol_Offset_e;
/* 通信协议长度 */
typedef enum
{
	LEN_HEADER = 5, // 帧头长
	LEN_CMDID = 2,	// 命令码长度
	LEN_TAIL = 2,	// 帧尾CRC16
	LEN_CRC8 = 4, // 帧头CRC8校验长度=帧头+数据长+包序号
} CommunicationProtocol_Length_e;

/****************************帧头****************************/
/* 帧头偏移 */
typedef enum
{
	SOF_Offset = 0,		 // 起始位
	DATA_LENGTH_Offset = 1, // 帧内数据长度,根据这个来获取数据长度
	SEQ_Offset = 3,		 // 包序号
	CRC8_Offset = 4		 // CRC8
} FrameHeaderOffset_e;

/* 帧头定义 */
typedef enum
{
    SOF = 1,
    DATA_LENGTH = 2,
    SEQ = 1,
    CRC8 = 1
} FrameHeader_t;
/****************************cmd_id命令码说明****************************/
typedef enum
{
	ID_CustomController_data = 0x0302,			   // 自定义控制器数据
	ID_Mouse_Keyboard_Data = 0x0304,			   	   // 键鼠遥控数据
	ID_CustomController_FeedBack_Data = 0x0309,		//自定义控制器反馈数据（RMUL不可用）
    ID_CustomClient_FeedBack_Data = 0x0310,         //自定义客户端反馈数据
    ID_SetImageChannel = 0x0F01,                   //设置图传图像通道
    ID_GetImageChannel = 0x0F02                 //获取图传图像通道
} CmdID_e;

/****************************图传通道数据段偏移****************************/
/* 命令码数据段长,根据官方协议来定义长度，还有自定义数据长度 */
typedef enum
{
	LEN_CustomController = 30,							 // 0x0302
	LEN_Mouse_Keyboard = 30,							 // 0x0304
	LEN_CustomController_FeedBack = 30,					// 0x0309
    LEN_CustomClient_FeedBack_Data = 150,               //0x0310
    LEN_SetImageChannel = 2,                            // 0x0F01 设置图传通道（偏移1为通道号）
    LEN_GetImageChannel = 2                             // 0x0F02 查询图传通道（发送0字节或2字节，反馈2字节）

} DataLength_e;
/* 0x0F01 设置图传通道 / 0x0F02 查询图传通道 数据段偏移 */
typedef enum
{
    ImageChannel_Reserved = 0,  // 保留字节
    ImageChannel_Value = 1      // 通道号字节偏移（值为1-6，0表示未设置）
} ImageChannelDataOffset_e;
/****************************接收数据的详细说明****************************/
/* ID: 0x0302  Byte:  30    自定义控制器数据 */
typedef struct
{
	uint8_t controller_state;//0x00=离线,0X01=自动模式，0X02=手动模式，0X03=急停状态
	uint16_t base_axis_position;
	uint16_t l_axis_position;
	uint16_t u_axis_position;
	uint16_t wrist_axis_yaw_position;
	uint16_t wrist_axis_roll_position;
	uint16_t wrist_axis_pitch_position;
	float end_effector_position;
	uint8_t  sucker_status; // 0x00=吸盘吸附,0x01=吸盘释放
	uint8_t  release_mode; // 0x00=IDLE,0X01释放右侧矿石,0X02释放左侧矿石
	uint8_t reserved[11];  // 协议剩余保留字节
} customcontroller_data_t;
typedef struct
{
	uint8_t controller_state;//0x00=离线,0X01=自动模式，0X02=手动模式，0X03=急停状态
	float base_axis_degree;
	float l_axis_degree;
	float u_axis_degree;
	float wrist_axis_yaw_degree;
	float wrist_axis_roll_degree;
	float wrist_axis_pitch_degree;
	float end_effector_degree;
	uint8_t sucker_status; // 0x00=吸盘吸附,0x01=吸盘释放
	uint8_t release_mode; // 0x00=IDLE,0X01释放左侧侧矿石,0X02释放右侧矿石
	uint8_t init_flag; // 0x00=未初始化,0x01=已初始化
} customcontroller_real_data_t;
/* ID: 0x0304  Byte:  30    图传链路键鼠数据(原始数据) */
typedef struct
{
	int16_t mouse_x; // 鼠标x轴速度 (偏移0-1)
	int16_t mouse_y; // 鼠标y轴速度 (偏移2-3)
	int16_t mouse_z; // 鼠标z轴速度/滚轮 (偏移4-5)
	int8_t left_button_down; // 鼠标左键按下 (偏移6)
	int8_t right_button_down; // 鼠标右键按下 (偏移7)
	uint16_t keyboard_value; // 键盘按键位域值 (偏移8-9)
	uint16_t reserved; // 保留 (偏移10-11)
	uint8_t reserved_bytes[18]; // 协议剩余保留字节
} mouse_keyboard_data_t;

/****************************图传遥控器数据结构****************************/
// 待测试的位域结构体,可以极大提升解析速度
typedef union
{
    struct // 用于访问键盘状态
    {
        uint16_t w : 1;
        uint16_t s : 1;
        uint16_t d : 1;
        uint16_t a : 1;
        uint16_t shift : 1;
        uint16_t ctrl : 1;
        uint16_t q : 1;
        uint16_t e : 1;
        uint16_t r : 1;
        uint16_t f : 1;
        uint16_t g : 1;
        uint16_t z : 1;
        uint16_t x : 1;
        uint16_t c : 1;
        uint16_t v : 1;
        uint16_t b : 1;
    };
    uint16_t keys; // 用于memcpy而不需要进行强制类型转换
} TC_Key_t;

/* 图传链路键鼠数据(解析后) */
typedef struct
{
	struct {
		int16_t x;    // 鼠标X轴速度
		int16_t y;    // 鼠标Y轴速度
		int16_t z;    // 鼠标滚轮
		uint8_t press_l;  // 左键按下
		uint8_t press_r;  // 右键按下
	} mouse;
	TC_Key_t key;  // 键盘按键位域(使用与图传遥控器相同的Key_t结构)
} TC_MouseKey_t;
/* 帧头结构体定义 */
typedef struct
{
	uint8_t SOF;
	uint16_t DataLength;
	uint8_t Seq;
	uint8_t CRC8;
} xFrameHeader;
/* ID: 0x0309  Byte:  30    自定义控制器数据 */
typedef struct
{
	uint8_t reserve[30]; // 保留数据
} customcontroller_feedback_data_t;
/* ID: 0x0310  Byte:  150    自定义客户端反馈数据 */
typedef struct
{
    uint8_t reserve[150]; // 保留数据
} customclient_feedback_data_t;
/* ID: 0x0F01  Byte:  2    设置图传图像通道 */
typedef struct
{
    uint8_t reserved;      // 保留字节（偏移0）
    uint8_t channel;       // 通道号（偏移1），值为1-6
} SetImageChannel_t;

/* ID: 0x0F02  Byte:  2    查询图传图像通道（反馈数据结构相同） */
typedef struct
{
    uint8_t reserved;      // 保留字节（偏移0）
    uint8_t channel;       // 通道号（偏移1），反馈值1-6表示当前通道，0表示未设置
} GetImageChannel_t;

typedef struct
{
	xFrameHeader FrameHeader; // 接收到的帧头信息
	uint16_t CmdID;
	customcontroller_data_t ControllerData;					// 0x0302
	mouse_keyboard_data_t MouseKeyData;						// 0x0304 原始数据
	TC_MouseKey_t MouseKeyParsed;  // 0x0304 解析后的数据
	customcontroller_feedback_data_t ControllerFeedData;	// 0x0309
    customclient_feedback_data_t CustomClientFeedData;     //0x0310
	SetImageChannel_t SetImageChannelData;                  // 0x0F01 设置图传通道
	GetImageChannel_t GetImageChannelData;                  // 0x0F02 查询图传通道
	uint8_t init_flag;
} TuChuan_Data_t;

_Static_assert(sizeof(customcontroller_data_t) == LEN_CustomController,
			   "customcontroller_data_t size must match protocol length");
_Static_assert(sizeof(mouse_keyboard_data_t) == LEN_Mouse_Keyboard,
			   "mouse_keyboard_data_t size must match protocol length");
_Static_assert(sizeof(customcontroller_feedback_data_t) == LEN_CustomController_FeedBack,
			   "customcontroller_feedback_data_t size must match protocol length");
_Static_assert(sizeof(customclient_feedback_data_t) == LEN_CustomClient_FeedBack_Data,
			   "customclient_feedback_data_t size must match protocol length");
_Static_assert(sizeof(SetImageChannel_t) == LEN_SetImageChannel,
			   "SetImageChannel_t size must match protocol length");
_Static_assert(sizeof(GetImageChannel_t) == LEN_GetImageChannel,
			   "GetImageChannel_t size must match protocol length");
typedef struct
{
	xFrameHeader FrameHeader; // 帧头
	uint16_t CmdID; // 命令码
	customcontroller_data_t ControllerData; // 自定义控制器数据
	uint16_t CRC16; // CRC16校验
} vision_transmission_data_t;

// 图传遥控器数据结构
typedef struct
{
    struct
    {
        int16_t rocker_r_; // 右水平
        int16_t rocker_r1; // 右竖直
        int16_t rocker_l1; // 左竖直
        int16_t rocker_l_; // 左水平
        int16_t dial;      // 侧边拨轮

        uint8_t key_left;  // 左侧按键
        uint8_t key_right; // 右侧按键
        uint8_t key_stop;  //暂停按键
        uint8_t switch_CNS;   //cns开关
        uint8_t key_trigger;//扳机按键
    } rc;
    struct
    {
        int16_t x;
        int16_t y;
        int16_t z;
        uint8_t press_l;
        uint8_t press_r;
        uint8_t press_m;
    } mouse;

    TC_Key_t key[3]; // 改为位域后的键盘索引,空间减少8倍,速度增加16~倍
    uint8_t key_count[3][16];
} TURC_ctrl_t;

#pragma pack()

#endif
