#ifndef SP_VISION_H
#define SP_VISION_H

#include "bsp_usart.h"

#pragma pack(1)

//define帧头 head[2]={'S','P'}
#define SP_VISION_FRAME_HEADER   {'S','P'}

typedef enum
{
	SP_VISION_MODE_IDLE, // 空闲
	SP_VISION_MODE_AIM,  // 自瞄
	SP_VISION_MODE_SMALL_SIG, // 小符
	SP_VISION_MODE_BIG_SIG,   // 大符
} SP_Vision_mode_e;


typedef struct
{
	uint8_t head[2];
	uint8_t mode; // 0: 不控制, 1: 控制云台但不开火，2: 控制云台且开火
	float yaw;
	float yaw_vel;
	float yaw_acc;
	float pitch;
	float pitch_vel;
	float pitch_acc;
	uint16_t crc16;

} SP_Vision_Recv_s;

typedef struct
{
	uint8_t head[2];
	uint8_t mode; // 0: 空闲, 1: 自瞄, 2: 小符, 3: 大符
	float q[4];	  // wxyz顺序
	float yaw;
	float yaw_vel;
	float pitch;
	float pitch_vel;
	float bullet_speed;
	uint16_t bullet_count; // 子弹累计发送次数
	float yaw_offset; //大小云台偏移角
	uint8_t enemy_color; // 0: red 1: blue
	uint16_t crc16;
} SP_Vision_Send_s;



typedef enum
{
	COLOR_NONE = 0,
	COLOR_BLUE = 1,
	COLOR_RED = 2,
} Enemy_Color_e;


typedef enum
{
	BULLET_SPEED_NONE = 0,
	BIG_AMU_10 = 10,
	SMALL_AMU_15 = 15,
	BIG_AMU_16 = 16,
	SMALL_AMU_18 = 18,
	SMALL_AMU_30 = 30,
} Bullet_Speed_e;
#pragma pack()

/**
 * @brief 调用此函数初始化和视觉的串口通信
 *
 * @param handle 用于和视觉通信的串口handle(C板上一般为USART1,丝印为USART2,4pin)
 */
SP_Vision_Recv_s *SP_VisionInit();

/**
 * @brief 发送视觉数据
 *
 */
void SP_VisionSend();

void SP_Vision_Set_GimbalAttitude(float yaw, float yaw_vel, float pitch, float pitch_vel, float roll);

void SP_Vision_Set_BulletSpeed(float speed);

void SP_Vision_Set_BulletCount(uint16_t count);

void SP_Vision_Set_Mode(SP_Vision_mode_e mode);

void SP_Vision_Set_EnemyColor(uint8_t color);

void SP_Vision_Set_YawOffset(float offset);

extern uint8_t sp_vision_online;

#endif // !MASTER_PROCESS_H
