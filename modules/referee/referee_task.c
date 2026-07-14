/**
 * @file referee.C
 * @author kidneygood (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2022-11-18
 *
 * @copyright Copyright (c) 2022
 *
 */
#include "referee_task.h"
#include "robot_def.h"
#include "rm_referee.h"
#include "referee_UI.h"
#include "string.h"
#include "cmsis_os.h"
#include "math.h"
#include "super_cap.h"

#define UI_KEEP 1

static Referee_Interactive_info_t *Interactive_data; // UI绘制需要的机器人状态数据
static referee_info_t *referee_recv_info;            // 接收到的裁判系统数据
uint8_t UI_Seq;                                      // 包序号，供整个referee文件使用
uint8_t UI_Init_Refrash = 0;
static uint8_t ui_init_done = 0u;
// @todo 不应该使用全局变量

/**
 * @brief  判断各种ID，选择客户端ID
 * @param  referee_info_t *referee_recv_info
 * @retval none
 * @attention
 */
static void DeterminRobotID()
{
    // id小于7是红色,大于7是蓝色,0为红色，1为蓝色   #define Robot_Red 0    #define Robot_Blue 1
    referee_recv_info->referee_id.Robot_Color = referee_recv_info->GameRobotState.robot_id > 7 ? Robot_Blue : Robot_Red;
    referee_recv_info->referee_id.Robot_ID = referee_recv_info->GameRobotState.robot_id;
    referee_recv_info->referee_id.Cilent_ID = 0x0100 + referee_recv_info->referee_id.Robot_ID; // 计算客户端ID
    referee_recv_info->referee_id.Receiver_Robot_ID = 0;
}

static void MyUIRefresh(referee_info_t *referee_recv_info, Referee_Interactive_info_t *_Interactive_data);
static void UIChangeCheck(Referee_Interactive_info_t *_Interactive_data); // 模式切换检测
// static void RobotModeTest(Referee_Interactive_info_t *_Interactive_data); // 测试用函数，实现模式自动变化

referee_info_t *UITaskInit(UART_HandleTypeDef *referee_usart_handle, Referee_Interactive_info_t *UI_data)
{
    referee_recv_info = RefereeInit(referee_usart_handle); // 初始化裁判系统的串口,并返回裁判系统反馈数据指针
    Interactive_data = UI_data;                            // 获取UI绘制需要的机器人状态数据
    referee_recv_info->init_flag = 1;
    return referee_recv_info;
}

void UITask()
{
    // RobotModeTest(Interactive_data); // 测试用函数，实现模式自动变化,用于检查该任务和裁判系统是否连接正常
    MyUIRefresh(referee_recv_info, Interactive_data);
}

static Graph_Data_t UI_shoot_line[10]; // 射击准线
static Graph_Data_t UI_Energy[4];      // 电容能量条
static Graph_Data_t UI_Vision[3];      // 视觉标识框
static Graph_Data_t UI_heat[3];        // 热量标识
static String_Data_t UI_State_sta[7];  // 机器人状态,静态只需画一次
static String_Data_t UI_State_dyn[10]; // 机器人状态,动态先add才能change

// 新UI
static String_Data_t UI_RobotState_static[5];    // 机器人信息,静态只需画一次
static Graph_Data_t UI_RobotState_pilot_lamp[5]; // 机器人信息,指示灯动态
static String_Data_t UI_DeviceStatus[10];
static String_Data_t UI_ModeSelector_static[5];  // 模式选择,静态只需画一次
static Graph_Data_t UI_ModeSelector_dynamic[5];  // 模式选择,动态显示当前
static Graph_Data_t UI_OffsetAngle_ARC[1];       // 偏移角度显示
static String_Data_t UI_Vision_Mode[2];          // 视觉模式显示
static Graph_Data_t UI_FricSpeed[1];             // 摩擦轮转速显示
static Graph_Data_t UI_TargetID[1];              // 目标ID显示

#define YELLOW_CROSSHAIR_CENTER_X 930
#define YELLOW_CROSSHAIR_CENTER_Y 315
#define YELLOW_CROSSHAIR_HALF_WIDTH 70
#define YELLOW_CROSSHAIR_HALF_HEIGHT 45

#define RED_CROSSHAIR_CENTER_X 960
#define RED_CROSSHAIR_CENTER_Y 670
#define RED_CROSSHAIR_HALF_WIDTH 38
#define RED_CROSSHAIR_HALF_HEIGHT 32
#define RED_CROSSHAIR_LAYER 9
#define RED_CROSSHAIR_COLOR UI_Color_Purplish_red
#define RED_CROSSHAIR_WIDTH 4

#define DEVICE_STATUS_X 340
#define DEVICE_STATUS_TOP_Y 830
#define DEVICE_STATUS_TEXT_SIZE 18
#define DEVICE_STATUS_LINE_PITCH_Y 24
#define DEVICE_STATUS_MAX_LINES 10
#define DEVICE_STATUS_SCROLL_PERIOD_TICKS 1000u

#define DEVICE_STATUS_CHASSIS_OFFLINE  (1u << 0)
#define DEVICE_STATUS_LOADER_OFFLINE   (1u << 1)
#define DEVICE_STATUS_FRICTION_OFFLINE (1u << 2)
#define DEVICE_STATUS_YAW_OFFLINE      (1u << 3)
#define DEVICE_STATUS_PITCH_OFFLINE    (1u << 4)

static uint8_t ui_device_status_scroll_start = 0u;
static uint16_t ui_device_status_scroll_ticks = 0u;

typedef struct
{
    uint32_t mask;
    const char *name;
    uint8_t group;
} UIDeviceStatusItem_s;

static const UIDeviceStatusItem_s UI_DEVICE_STATUS_ITEMS[] = {
    { DEVICE_STATUS_CHASSIS_OFFLINE,  "CHASSIS", 0u },
    { DEVICE_STATUS_LOADER_OFFLINE,   "LOADER",  0u },
    { DEVICE_STATUS_FRICTION_OFFLINE, "FRIC",    0u },
    { DEVICE_STATUS_YAW_OFFLINE,      "GMB YAW", 0u },
    { DEVICE_STATUS_PITCH_OFFLINE,    "GMB PIT", 0u },
};

#define UI_DEVICE_STATUS_COUNT \
    ((uint8_t)(sizeof(UI_DEVICE_STATUS_ITEMS) / sizeof(UI_DEVICE_STATUS_ITEMS[0])))

static const char UI_DEVICE_STATUS_GRAPH_NAMES[DEVICE_STATUS_MAX_LINES][4] = {
    "ds0", "ds1", "ds2", "ds3", "ds4",
    "ds5", "ds6", "ds7", "ds8", "ds9",
};

static uint32_t MotorOnlineStatusToOfflineFlags(uint8_t motor_status)
{
    uint32_t flags = 0u;

    if ((motor_status & MOTOR_STATUS_CHASSIS_ONLINE) == 0u)
    {
        flags |= DEVICE_STATUS_CHASSIS_OFFLINE;
    }
    if ((motor_status & MOTOR_STATUS_LOADER_ONLINE) == 0u)
    {
        flags |= DEVICE_STATUS_LOADER_OFFLINE;
    }
    if ((motor_status & MOTOR_STATUS_FRICTION_ONLINE) == 0u)
    {
        flags |= DEVICE_STATUS_FRICTION_OFFLINE;
    }
    if ((motor_status & MOTOR_STATUS_YAW_ONLINE) == 0u)
    {
        flags |= DEVICE_STATUS_YAW_OFFLINE;
    }
    if ((motor_status & MOTOR_STATUS_PITCH_ONLINE) == 0u)
    {
        flags |= DEVICE_STATUS_PITCH_OFFLINE;
    }

    return flags;
}

static uint32_t UIDeviceStatusGroupedMask(uint32_t flags)
{
    uint32_t grouped = 0u;

    for (uint8_t i = 0u; i < UI_DEVICE_STATUS_COUNT; i++)
    {
        if (UI_DEVICE_STATUS_ITEMS[i].group &&
            ((flags & UI_DEVICE_STATUS_ITEMS[i].mask) == UI_DEVICE_STATUS_ITEMS[i].mask))
        {
            grouped |= UI_DEVICE_STATUS_ITEMS[i].mask;
        }
    }

    return grouped;
}

static uint8_t UIDeviceStatusItemActive(const UIDeviceStatusItem_s *item,
                                        uint32_t flags,
                                        uint32_t grouped_mask)
{
    if (item->group)
    {
        return ((flags & item->mask) == item->mask) ? 1u : 0u;
    }

    return ((flags & item->mask) != 0u && (grouped_mask & item->mask) == 0u) ? 1u : 0u;
}

static uint8_t UIDeviceStatusOfflineCount(uint32_t flags)
{
    uint8_t count = 0u;
    const uint32_t grouped_mask = UIDeviceStatusGroupedMask(flags);

    for (uint8_t i = 0u; i < UI_DEVICE_STATUS_COUNT; i++)
    {
        if (UIDeviceStatusItemActive(&UI_DEVICE_STATUS_ITEMS[i], flags, grouped_mask))
        {
            count++;
        }
    }

    return count;
}

static const char *UIDeviceStatusNameAt(uint32_t flags, uint8_t offline_index)
{
    uint8_t count = 0u;
    const uint32_t grouped_mask = UIDeviceStatusGroupedMask(flags);

    for (uint8_t i = 0u; i < UI_DEVICE_STATUS_COUNT; i++)
    {
        if (UIDeviceStatusItemActive(&UI_DEVICE_STATUS_ITEMS[i], flags, grouped_mask))
        {
            if (count == offline_index)
            {
                return UI_DEVICE_STATUS_ITEMS[i].name;
            }
            count++;
        }
    }

    return "";
}

static void DrawDeviceStatusLine(uint8_t line, uint32_t operate, uint32_t color,
                                 const char *name, uint8_t offline)
{
    const uint32_t y = DEVICE_STATUS_TOP_Y - line * DEVICE_STATUS_LINE_PITCH_Y;

    if (offline)
    {
        UICharDraw(&UI_DeviceStatus[line], (char *)UI_DEVICE_STATUS_GRAPH_NAMES[line],
                   operate, 8, color, DEVICE_STATUS_TEXT_SIZE, 2,
                   DEVICE_STATUS_X, y, "%-10s OFFLINE", (char *)name);
    }
    else if (line == 0u)
    {
        UICharDraw(&UI_DeviceStatus[line], (char *)UI_DEVICE_STATUS_GRAPH_NAMES[line],
                   operate, 8, color, DEVICE_STATUS_TEXT_SIZE, 2,
                   DEVICE_STATUS_X, y, "ALL DEVICES ONLINE");
    }
    else
    {
        UICharDraw(&UI_DeviceStatus[line], (char *)UI_DEVICE_STATUS_GRAPH_NAMES[line],
                   operate, 8, color, DEVICE_STATUS_TEXT_SIZE, 2,
                   DEVICE_STATUS_X, y, "                  ");
    }
}

static void DrawDeviceStatus(uint32_t flags, uint32_t operate)
{
    const uint8_t offline_count = UIDeviceStatusOfflineCount(flags);
    const uint32_t color = (offline_count == 0u) ? UI_Color_Green : UI_Color_Purplish_red;
    const uint8_t visible_count = (offline_count > DEVICE_STATUS_MAX_LINES) ?
                                  DEVICE_STATUS_MAX_LINES : offline_count;

    for (uint8_t line = 0u; line < DEVICE_STATUS_MAX_LINES; line++)
    {
        if (offline_count == 0u)
        {
            DrawDeviceStatusLine(line, operate, color, NULL, 0u);
        }
        else
        {
            if (line < visible_count)
            {
                uint8_t offline_index = (uint8_t)(ui_device_status_scroll_start + line);

                if (offline_count > DEVICE_STATUS_MAX_LINES && offline_index >= offline_count)
                {
                    offline_index = (uint8_t)(offline_index - offline_count);
                }

                DrawDeviceStatusLine(line, operate, color,
                                     UIDeviceStatusNameAt(flags, offline_index), 1u);
            }
            else
            {
                DrawDeviceStatusLine(line, operate, color, NULL, 0u);
            }
        }

        UICharRefresh(&referee_recv_info->referee_id, UI_DeviceStatus[line]);
    }
}

void MyUIInit()
{
    if (!referee_recv_info->init_flag)
        vTaskDelete(NULL); // 如果没有初始化裁判系统则直接删除ui任务

    if (ui_init_done && Interactive_data->ui_mode == 0 && UI_Init_Refrash == 0)
        return;

    while (referee_recv_info->GameRobotState.robot_id == 0)
        osDelay(100); // 若还未收到裁判系统数据,等待一段时间后再检查

    DeterminRobotID();                                            // 确定ui要发送到的目标客户端
    UIDelete(&referee_recv_info->referee_id, UI_Data_Del_ALL, 0); // 清空UI

    // 绘制发射基准线
    UILineDraw(&UI_shoot_line[0], "sl0", UI_Graph_ADD, 7, UI_Color_White, 2, 945, 473, 945, 507); // 横向基准线
    UILineDraw(&UI_shoot_line[1], "sl1", UI_Graph_ADD, 7, UI_Color_White, 2, 929, 490, 961, 490); // 纵向基准线
    UILineDraw(&UI_shoot_line[2], "sl2", UI_Graph_ADD, 7, UI_Color_Yellow, 2,
               YELLOW_CROSSHAIR_CENTER_X,
               YELLOW_CROSSHAIR_CENTER_Y - YELLOW_CROSSHAIR_HALF_HEIGHT,
               YELLOW_CROSSHAIR_CENTER_X,
               YELLOW_CROSSHAIR_CENTER_Y + YELLOW_CROSSHAIR_HALF_HEIGHT);
    UILineDraw(&UI_shoot_line[3], "sl3", UI_Graph_ADD, 7, UI_Color_Yellow, 2,
               YELLOW_CROSSHAIR_CENTER_X - YELLOW_CROSSHAIR_HALF_WIDTH,
               YELLOW_CROSSHAIR_CENTER_Y,
               YELLOW_CROSSHAIR_CENTER_X + YELLOW_CROSSHAIR_HALF_WIDTH,
               YELLOW_CROSSHAIR_CENTER_Y);
    UILineDraw(&UI_shoot_line[4], "sl4", UI_Graph_ADD, RED_CROSSHAIR_LAYER, RED_CROSSHAIR_COLOR, RED_CROSSHAIR_WIDTH,
               RED_CROSSHAIR_CENTER_X,
               RED_CROSSHAIR_CENTER_Y - RED_CROSSHAIR_HALF_HEIGHT,
               RED_CROSSHAIR_CENTER_X,
               RED_CROSSHAIR_CENTER_Y + RED_CROSSHAIR_HALF_HEIGHT);
    UILineDraw(&UI_shoot_line[5], "sl5", UI_Graph_ADD, RED_CROSSHAIR_LAYER, RED_CROSSHAIR_COLOR, RED_CROSSHAIR_WIDTH,
               RED_CROSSHAIR_CENTER_X - RED_CROSSHAIR_HALF_WIDTH,
               RED_CROSSHAIR_CENTER_Y,
               RED_CROSSHAIR_CENTER_X + RED_CROSSHAIR_HALF_WIDTH,
               RED_CROSSHAIR_CENTER_Y);

    // 绘制视觉标识框
    UIRectangleDraw(&UI_Vision[0], "sd3", UI_Graph_ADD, 9, UI_Color_Pink, 2, 570, 220, 1353, 851);

    // 将7个图形打包成一帧发送，减少带宽占用并防止丢包
    UIGraphRefresh(&referee_recv_info->referee_id, 7, 
                   UI_shoot_line[0], UI_shoot_line[1], 
                   UI_shoot_line[2], UI_shoot_line[3], 
                   UI_shoot_line[4], UI_shoot_line[5],
                   UI_Vision[0]);

    UICharDraw(&UI_Vision_Mode[0], "sd4", UI_Graph_ADD, 9, UI_Color_Pink, 30, 2, 580, 830, "OFFINE");
    UICharRefresh(&referee_recv_info->referee_id, UI_Vision_Mode[0]);

    // 能量条框
    UIRectangleDraw(&UI_Energy[0], "ss6", UI_Graph_ADD, 7, UI_Color_Green, 2, 670, 120, 1428, 150);
    UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_Energy[0]);
    // 能量条初始状态
    UILineDraw(&UI_Energy[2], "sd6", UI_Graph_ADD, 8, UI_Color_Pink, 30, 670, 135, 670, 135);
    UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_Energy[2]);

    // // 枪口热量显示，静态
    // UICharDraw(&UI_State_sta[6], "ss6", UI_Graph_ADD, 9, UI_Color_Green, 15, 2, 620, 70, "Heat:");
    // UICharRefresh(&referee_recv_info->referee_id, UI_State_sta[6]);
    // // 热量条框
    // UIRectangleDraw(&UI_heat[0], "sh0", UI_Graph_ADD, 9, UI_Color_Green, 2, 720, 50, 1128, 90);
    // UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_heat[0]);
    // // 热量条初始状态
    // UILineDraw(&UI_heat[1], "sh1", UI_Graph_ADD, 9, UI_Color_Cyan, 0, 720, 70, 720, 70);
    // UIGraphRefresh(&referee_recv_info->referee_id, 2, UI_heat[1], UI_heat[2]);

    // 机器人指示灯提示文字
    UICharDraw(&UI_RobotState_static[0], "rs0", UI_Graph_ADD, 8, UI_Color_Cyan, 30, 2, 55, 854, "  CAP");
    UICharDraw(&UI_RobotState_static[1], "rs1", UI_Graph_ADD, 8, UI_Color_Cyan, 30, 2, 55, 780, "ROBOT");
    UICharDraw(&UI_RobotState_static[2], "rs2", UI_Graph_ADD, 8, UI_Color_Cyan, 30, 2, 55, 710, " FRIC");
    UICharDraw(&UI_RobotState_static[3], "rs3", UI_Graph_ADD, 8, UI_Color_Cyan, 30, 2, 55, 640, " LOAD");
    UICharDraw(&UI_RobotState_static[4], "rs4", UI_Graph_ADD, 8, UI_Color_Cyan, 30, 2, 25, 570, "DAEMON");
    UICharRefresh(&referee_recv_info->referee_id, UI_RobotState_static[0]);
    UICharRefresh(&referee_recv_info->referee_id, UI_RobotState_static[1]);
    UICharRefresh(&referee_recv_info->referee_id, UI_RobotState_static[2]);
    UICharRefresh(&referee_recv_info->referee_id, UI_RobotState_static[3]);
    UICharRefresh(&referee_recv_info->referee_id, UI_RobotState_static[4]);

    // 机器人指示灯
    UICircleDraw(&UI_RobotState_pilot_lamp[0], "rl0", UI_Graph_ADD, 8, UI_Color_Pink, 20, 278, 828, 16); // 超级电容
    UICircleDraw(&UI_RobotState_pilot_lamp[1], "rl1", UI_Graph_ADD, 8, UI_Color_Pink, 20, 278, 754, 16); // 机器人状态
    UICircleDraw(&UI_RobotState_pilot_lamp[2], "rl2", UI_Graph_ADD, 8, UI_Color_Pink, 20, 278, 684, 16); // 摩擦轮
    UICircleDraw(&UI_RobotState_pilot_lamp[3], "rl3", UI_Graph_ADD, 8, UI_Color_Pink, 20, 278, 614, 16); // 发射状态
    UICircleDraw(&UI_RobotState_pilot_lamp[4], "rl4", UI_Graph_ADD, 8, UI_Color_Pink, 20, 278, 544, 16); // 守护进程
    UIGraphRefresh(&referee_recv_info->referee_id, 5, UI_RobotState_pilot_lamp[0], UI_RobotState_pilot_lamp[1],
                   UI_RobotState_pilot_lamp[2], UI_RobotState_pilot_lamp[3], UI_RobotState_pilot_lamp[4]);

    DrawDeviceStatus(MotorOnlineStatusToOfflineFlags(Interactive_data->motor_online_status), UI_Graph_ADD);

    // 模式选择静态显示
    UICharDraw(&UI_ModeSelector_static[0], "ms0", UI_Graph_ADD, 8, UI_Color_Cyan, 30, 2, 1477, 847, "Chas  N  F  R");
    UICharDraw(&UI_ModeSelector_static[1], "ms1", UI_Graph_ADD, 8, UI_Color_Cyan, 30, 2, 1477, 750, "Shoot L  H");
    UICharRefresh(&referee_recv_info->referee_id, UI_ModeSelector_static[0]);
    UICharRefresh(&referee_recv_info->referee_id, UI_ModeSelector_static[1]);

    UICircleDraw(&UI_ModeSelector_dynamic[0], "md0", UI_Graph_ADD, 8, UI_Color_White, 15, 1753, 775, 9); // 底盘模式指示
    UICircleDraw(&UI_ModeSelector_dynamic[1], "md1", UI_Graph_ADD, 8, UI_Color_White, 15, 1668, 670, 9); // 发射速度指示
    UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_ModeSelector_dynamic[0]);
    UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_ModeSelector_dynamic[1]);

    // 偏移角度显示
    UIArcDraw(&UI_OffsetAngle_ARC[0], "oa0", UI_Graph_ADD, 8, UI_Color_Cyan, 20, 340, 10, 960, 540, 100, 100);
    UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_OffsetAngle_ARC[0]);

    // 摩擦轮转速显示
    UIIntDraw(&UI_FricSpeed[0], "fs0", UI_Graph_ADD, 8, UI_Color_Cyan, 20, 2, 590, 260, (int32_t)Interactive_data->friction_speed_target);
    UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_FricSpeed[0]);

    // 目标ID显示
    UIIntDraw(&UI_TargetID[0], "ti0", UI_Graph_ADD, 8, UI_Color_Cyan, 30, 2, 1320, 820, (int32_t)Interactive_data->target_id);
    UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_TargetID[0]);

    // Set flags to trigger initial update
    Interactive_data->Referee_Interactive_Flag.chassis_flag = 1;
    Interactive_data->Referee_Interactive_Flag.friction_flag = 1;
    Interactive_data->Referee_Interactive_Flag.vision_status_flag = 1;
    Interactive_data->Referee_Interactive_Flag.loader_flag = 1;
    Interactive_data->Referee_Interactive_Flag.Power_flag = 1;
    Interactive_data->Referee_Interactive_Flag.shoot_heat_flag = 1;
    Interactive_data->Referee_Interactive_Flag.shoot_rate_flag = 1;
    Interactive_data->Referee_Interactive_Flag.offset_angle_flag = 1;
    Interactive_data->Referee_Interactive_Flag.robot_state_flag = 1;
    Interactive_data->Referee_Interactive_Flag.target_id_flag = 1;
    Interactive_data->Referee_Interactive_Flag.motor_status_flag = 1;

    UI_Init_Refrash = 0;
    ui_init_done = 1u;
}

static void MyUIRefresh(referee_info_t *referee_recv_info, Referee_Interactive_info_t *_Interactive_data)
{
    UIChangeCheck(_Interactive_data);
    // chassis
    if (_Interactive_data->Referee_Interactive_Flag.chassis_flag == 1)
    {
        switch (_Interactive_data->chassis_mode)
        {
        case CHASSIS_NO_FOLLOW:
            UICircleDraw(&UI_ModeSelector_dynamic[0], "md0", UI_Graph_Change, 8, UI_Color_White, 15, 1668, 775, 9); // 底盘模式指示
            break;
        case CHASSIS_FOLLOW_GIMBAL_YAW:
            UICircleDraw(&UI_ModeSelector_dynamic[0], "md0", UI_Graph_Change, 8, UI_Color_White, 15, 1753, 775, 9); // 底盘模式指示
            break;
        case CHASSIS_ROTATE:
            UICircleDraw(&UI_ModeSelector_dynamic[0], "md0", UI_Graph_Change, 8, UI_Color_White, 15, 1838, 775, 9); // 底盘模式指示
            break;
        }
        UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_ModeSelector_dynamic[0]);
        _Interactive_data->Referee_Interactive_Flag.chassis_flag = 0;
    }


    // friction
    if (_Interactive_data->Referee_Interactive_Flag.friction_flag == 1)
    {
        switch (_Interactive_data->friction_mode)
        {
        case FRICTION_OFF:
            UICircleDraw(&UI_RobotState_pilot_lamp[2], "rl2", UI_Graph_Change, 8, UI_Color_Pink, 20, 278, 684, 16); // 摩擦轮
            break;
        case FRICTION_ON:
            UICircleDraw(&UI_RobotState_pilot_lamp[2], "rl2", UI_Graph_Change, 8, UI_Color_Green, 20, 278, 684, 16); // 摩擦轮
            break;
        }
        UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_RobotState_pilot_lamp[2]);
        _Interactive_data->Referee_Interactive_Flag.friction_flag = 0;
    }

    // vision
    if (_Interactive_data->Referee_Interactive_Flag.vision_status_flag == 1)
    {
        uint32_t vision_color = UI_Color_White;
        switch (_Interactive_data->vision_status)
        {
        case AUTO_AIM_NOT_FOUND:
            vision_color = UI_Color_White;
            UICharDraw(&UI_Vision_Mode[0], "sd4", UI_Graph_Change, 9, vision_color, 30, 2, 580, 830, "LOST  ");
            break;
        case AUTO_AIM_LOCKED_NO_TRACK:
            vision_color = UI_Color_Cyan;
            UICharDraw(&UI_Vision_Mode[0], "sd4", UI_Graph_Change, 9, vision_color, 30, 2, 580, 830, "LOCKED");
            break;
        case AUTO_AIM_LOCKED_TRACKING:
            vision_color = UI_Color_Green;
            UICharDraw(&UI_Vision_Mode[0], "sd4", UI_Graph_Change, 9, vision_color, 30, 2, 580, 830, "TRACK ");
            break;
        case AUTO_AIM_OFFLINE:
            vision_color = UI_Color_Pink;
            UICharDraw(&UI_Vision_Mode[0], "sd4", UI_Graph_Change, 9, vision_color, 30, 2, 580, 830, "OFFINE");
            break;
        }
        UIRectangleDraw(&UI_Vision[0], "sd3", UI_Graph_Change, 9, vision_color, 2, 570, 220, 1353, 851);
        UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_Vision[0]);
        UICharRefresh(&referee_recv_info->referee_id, UI_Vision_Mode[0]);
        _Interactive_data->Referee_Interactive_Flag.vision_status_flag = 0;
    }
    // attack
    if (_Interactive_data->Referee_Interactive_Flag.shoot_rate_flag == 1)
    {
        switch (_Interactive_data->shoot_rate_mode)
        {
        case SHOOT_RATE_LOW:
            UICircleDraw(&UI_ModeSelector_dynamic[1], "md1", UI_Graph_Change, 8, UI_Color_White, 15, 1668, 670, 9); // 发射速度指示
            break;
        case SHOOT_RATE_HIGH:
            UICircleDraw(&UI_ModeSelector_dynamic[1], "md1", UI_Graph_Change, 8, UI_Color_White, 15, 1753, 670, 9); // 发射速度指示
            break;
        }
        UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_ModeSelector_dynamic[1]);
        _Interactive_data->Referee_Interactive_Flag.shoot_rate_flag = 0;
    }

    // power
    if (_Interactive_data->Referee_Interactive_Flag.Power_flag == 1)
    {
        UI_Graph_Color_e energy_color = UI_Color_Green;
        uint32_t energy_end = 670u + (uint32_t)((float)_Interactive_data->Chassis_Power_Data.supercap_energy_percent * 7.58f);
        if (energy_end > 1428u)
            energy_end = 1428u;

        if(_Interactive_data->Chassis_Power_Data.super_cap_state == UVP_CAP_PROTECTION)
        {
            energy_color = UI_Color_White;
            UICircleDraw(&UI_RobotState_pilot_lamp[0], "rl0", UI_Graph_Change, 8, UI_Color_White, 20, 278, 828, 16); // 超级电容
        }
        else if(_Interactive_data->Chassis_Power_Data.super_cap_ready == UNREADY)
        {
            energy_color = UI_Color_Pink;
            UICircleDraw(&UI_RobotState_pilot_lamp[0], "rl0", UI_Graph_Change, 8, UI_Color_Pink, 20, 278, 828, 16); // 超级电容
        }
        else
        {
            UICircleDraw(&UI_RobotState_pilot_lamp[0], "rl0", UI_Graph_Change, 8, UI_Color_Green, 20, 278, 828, 16); // 超级电容
        }
        UILineDraw(&UI_Energy[2], "sd6", UI_Graph_Change, 8, energy_color, 30, 670, 135, energy_end, 135);
        UIGraphRefresh(&referee_recv_info->referee_id, 2, UI_Energy[2], UI_RobotState_pilot_lamp[0]);
        _Interactive_data->Referee_Interactive_Flag.Power_flag = 0;
    }

    // load
    if (_Interactive_data->Referee_Interactive_Flag.loader_flag == 1)
    {
        if(_Interactive_data->loader_mode == LOAD_REVERSE)
        {
            UICircleDraw(&UI_RobotState_pilot_lamp[3], "rl3", UI_Graph_Change, 8, UI_Color_Purplish_red, 20, 278, 614, 16); // 发射状态
        }
        else if(_Interactive_data->loader_mode == LOAD_STOP)
        {
            UICircleDraw(&UI_RobotState_pilot_lamp[3], "rl3", UI_Graph_Change, 8, UI_Color_Pink, 20, 278, 614, 16); // 发射状态
        }
        else
        {
            UICircleDraw(&UI_RobotState_pilot_lamp[3], "rl3", UI_Graph_Change, 8, UI_Color_Green, 20, 278, 614, 16); // 发射状态
        }
        UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_RobotState_pilot_lamp[3]);
        _Interactive_data->Referee_Interactive_Flag.loader_flag = 0;
    }
    //robot state
    if (_Interactive_data->Referee_Interactive_Flag.robot_state_flag == 1)
    {
        if(_Interactive_data->robot_state == 1)
        {
            UICircleDraw(&UI_RobotState_pilot_lamp[1], "rl1", UI_Graph_Change, 8, UI_Color_Green, 20, 278, 754, 16); // 机器人状态
        }
        else
        {
            UICircleDraw(&UI_RobotState_pilot_lamp[1], "rl1", UI_Graph_Change, 8, UI_Color_Pink, 20, 278, 754, 16); // 机器人状态
        }
        UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_RobotState_pilot_lamp[1]);
        _Interactive_data->Referee_Interactive_Flag.robot_state_flag = 0;
    }

    if (_Interactive_data->Referee_Interactive_Flag.motor_status_flag == 1)
    {
        uint32_t motor_offline_flags = MotorOnlineStatusToOfflineFlags(_Interactive_data->motor_online_status);
        uint32_t daemon_color = (motor_offline_flags == 0u) ? UI_Color_Green : UI_Color_Pink;

        DrawDeviceStatus(motor_offline_flags, UI_Graph_Change);
        UICircleDraw(&UI_RobotState_pilot_lamp[4], "rl4", UI_Graph_Change, 8, daemon_color, 20, 278, 544, 16);

        UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_RobotState_pilot_lamp[4]);
        _Interactive_data->Referee_Interactive_Flag.motor_status_flag = 0;
    }

    // offset angle
    if (_Interactive_data->Referee_Interactive_Flag.offset_angle_flag == 1)
    {
        int center_angle = (int)(-_Interactive_data->offset_angle);
        center_angle = center_angle % 360;
        if (center_angle < 0) center_angle += 360;

        int start_angle = (center_angle + 20) % 360;
        int end_angle = (center_angle - 20);
        if (end_angle < 0) end_angle += 360;

        UI_Graph_Color_e arc_color = _Interactive_data->cap_enable_flag ? UI_Color_Cyan : UI_Color_Pink;
        UIArcDraw(&UI_OffsetAngle_ARC[0], "oa0", UI_Graph_Change, 8, arc_color, start_angle, end_angle, 10, 960, 540, 100, 100);
        UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_OffsetAngle_ARC[0]);
        _Interactive_data->Referee_Interactive_Flag.offset_angle_flag = 0;
    }

    // friction speed target
    if (_Interactive_data->Referee_Interactive_Flag.friction_speed_flag == 1)
    {
        UIIntDraw(&UI_FricSpeed[0], "fs0", UI_Graph_Change, 8, UI_Color_Cyan, 20, 2, 590, 260, (int32_t)_Interactive_data->friction_speed_target);
        UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_FricSpeed[0]);
        _Interactive_data->Referee_Interactive_Flag.friction_speed_flag = 0;
    }

    // target id
    if (_Interactive_data->Referee_Interactive_Flag.target_id_flag == 1)
    {
        uint32_t vision_color = UI_Color_White;
        switch (_Interactive_data->vision_status)
        {
        case AUTO_AIM_NOT_FOUND: vision_color = UI_Color_White; break;
        case AUTO_AIM_LOCKED_NO_TRACK: vision_color = UI_Color_Cyan; break;
        case AUTO_AIM_LOCKED_TRACKING: vision_color = UI_Color_Green; break;
        case AUTO_AIM_OFFLINE: vision_color = UI_Color_Pink; break;
        }
        UIIntDraw(&UI_TargetID[0], "ti0", UI_Graph_Change, 8, vision_color, 30, 2, 1320, 820, (int32_t)_Interactive_data->target_id);
        UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_TargetID[0]);
        _Interactive_data->Referee_Interactive_Flag.target_id_flag = 0;
    }

    // // Heat_control
    // if (_Interactive_data->Referee_Interactive_Flag.shoot_heat_flag == 1)
    // {
    //     UILineDraw(&UI_heat[1], "sh1", UI_Graph_Change, 9, UI_Color_Pink, 30, 720, 70, 720 + (int)(408 * 1.0 / _Interactive_data->shoot_heat_limit * Interactive_data->shoot_heat), 70);
    //     UIGraphRefresh(&referee_recv_info->referee_id, 2, UI_heat[1], UI_heat[2]);
    //     _Interactive_data->Referee_Interactive_Flag.shoot_heat_flag = 0;
    // }
}

/**
 * @brief  模式切换检测,模式发生切换时，对flag置位
 * @param  Referee_Interactive_info_t *_Interactive_data
 * @retval none
 * @attention
 */
static void UIChangeCheck(Referee_Interactive_info_t *_Interactive_data)
{
    if (_Interactive_data->chassis_mode != _Interactive_data->chassis_last_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.chassis_flag = 1;
        _Interactive_data->chassis_last_mode = _Interactive_data->chassis_mode;
    }

    if (_Interactive_data->friction_mode != _Interactive_data->friction_last_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.friction_flag = 1;
        _Interactive_data->friction_last_mode = _Interactive_data->friction_mode;
    }

    if (_Interactive_data->Chassis_Power_Data.supercap_energy_percent != _Interactive_data->Chassis_last_Power_Data.supercap_energy_percent ||
        _Interactive_data->Chassis_Power_Data.super_cap_state != _Interactive_data->Chassis_last_Power_Data.super_cap_state ||
        _Interactive_data->Chassis_Power_Data.super_cap_ready != _Interactive_data->Chassis_last_Power_Data.super_cap_ready)
    {
        _Interactive_data->Referee_Interactive_Flag.Power_flag = 1;
        _Interactive_data->Chassis_last_Power_Data = _Interactive_data->Chassis_Power_Data;
    }

    if(_Interactive_data->vision_status != _Interactive_data->vision_last_status)
    {
        _Interactive_data->Referee_Interactive_Flag.vision_status_flag = 1;
        _Interactive_data->Referee_Interactive_Flag.target_id_flag = 1; // 状态改变时也刷新ID颜色
        _Interactive_data->vision_last_status = _Interactive_data->vision_status;
    }
    if (_Interactive_data->loader_mode != _Interactive_data->loader_last_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.loader_flag = 1;
        _Interactive_data->loader_last_mode = _Interactive_data->loader_mode;
    }
    if (_Interactive_data->shoot_rate_mode != _Interactive_data->shoot_last_rate_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.shoot_rate_flag = 1;
        _Interactive_data->shoot_last_rate_mode = _Interactive_data->shoot_rate_mode;
    }

    if (_Interactive_data->shoot_heat != _Interactive_data->last_shoot_heat)
    {
        _Interactive_data->last_shoot_heat = _Interactive_data->shoot_heat;
        _Interactive_data->Referee_Interactive_Flag.shoot_heat_flag = 1;
    }
    if (fabsf(_Interactive_data->offset_angle - _Interactive_data->last_offset_angle) > 0.1f ||
        _Interactive_data->cap_enable_flag != _Interactive_data->last_cap_enable_flag)
    {
        _Interactive_data->last_offset_angle = _Interactive_data->offset_angle;
        _Interactive_data->last_cap_enable_flag = _Interactive_data->cap_enable_flag;
        _Interactive_data->Referee_Interactive_Flag.offset_angle_flag = 1;
    }
    if (_Interactive_data->robot_state != _Interactive_data->last_robot_state)
    {
        _Interactive_data->last_robot_state = _Interactive_data->robot_state;
        _Interactive_data->Referee_Interactive_Flag.robot_state_flag = 1;
    }
    if (fabsf(_Interactive_data->friction_speed_target - _Interactive_data->last_friction_speed_target) > 0.1f)
    {
        _Interactive_data->last_friction_speed_target = _Interactive_data->friction_speed_target;
        _Interactive_data->Referee_Interactive_Flag.friction_speed_flag = 1;
    }
    if (_Interactive_data->target_id != _Interactive_data->last_target_id)
    {
        _Interactive_data->last_target_id = _Interactive_data->target_id;
        _Interactive_data->Referee_Interactive_Flag.target_id_flag = 1;
    }
    if (_Interactive_data->motor_online_status != _Interactive_data->last_motor_online_status)
    {
        ui_device_status_scroll_start = 0u;
        ui_device_status_scroll_ticks = 0u;
        _Interactive_data->last_motor_online_status = _Interactive_data->motor_online_status;
        _Interactive_data->Referee_Interactive_Flag.motor_status_flag = 1;
    }

    const uint32_t motor_offline_flags =
        MotorOnlineStatusToOfflineFlags(_Interactive_data->motor_online_status);
    const uint8_t offline_count = UIDeviceStatusOfflineCount(motor_offline_flags);
    if (offline_count > DEVICE_STATUS_MAX_LINES)
    {
        if (++ui_device_status_scroll_ticks >= DEVICE_STATUS_SCROLL_PERIOD_TICKS)
        {
            ui_device_status_scroll_ticks = 0u;
            ui_device_status_scroll_start = (uint8_t)(ui_device_status_scroll_start + 1u);
            if (ui_device_status_scroll_start >= offline_count)
            {
                ui_device_status_scroll_start = 0u;
            }
            _Interactive_data->Referee_Interactive_Flag.motor_status_flag = 1;
        }
    }
    else
    {
        ui_device_status_scroll_start = 0u;
        ui_device_status_scroll_ticks = 0u;
    }
}
