/**
 * @file tuchuan_link.c
 * @author kidneygood (you@domain.com)
 * @author Zoe
 * @brief 图传链路和图传遥控器模块
 * @version 0.1
 * @date 2025-12-07
 *
 * @copyright Copyright (c) 2022
 * @copyright Copyright (c) JNU SHARK 2026
 *
 */
#include "tuchuan_link.h"
#include "string.h"
#include "crc_ref.h"
#include "daemon.h"
#include "bsp_log.h"
#include "stdlib.h"

#define TUCHUAN_RX_BUFFER_SIZE 255u
#define TURC_FRAME_SIZE 21u
#define TURC_HEADER_1 0xA9u
#define TURC_HEADER_2 0x53u
#define POSITION_TO_DEGREE(x) (((float)(x)) / 100.0f)

typedef struct
{
    USARTInstance *usart;
    DaemonInstance *link_daemon;
    DaemonInstance *remote_daemon;
    TuChuan_Data_t link_data;
    customcontroller_real_data_t controller_data;
    TURC_ctrl_t remote_ctrl[2];
    uint8_t enabled_features;
} TuChuanRuntime_t;

static TuChuanRuntime_t tuchuan_runtime;

static uint8_t TuChuanFeatureEnabled(TuChuanFeature_e feature);
static void TuChuanResetControllerState(void);
static uint8_t TuChuanEnsureTransport(UART_HandleTypeDef *usart_handle);
static void TuChuanEnsureLinkDaemon(void);
static void TuChuanEnsureRemoteDaemon(void);
static uint16_t TuChuanGetLinkFrameLength(const uint8_t *frame);
static uint16_t TuChuanGetCommandId(const uint8_t *frame);
static int16_t TuChuanReadLeI16(const uint8_t *data);
static void TuChuanHandleLinkFrame(const uint8_t *frame, uint16_t frame_len);
static void TuChuanParseLinkFrames(const uint8_t *buff, uint16_t available_len);
static void TuChuanParseRemoteFrames(const uint8_t *buff, uint16_t available_len);
static void TuChuanUpdateControllerData(void);
static void TuChuanUpdateMouseKeyData(void);
static void TuChuanRxCallback(USARTInstance *instance, uint16_t recv_len);
static void TuChuanLinkLostCallback(void *arg);
static uint16_t TuChuanGetBits(const uint8_t *sbus_buf, uint16_t start_bit, uint8_t bit_len);
static void TuChuanRectifyRemoteJoystick(void);
static void TuChuanDecodeRemoteFrame(const uint8_t *sbus_buf);
static void TuChuanRemoteLostCallback(void *arg);

/**
 * @brief 判断某个图传功能是否已经启用。
 * @param feature 要检查的功能位，例如 `TUCHUAN_FEATURE_LINK`。
 * @return uint8_t 1 表示已启用，0 表示未启用。
 */
static uint8_t TuChuanFeatureEnabled(TuChuanFeature_e feature)
{
    return (tuchuan_runtime.enabled_features & (uint8_t)feature) != 0u;
}

/**
 * @brief 将自定义控制器数据恢复到安全默认值。
 * @details 链路离线时至少需要把控制器状态拉成离线，避免上层继续使用旧的在线状态。
 */
static void TuChuanResetControllerState(void)
{
    const uint8_t init_flag = tuchuan_runtime.controller_data.init_flag;

    memset(&tuchuan_runtime.controller_data, 0, sizeof(tuchuan_runtime.controller_data));
    tuchuan_runtime.controller_data.init_flag = init_flag;
    tuchuan_runtime.controller_data.controller_state = CONTROLLER_OFFLINE;
}

/**
 * @brief 确保图传底层 UART 只被注册一次。
 * @param usart_handle 图传模块实际挂接的 UART 句柄。
 * @return uint8_t 1 表示可用，0 表示句柄为空。
 * @note 若重复调用且 UART 不同，会保留第一次注册的 UART，避免出现同一模块内部的“串口切换”阴影状态。
 */
static uint8_t TuChuanEnsureTransport(UART_HandleTypeDef *usart_handle)
{
    if (usart_handle == NULL)
    {
        LOGWARNING("[tuchuan] init with null uart handle");
        return 0u;
    }

    if (tuchuan_runtime.usart != NULL)
    {
        if (tuchuan_runtime.usart->usart_handle != usart_handle)
        {
            LOGWARNING("[tuchuan] uart already registered, keep first handle");
        }
        return 1u;
    }

    USART_Init_Config_s conf = {
        .module_callback = TuChuanRxCallback,
        .usart_handle = usart_handle,
        .recv_buff_size = TUCHUAN_RX_BUFFER_SIZE,
    };

    tuchuan_runtime.usart = USARTRegister(&conf);
    TuChuanResetControllerState();
    return 1u;
}

/**
 * @brief 为图传链路功能注册离线守护。
 * @details 图传链路负责 `0xA5` 协议帧；如果长时间没有收到链路数据，daemon 会把控制器状态拉回离线。
 */
static void TuChuanEnsureLinkDaemon(void)
{
    if (tuchuan_runtime.link_daemon != NULL)
    {
        return;
    }

    Daemon_Init_Config_s daemon_conf = {
        .callback = TuChuanLinkLostCallback,
        .owner_id = tuchuan_runtime.usart,
        .reload_count = 30,
    };
    tuchuan_runtime.link_daemon = DaemonRegister(&daemon_conf);
}

/**
 * @brief 为图传遥控器功能注册离线守护。
 * @details 遥控器使用独立的离线判断，避免和图传链路相互污染在线状态。
 */
static void TuChuanEnsureRemoteDaemon(void)
{
    if (tuchuan_runtime.remote_daemon != NULL)
    {
        return;
    }

    Daemon_Init_Config_s daemon_conf = {
        .reload_count = 10,
        .callback = TuChuanRemoteLostCallback,
        .owner_id = NULL,
    };
    tuchuan_runtime.remote_daemon = DaemonRegister(&daemon_conf);
}

/**
 * @brief 根据图传链路帧头计算整帧长度。
 * @param frame 指向链路帧起始地址，要求 `frame[0]` 已经是 `VT_SOF`。
 * @return uint16_t 整帧字节数，包含帧头、命令字、数据段和 CRC16。
 */
static uint16_t TuChuanGetLinkFrameLength(const uint8_t *frame)
{
    const uint16_t payload_len = (uint16_t)frame[DATA_LENGTH_Offset] |
                                 ((uint16_t)frame[DATA_LENGTH_Offset + 1] << 8);
    return payload_len + LEN_HEADER + LEN_CMDID + LEN_TAIL;
}

/**
 * @brief 从链路帧中提取命令字。
 * @param frame 指向完整链路帧的起始地址。
 * @return uint16_t 16 位命令字，例如 `0x0302`、`0x0304`。
 */
static uint16_t TuChuanGetCommandId(const uint8_t *frame)
{
    return (uint16_t)frame[CMD_ID_Offset] |
           ((uint16_t)frame[CMD_ID_Offset + 1] << 8);
}

/**
 * @brief 按小端格式读取 16 位有符号整数。
 * @param data 指向低字节在前的 2 字节数据。
 * @return int16_t 解码后的有符号整数。
 */
static int16_t TuChuanReadLeI16(const uint8_t *data)
{
    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

/**
 * @brief 处理一帧已经通过 CRC 校验的图传链路数据。
 * @param frame 指向完整链路帧的起始地址。
 * @param frame_len 当前帧总长度，单位字节，包含头/命令字/数据/CRC。
 * @details 该函数只负责把某个命令字对应的数据段拷贝到运行时缓存，并触发上层可直接使用的解析结果更新。
 */
static void TuChuanHandleLinkFrame(const uint8_t *frame, uint16_t frame_len)
{
    const uint16_t cmd_id = TuChuanGetCommandId(frame);
    const uint16_t payload_len = frame_len - LEN_HEADER - LEN_CMDID - LEN_TAIL;
    const uint8_t *payload = frame + DATA_Offset;

    memcpy(&tuchuan_runtime.link_data.FrameHeader, frame, LEN_HEADER);
    tuchuan_runtime.link_data.CmdID = cmd_id;

    switch (cmd_id)
    {
    case ID_CustomController_data:
        if (payload_len == LEN_CustomController)
        {
            memcpy(&tuchuan_runtime.link_data.ControllerData, payload, sizeof(customcontroller_data_t));
            TuChuanUpdateControllerData();
        }
        break;

    case ID_Mouse_Keyboard_Data:
        if (payload_len == LEN_Mouse_Keyboard)
        {
            memcpy(&tuchuan_runtime.link_data.MouseKeyData, payload, sizeof(mouse_keyboard_data_t));
            TuChuanUpdateMouseKeyData();
        }
        break;

    case ID_CustomController_FeedBack_Data:
        if (payload_len == LEN_CustomController_FeedBack)
        {
            memcpy(&tuchuan_runtime.link_data.ControllerFeedData, payload,
                   sizeof(customcontroller_feedback_data_t));
        }
        break;

    case ID_CustomClient_FeedBack_Data:
        if (payload_len == LEN_CustomClient_FeedBack_Data)
        {
            memcpy(&tuchuan_runtime.link_data.CustomClientFeedData, payload,
                   sizeof(customclient_feedback_data_t));
        }
        break;

    case ID_SetImageChannel:
        if (payload_len == LEN_SetImageChannel)
        {
            memcpy(&tuchuan_runtime.link_data.SetImageChannelData, payload, sizeof(SetImageChannel_t));
        }
        break;

    case ID_GetImageChannel:
        if (payload_len == LEN_GetImageChannel)
        {
            memcpy(&tuchuan_runtime.link_data.GetImageChannelData, payload, sizeof(GetImageChannel_t));
        }
        break;

    default:
        break;
    }
}

/**
 * @brief 解析 DMA 一次性收到的图传链路缓冲区。
 * @param buff DMA/IDLE 回调给到的接收缓冲区首地址。
 * @param available_len 本次接收到的总字节数。
 * @details 一个 DMA 缓冲里可能连续拼着多帧 `0xA5` 协议，因此这里按“帧头 -> CRC8 -> 长度 -> CRC16”的顺序迭代解析。
 */
static void TuChuanParseLinkFrames(const uint8_t *buff, uint16_t available_len)
{
    uint16_t offset = 0;

    while ((available_len - offset) >= LEN_HEADER)
    {
        const uint8_t *frame = buff + offset;
        const uint16_t remaining = available_len - offset;
        uint16_t frame_len;

        if (frame[SOF_Offset] != VT_SOF)
        {
            break;
        }

        if (Verify_CRC8_Check_Sum((uint8_t *)frame, LEN_HEADER) != TRUE)
        {
            break;
        }

        frame_len = TuChuanGetLinkFrameLength(frame);
        if (frame_len < (LEN_HEADER + LEN_CMDID + LEN_TAIL) || remaining < frame_len)
        {
            break;
        }

        if (Verify_CRC16_Check_Sum((uint8_t *)frame, frame_len) == TRUE)
        {
            TuChuanHandleLinkFrame(frame, frame_len);
        }

        offset += frame_len;
    }
}

/**
 * @brief 把 `0x0302` 原始控制器报文转换成上层直接使用的工程量。
 * @details 输入来自 `tuchuan_runtime.link_data.ControllerData`，输出写入 `controller_data`，
 *          其中各轴位置由协议整数换算为角度值。
 */
static void TuChuanUpdateControllerData(void)
{
    tuchuan_runtime.controller_data.controller_state =
        tuchuan_runtime.link_data.ControllerData.controller_state;
    tuchuan_runtime.controller_data.base_axis_degree =
        POSITION_TO_DEGREE(tuchuan_runtime.link_data.ControllerData.base_axis_position);
    tuchuan_runtime.controller_data.l_axis_degree =
        POSITION_TO_DEGREE(tuchuan_runtime.link_data.ControllerData.l_axis_position);
    tuchuan_runtime.controller_data.u_axis_degree =
        POSITION_TO_DEGREE(tuchuan_runtime.link_data.ControllerData.u_axis_position);
    tuchuan_runtime.controller_data.wrist_axis_yaw_degree =
        POSITION_TO_DEGREE(tuchuan_runtime.link_data.ControllerData.wrist_axis_yaw_position);
    tuchuan_runtime.controller_data.wrist_axis_roll_degree =
        POSITION_TO_DEGREE(tuchuan_runtime.link_data.ControllerData.wrist_axis_roll_position);
    tuchuan_runtime.controller_data.wrist_axis_pitch_degree =
        POSITION_TO_DEGREE(tuchuan_runtime.link_data.ControllerData.wrist_axis_pitch_position);
    tuchuan_runtime.controller_data.end_effector_degree =
        POSITION_TO_DEGREE(tuchuan_runtime.link_data.ControllerData.end_effector_position);
    tuchuan_runtime.controller_data.sucker_status =
        tuchuan_runtime.link_data.ControllerData.sucker_status;
    tuchuan_runtime.controller_data.release_mode =
        tuchuan_runtime.link_data.ControllerData.release_mode;
}

/**
 * @brief 把 `0x0304` 键鼠原始报文整理成统一的键鼠结构。
 * @details 输入来自链路原始数据区，输出写入 `MouseKeyParsed`，
 *          供上层直接读取鼠标速度、鼠标键和键盘位域。
 */
static void TuChuanUpdateMouseKeyData(void)
{
    tuchuan_runtime.link_data.MouseKeyParsed.mouse.x = tuchuan_runtime.link_data.MouseKeyData.mouse_x;
    tuchuan_runtime.link_data.MouseKeyParsed.mouse.y = tuchuan_runtime.link_data.MouseKeyData.mouse_y;
    tuchuan_runtime.link_data.MouseKeyParsed.mouse.z = tuchuan_runtime.link_data.MouseKeyData.mouse_z;
    tuchuan_runtime.link_data.MouseKeyParsed.mouse.press_l =
        tuchuan_runtime.link_data.MouseKeyData.left_button_down;
    tuchuan_runtime.link_data.MouseKeyParsed.mouse.press_r =
        tuchuan_runtime.link_data.MouseKeyData.right_button_down;
    tuchuan_runtime.link_data.MouseKeyParsed.key.keys =
        tuchuan_runtime.link_data.MouseKeyData.keyboard_value;
}

/**
 * @brief 解析 DMA 一次性收到的图传遥控器缓冲区。
 * @param buff DMA/IDLE 回调给到的接收缓冲区首地址。
 * @param available_len 本次接收到的总字节数。
 * @details 遥控器协议固定为 21 字节一帧，因此这里按固定步长迭代，
 *          解决一次回调中连续收到多帧遥控器数据时只解析首帧的问题。
 */
static void TuChuanParseRemoteFrames(const uint8_t *buff, uint16_t available_len)
{
    uint16_t offset = 0;

    while ((available_len - offset) >= TURC_FRAME_SIZE)
    {
        const uint8_t *frame = buff + offset;

        if (frame[0] != TURC_HEADER_1 || frame[1] != TURC_HEADER_2)
        {
            break;
        }

        TuChuanDecodeRemoteFrame(frame);
        offset += TURC_FRAME_SIZE;
    }
}

/**
 * @brief 图传 UART 的统一接收回调。
 * @details 同一个串口上可能收到两类数据：
 *          1. `0xA5` 开头的图传链路协议，承载自定义控制器和键鼠信息；
 *          2. `0xA9 0x53` 开头的图传遥控器协议，承载摇杆、鼠标和键盘信息。
 *          该回调只做协议分流，并把数据交给对应解析器。
 */
static void TuChuanRxCallback(USARTInstance *instance, uint16_t recv_len)
{
    const uint8_t *buff;

    buff = instance->recv_buff;
    if (recv_len == 0u)
    {
        return;
    }

    if (TuChuanFeatureEnabled(TUCHUAN_FEATURE_REMOTE) &&
        recv_len >= TURC_FRAME_SIZE &&
        buff[0] == TURC_HEADER_1 &&
        buff[1] == TURC_HEADER_2)
    {
        DaemonReload(tuchuan_runtime.remote_daemon);
        TuChuanParseRemoteFrames(buff, recv_len);
        return;
    }

    if (TuChuanFeatureEnabled(TUCHUAN_FEATURE_LINK) && buff[SOF_Offset] == VT_SOF)
    {
        DaemonReload(tuchuan_runtime.link_daemon);
        TuChuanParseLinkFrames(buff, recv_len);
    }
}

/**
 * @brief 图传链路离线回调。
 * @param arg daemon 传回的 owner_id，这里不需要使用。
 * @details 链路离线时重新启动 UART 接收，并把控制器状态拉回离线。
 */
static void TuChuanLinkLostCallback(void *arg)
{
    (void)arg;

    TuChuanResetControllerState();
    if (tuchuan_runtime.usart != NULL)
    {
        USARTServiceInit(tuchuan_runtime.usart);
    }
    LOGWARNING("[tuchuan] link lost");
}

/**
 * @brief 从图传遥控器的位打包数据区中读取一个字段。
 * @param sbus_buf 遥控器整帧数据，包含 2 字节帧头。
 * @param start_bit 字段起始 bit，相对于第 3 个字节开始的打包区。
 * @param bit_len 字段长度，单位 bit。
 * @return uint16_t 解包后的字段值。
 */
static uint16_t TuChuanGetBits(const uint8_t *sbus_buf, uint16_t start_bit, uint8_t bit_len)
{
    uint16_t value = 0;

    for (uint8_t i = 0; i < bit_len; ++i)
    {
        const uint16_t bit_index = start_bit + i;
        const uint8_t byte = sbus_buf[2 + (bit_index >> 3)];
        const uint8_t bit = (byte >> (bit_index & 0x07)) & 0x01u;
        value |= (uint16_t)(bit << i);
    }
    return value;
}

/**
 * @brief 对图传遥控器摇杆和拨轮做限幅与死区处理。
 * @details 该函数直接修改 `remote_ctrl[TEMP]` 中的最新一帧数据，
 *          目的是屏蔽异常大值和小幅漂移。
 */
static void TuChuanRectifyRemoteJoystick(void)
{
    for (uint8_t i = 0; i < 5; ++i)
    {
        int16_t *val = &tuchuan_runtime.remote_ctrl[TEMP].rc.rocker_r_ + i;

        if (*val > 660)
        {
            *val = 660;
        }
        else if (*val < -660)
        {
            *val = -660;
        }

        if (abs(*val) < 20)
        {
            *val = 0;
        }
    }
}

/**
 * @brief 解析一帧图传遥控器数据。
 * @param sbus_buf 指向完整的 21 字节遥控器帧。
 * @details 输出内容写入 `remote_ctrl[TEMP]`，包括：
 *          1. 五个模拟量通道：左右摇杆和侧拨轮；
 *          2. CNS/扳机/左右侧键等开关量；
 *          3. 鼠标三轴和三个鼠标按键；
 *          4. 键盘当前按下位和边沿计数。
 *          解析完成后会覆盖 `remote_ctrl[LAST]`，供上层使用 `TEMP/LAST` 做状态比较。
 */
static void TuChuanDecodeRemoteFrame(const uint8_t *sbus_buf)
{
    TURC_ctrl_t *const current = &tuchuan_runtime.remote_ctrl[TEMP];
    TURC_ctrl_t *const last = &tuchuan_runtime.remote_ctrl[LAST];

    current->rc.rocker_r_ = (int16_t)TuChuanGetBits(sbus_buf, 0, 11) - RC_CH_VALUE_OFFSET;
    current->rc.rocker_r1 = (int16_t)TuChuanGetBits(sbus_buf, 11, 11) - RC_CH_VALUE_OFFSET;
    current->rc.rocker_l1 = (int16_t)TuChuanGetBits(sbus_buf, 22, 11) - RC_CH_VALUE_OFFSET;
    current->rc.rocker_l_ = (int16_t)TuChuanGetBits(sbus_buf, 33, 11) - RC_CH_VALUE_OFFSET;
    current->rc.switch_CNS = (uint8_t)TuChuanGetBits(sbus_buf, 44, 2);
    current->rc.key_stop = (uint8_t)TuChuanGetBits(sbus_buf, 46, 1);
    current->rc.key_left = (uint8_t)TuChuanGetBits(sbus_buf, 47, 1);
    current->rc.key_right = (uint8_t)TuChuanGetBits(sbus_buf, 48, 1);
    current->rc.dial = (int16_t)TuChuanGetBits(sbus_buf, 49, 11) - RC_CH_VALUE_OFFSET;
    current->rc.key_trigger = (uint8_t)TuChuanGetBits(sbus_buf, 60, 1);

    TuChuanRectifyRemoteJoystick();

    current->mouse.x = TuChuanReadLeI16(&sbus_buf[10]);
    current->mouse.y = TuChuanReadLeI16(&sbus_buf[12]);
    current->mouse.z = TuChuanReadLeI16(&sbus_buf[14]);
    current->mouse.press_l = sbus_buf[16] & 0x03u;
    current->mouse.press_r = (sbus_buf[16] >> 2) & 0x03u;
    current->mouse.press_m = (sbus_buf[16] >> 4) & 0x03u;

    current->key[KEY_PRESS].keys = (uint16_t)sbus_buf[17] | ((uint16_t)sbus_buf[18] << 8);
    if (current->key[KEY_PRESS].ctrl)
    {
        current->key[KEY_PRESS_WITH_CTRL] = current->key[KEY_PRESS];
    }
    else
    {
        memset(&current->key[KEY_PRESS_WITH_CTRL], 0, sizeof(TC_Key_t));
    }

    if (current->key[KEY_PRESS].shift)
    {
        current->key[KEY_PRESS_WITH_SHIFT] = current->key[KEY_PRESS];
    }
    else
    {
        memset(&current->key[KEY_PRESS_WITH_SHIFT], 0, sizeof(TC_Key_t));
    }

    {
        const uint16_t key_now = current->key[KEY_PRESS].keys;
        const uint16_t key_last = last->key[KEY_PRESS].keys;
        const uint16_t key_with_ctrl = current->key[KEY_PRESS_WITH_CTRL].keys;
        const uint16_t key_with_shift = current->key[KEY_PRESS_WITH_SHIFT].keys;
        const uint16_t key_last_with_ctrl = last->key[KEY_PRESS_WITH_CTRL].keys;
        const uint16_t key_last_with_shift = last->key[KEY_PRESS_WITH_SHIFT].keys;

        for (uint16_t i = 0, mask = 0x1u; i < 16; ++i, mask <<= 1)
        {
            if (i == Key_Shift || i == Key_Ctrl)
            {
                continue;
            }

            if ((key_now & mask) && !(key_last & mask) &&
                !(key_with_ctrl & mask) && !(key_with_shift & mask))
            {
                current->key_count[KEY_PRESS][i]++;
            }
            if ((key_with_ctrl & mask) && !(key_last_with_ctrl & mask))
            {
                current->key_count[KEY_PRESS_WITH_CTRL][i]++;
            }
            if ((key_with_shift & mask) && !(key_last_with_shift & mask))
            {
                current->key_count[KEY_PRESS_WITH_SHIFT][i]++;
            }
        }
    }

    memcpy(last, current, sizeof(TURC_ctrl_t));
}

/**
 * @brief 图传遥控器离线回调。
 * @param arg daemon 传回的 owner_id，这里不需要使用。
 * @details 遥控器离线时清空最新/上一帧缓存，避免上层继续使用旧输入。
 */
static void TuChuanRemoteLostCallback(void *arg)
{
    (void)arg;

    memset(tuchuan_runtime.remote_ctrl, 0, sizeof(tuchuan_runtime.remote_ctrl));
    LOGWARNING("[tuchuan] remote control lost");
}

uint8_t TuChuanInit(UART_HandleTypeDef *usart_handle, uint8_t enabled_features)
{
    if (enabled_features == TUCHUAN_FEATURE_NONE)
    {
        LOGWARNING("[tuchuan] init with empty feature mask");
        return 0u;
    }

    if (!TuChuanEnsureTransport(usart_handle))
    {
        return 0u;
    }

    if ((enabled_features & TUCHUAN_FEATURE_LINK) != 0u)
    {
        TuChuanEnsureLinkDaemon();
        tuchuan_runtime.link_data.init_flag = 1u;
        tuchuan_runtime.controller_data.init_flag = 1u;
    }

    if ((enabled_features & TUCHUAN_FEATURE_REMOTE) != 0u)
    {
        TuChuanEnsureRemoteDaemon();
    }

    tuchuan_runtime.enabled_features |= enabled_features;
    return 1u;
}

customcontroller_real_data_t *TuChuanGetControllerData(void)
{
    return &tuchuan_runtime.controller_data;
}

TC_MouseKey_t *TuChuanGetMouseKeyData(void)
{
    return &tuchuan_runtime.link_data.MouseKeyParsed;
}

TURC_ctrl_t *TuChuanGetRemoteControlData(void)
{
    return tuchuan_runtime.remote_ctrl;
}

uint8_t TuChuanLinkIsOnline(void)
{
    if (TuChuanFeatureEnabled(TUCHUAN_FEATURE_LINK) && tuchuan_runtime.link_daemon != NULL)
    {
        return DaemonIsOnline(tuchuan_runtime.link_daemon);
    }
    return 0u;
}

uint8_t TuChuanRemoteControlIsOnline(void)
{
    if (TuChuanFeatureEnabled(TUCHUAN_FEATURE_REMOTE) && tuchuan_runtime.remote_daemon != NULL)
    {
        return DaemonIsOnline(tuchuan_runtime.remote_daemon);
    }
    return 0u;
}

void TuChuanSend(uint8_t *send, uint16_t tx_len)
{
    if (tuchuan_runtime.usart == NULL || send == NULL || tx_len == 0u)
    {
        return;
    }

    USARTSend(tuchuan_runtime.usart, send, tx_len, USART_TRANSFER_DMA);
}
