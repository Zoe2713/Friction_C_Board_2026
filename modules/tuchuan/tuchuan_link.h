#ifndef TUCHUAN_LINK_H
#define TUCHUAN_LINK_H

#include "usart.h"
#include "tuchuan_protocol.h"
#include "bsp_usart.h"

/**
 * @brief 图传模块的功能选择位。
 * @details 图传链路和图传遥控器共用同一个 UART，初始化时通过按位或选择需要启用的解析器。
 */
typedef enum
{
    TUCHUAN_FEATURE_NONE = 0u,                          // 不启用任何解析功能
    TUCHUAN_FEATURE_LINK = 1u << 0,                    // 解析 0xA5 图传链路帧
    TUCHUAN_FEATURE_REMOTE = 1u << 1,                  // 解析 0xA9 0x53 图传遥控器帧
    TUCHUAN_FEATURE_ALL = TUCHUAN_FEATURE_LINK | TUCHUAN_FEATURE_REMOTE,
} TuChuanFeature_e;

/**
 * @brief 初始化图传模块并启用指定功能。
 * @param usart_handle 图传模块实际连接的 UART 句柄。
 * @param enabled_features 要启用的功能位，使用 `TuChuanFeature_e` 按位或组合。
 *                         例如 `TUCHUAN_FEATURE_REMOTE` 或 `TUCHUAN_FEATURE_ALL`。
 * @return uint8_t 1 表示初始化成功，0 表示参数非法或初始化失败。
 * @note 图传链路和图传遥控器共用一个串口实例；若重复初始化且传入不同 UART，模块会保留第一次注册的 UART。
 */
uint8_t TuChuanInit(UART_HandleTypeDef *usart_handle, uint8_t enabled_features);

/**
 * @brief 获取解析后的自定义控制器数据。
 * @return customcontroller_real_data_t* 指向当前控制器状态的指针。
 *         数据内容包括控制器在线状态、各轴角度、吸盘状态和释放模式。
 * @note 只有启用了 `TUCHUAN_FEATURE_LINK` 后，该数据才会被链路报文持续更新。
 */
customcontroller_real_data_t *TuChuanGetControllerData(void);

/**
 * @brief 获取解析后的图传键鼠数据。
 * @return TC_MouseKey_t* 指向当前键鼠状态的指针。
 *         数据内容包括鼠标三轴速度、左右键状态和 16bit 键盘按键位。
 * @note 只有启用了 `TUCHUAN_FEATURE_LINK` 后，该数据才会被 `0x0304` 报文持续更新。
 */
TC_MouseKey_t *TuChuanGetMouseKeyData(void);

/**
 * @brief 获取解析后的图传遥控器数据。
 * @return TURC_ctrl_t* 指向当前遥控器数据数组的指针。
 *         下标 `TEMP` 为最新一帧，下标 `LAST` 为上一帧，用于边沿和计数判断。
 * @note 只有启用了 `TUCHUAN_FEATURE_REMOTE` 后，该数据才会被遥控器帧持续更新。
 */
TURC_ctrl_t *TuChuanGetRemoteControlData(void);

/**
 * @brief 判断图传链路功能当前是否在线。
 * @return uint8_t 1 表示链路在线，0 表示链路离线或未启用该功能。
 */
uint8_t TuChuanLinkIsOnline(void);

/**
 * @brief 判断图传遥控器功能当前是否在线。
 * @return uint8_t 1 表示遥控器在线，0 表示遥控器离线或未启用该功能。
 */
uint8_t TuChuanRemoteControlIsOnline(void);

/**
 * @brief 通过图传串口发送一帧数据。
 * @param send 指向待发送字节流的首地址，通常是已经封装好的图传反馈帧。
 * @param tx_len 待发送字节数。
 * @note 该接口只负责发送，不封装协议头、命令字和校验。
 */
void TuChuanSend(uint8_t *send, uint16_t tx_len);

#endif
