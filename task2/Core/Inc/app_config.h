/**
 ******************************************************************************
 * @file    app_config.h
 * @brief   全局配置：帧协议参数 / DMA 缓冲 / 队列深度 / 任务栈与优先级
 * @target  STM32F103C8T6 + FreeRTOS (CMSIS-V2 封装, cmsis_os2.h)
 * @note    CRC 校验使用你提供的 CRC8_CRC16.h/.c（DJI RoboMaster 库）
 ******************************************************************************
 */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "stm32f1xx_hal.h"
#include "cmsis_os2.h"          /* CMSIS-V2 类型：osPriorityNormal / osWaitForever 等 */
#include <stdint.h>

/* ======================== 1. 串口 DMA 接收缓冲配置 ======================== */

/* DMA 单次空闲接收的最大字节数（一帧 17 字节，留余量给粘包） */
#define UART1_RX_BUF_SIZE        64U

/* 消息队列深度：最多缓存多少个“DMA 接收块”，防止上位机发得太快导致任务来不及取 */
#define UART1_QUEUE_DEPTH         4U

/* ======================== 2. 通信帧协议定义（DJI RoboMaster 风格，全部小端）
 *
 * 帧格式（一帧固定 17 字节，多字节字段一律低位在前 / Little-Endian）：
 *
 * | 偏移 | 长度 | 字段        | 说明                                       |
 * |------|------|-------------|--------------------------------------------|
 * |  0   |  1   | SOF         | 帧头，固定 0xA5                            |
 * |  1   |  2   | data_length | 数据域长度，本协议固定 8（小端）            |
 * |  3   |  1   | seq         | 帧序号，上位机每发一帧自增                 |
 * |  4   |  1   | CRC8        | 对偏移 0~3 共 4 字节做 CRC8（初值 0xFF）    |
 * |  5   |  2   | cmd_id      | 命令码，电机反馈帧固定 0x0201（小端）      |
 * |  7   |  2   | speed       | int16，转速（有符号，小端）                |
 * |  9   |  4   | position    | int32，位置/脉冲（有符号，小端）           |
 * | 13   |  2   | current     | int16，电流 mA（有符号，小端）             |
 * | 15   |  2   | CRC16       | 对偏移 0~14 共 15 字节做 CRC16（初值0xFFFF）|
 * |      |      |             | 低字节在 15，高字节在 16（小端），与库一致 |
 *
 * 校验函数直接调用你库里的：
 *   verify_CRC8_check_sum(buf, 5)             —— 头 4 字节 + 第 5 字节 CRC8
 *   verify_CRC16_check_sum(buf, frameLen)     —— 整帧，末尾 2 字节 CRC16
 * 注意：CRC8 不参与 CRC16（CRC16 从 SOF 算到数据域最后一个字节），
 *       这正是库中 append_CRC16_check_sum 的用法。
 * ========================================================================== */

#define PROTO_SOF                0xA5U
#define PROTO_CMD_ID_MOTOR       0x0201U   /* 电机反馈帧命令码 */

#define PROTO_DATA_LEN           8U        /* speed(2)+position(4)+current(2) */

#define PROTO_HEADER_LEN         5U        /* SOF(1)+LEN(2)+SEQ(1)+CRC8(1)     */
#define PROTO_CMD_LEN            2U        /* cmd_id(2)                        */
#define PROTO_CRC16_LEN          2U        /* CRC16(2)                         */

/* 整帧长度 = 头5 + 命令码2 + 数据8 + CRC16 2 = 17 */
#define PROTO_FRAME_LEN          (PROTO_HEADER_LEN + PROTO_CMD_LEN + PROTO_DATA_LEN + PROTO_CRC16_LEN)

/* 数据域（从偏移 7 开始）内各字段的偏移 */
#define PROTO_OFF_SPEED          0U
#define PROTO_OFF_POSITION       2U
#define PROTO_OFF_CURRENT        6U

/* ======================== 2.1 串口回发数据配置 ======================== */
/* 1 = 每解析出一帧，就把 speed/current/position 以文本行回发到串口，方便串口助手直接看；
 * 0 = 不回发，只更新全局变量。 */
#define APP_SEND_FEEDBACK_ON_RX  1U

/* HAL_UART_Transmit 阻塞发送超时时间（ms） */
#define UART_TX_TIMEOUT_MS       100U

/* ======================== 3. 任务栈大小 / 优先级（字，不是字节） ========== */

#define LED_TASK_STACK_SIZE      128U   /* 字：128 × 4 = 512 字节          */
#define LED_TASK_PRIO            osPriorityNormal

#define UART_EVT_TASK_STACK_SIZE 256U   /* 解包状态机 + 局部缓冲，留大一点  */
#define UART_EVT_TASK_PRIO       osPriorityAboveNormal

/* LED 翻转周期（ms） */
#define LED_TOGGLE_PERIOD_MS     500U

/* ======================== 4. 板载 LED 引脚（按你的板子改） =============== */
/* Blue Pill 板载 LED 默认接 PC13，低电平点亮 */
#define LED_PORT                 GPIOC
#define LED_PIN                  GPIO_PIN_13
#define LED_ON                   GPIO_PIN_RESET
#define LED_OFF                  GPIO_PIN_SET

#endif /* APP_CONFIG_H */