/**
 ******************************************************************************
 * @file    uart_dma.h
 * @brief   串口 DMA 空闲接收层：中断只负责“拷贝入队 + 重启接收”
 * @target  STM32F103C8T6 + FreeRTOS (CMSIS-V2)
 * @note    本层【不做】帧头扫描、字段解析、CRC 校验——这些全部在事件任务中完成
 ******************************************************************************
 */

#ifndef UART_DMA_H
#define UART_DMA_H

#include "app_config.h"
#include "cmsis_os2.h"

/* 队列消息：一次 DMA 空闲事件收到的原始字节块（未解析） */
typedef struct {
    uint16_t len;                       /* 本次实际收到的字节数          */
    uint8_t  data[UART1_RX_BUF_SIZE];   /* 原始字节缓冲（原样入队，不解包） */
} UartRxMsg_t;

/**
 * @brief  绑定串口句柄与消息队列，并启动第一次 DMA 空闲接收
 * @param  huart  已初始化好的串口句柄（CubeMX 生成的 &huart1）
 * @param  queue  FreeRTOS 消息队列句柄（由 app_tasks 创建后传入）
 * @retval 0 成功；非 0 启动失败
 */
int UartDma_Start(UART_HandleTypeDef *huart, osMessageQueueId_t queue);

/**
 * @brief  获取中断侧入队失败（队列满）累计次数，用于观察是否丢帧
 */
uint32_t UartDma_GetDropCount(void);

/**
 * @brief  通过串口发送一段数据（任务上下文调用，内部用 HAL_UART_Transmit 阻塞发送）
 * @param  data  待发送数据指针
 * @param  len   数据长度（字节）
 * @retval 0 成功；非 0 失败
 * @note   不要在中断回调里调用本函数
 */
int UartDma_Send(const uint8_t *data, uint16_t len);

#endif /* UART_DMA_H */
