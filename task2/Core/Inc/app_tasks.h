/**
 ******************************************************************************
 * @file    app_tasks.h
 * @brief   应用任务层：LED 周期任务 + 消息队列驱动的串口事件任务
 * @target  STM32F103C8T6 + FreeRTOS (CMSIS-V2)
 ******************************************************************************
 */

#ifndef APP_TASKS_H
#define APP_TASKS_H

#include "app_config.h"
#include "cmsis_os2.h"

/* 事件任务解包后更新的全局电机反馈变量（volatile：可能被其它任务/调试器访问） */
extern volatile uint8_t  g_motorSeq;        /* 最近一帧的帧序号 */
extern volatile int16_t  g_motorSpeed;      /* 转速             */
extern volatile int32_t  g_motorPosition;   /* 位置/脉冲计数     */
extern volatile int16_t  g_motorCurrent;    /* 电流 mA          */

/* LED 任务上一次到本次的实际执行间隔（ms），用于观察任务周期与抖动 */
extern volatile uint32_t g_ledPeriodMs;

/* 串口 DMA 是否启动成功（1 = 成功，0 = 失败），供调试观察 */
extern volatile uint8_t  g_uartDmaReady;

/**
 * @brief  创建消息队列 + 两个任务（在 osKernelStart 之前或之后调用均可）
 * @param  huart  串口句柄（&huart1）
 * @note   DMA 接收不在本函数里启动，而是放到 UartEvtTask 第一次运行时启动，
 *         避免调度器还没启动就进串口中断调用 osMessageQueuePut。
 */
void AppTasks_Init(UART_HandleTypeDef *huart);

#endif /* APP_TASKS_H */