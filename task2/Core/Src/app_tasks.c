/**
 ******************************************************************************
 * @file    app_tasks.c
 * @brief   任务实现：LED 周期任务 + 串口事件任务（消息队列阻塞消费）
 *
 *  任务划分：
 *    1) LedTask      —— 每 500ms 翻转一次板载 LED，并测量实际执行周期
 *    2) UartEvtTask  —— 阻塞等待队列消息；收到后在任务上下文做帧扫描、
 *                       CRC8/CRC16 校验、字段解包，再更新全局反馈变量
 *
 *  关键约束（按题目要求）：
 *    - 队列没有消息时，事件任务 osMessageQueueGet 阻塞等待（osWaitForever），
 *      绝不用 while 轮询接收标志代替；
 *    - 解包 / CRC 校验全部在事件任务中完成，中断回调不参与。
 ******************************************************************************
 */

#include "app_tasks.h"
#include "uart_dma.h"
#include "motor_proto.h"
#include <stdio.h>             /* snprintf：把三个数据格式化成文本行 */

/* ------------------------- 全局反馈变量定义 ------------------------- */

volatile uint8_t  g_motorSeq      = 0U;
volatile int16_t  g_motorSpeed    = 0;
volatile int32_t  g_motorPosition = 0;
volatile int16_t  g_motorCurrent  = 0;
volatile uint32_t g_ledPeriodMs   = 0U;
volatile uint8_t  g_uartDmaReady  = 0U;

/* ------------------------- 模块内私有对象 ------------------------- */

static UART_HandleTypeDef *s_huart    = NULL;  /* 串口句柄（任务启动 DMA 时用） */
static osMessageQueueId_t  s_uartQueue = NULL; /* 串口原始消息队列              */
static osThreadId_t        s_ledTask   = NULL;
static osThreadId_t        s_evtTask   = NULL;

/* 解包状态机放静态区：任务里只用一份，也方便调试器 Watch 看 okCnt/errCnt */
static ProtoParser_t s_parser;

/* ====================================================================
 * 串口回发：把一帧解析结果格式化成一行文本发给上位机/串口助手
 *   格式："speed=%d,current=%d,position=%ld\r\n"
 *   例：  speed=-120,current=-350,position=3050
 * 只在任务上下文调用（UartEvtTask 里），中断回调里绝对不调用。
 * ==================================================================== */
#if (APP_SEND_FEEDBACK_ON_RX != 0U)
static void Feedback_SendText(const MotorFeedback_t *fb)
{
    char line[64];
    int  len;

    /* 只用整数格式化，不用 %f，省 Flash 且不会有浮点误差 */
    len = snprintf(line, sizeof(line), "speed=%d,current=%d,position=%ld\r\n",
                   (int)fb->speed,
                   (int)fb->current,
                   (long)fb->position);

    if (len > 0) {
        if (len >= (int)sizeof(line)) {
            len = (int)sizeof(line) - 1;       /* 保险：截断到缓冲区内 */
        }
        (void)UartDma_Send((const uint8_t *)line, (uint16_t)len);
    }
}
#endif

/* ====================================================================
 * 任务 1：LED 周期任务
 * ==================================================================== */

static void LedTask(void *argument)
{
    uint32_t lastTick;                 /* 上一次任务运行的 tick 时刻 */
    uint32_t nowTick;

    (void)argument;

    /* 初始电平：先熄灭（PC13 低电平点亮，这里给熄灭电平） */
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, LED_OFF);

    /* 记录进入任务的初始时刻 */
    lastTick = osKernelGetTickCount();

    for (;;) {
        /* 阻塞延时 500ms：延时期间任务让出 CPU，其它任务/中断可运行。
         * 到点后由调度器重新把本任务放入就绪态。 */
        osDelay(LED_TOGGLE_PERIOD_MS);

        /* 测量本次实际周期：当前 tick - 上次 tick。
         * FreeRTOS tick 率配置为 1000Hz 时，1 tick = 1ms，差值即毫秒。 */
        nowTick       = osKernelGetTickCount();
        g_ledPeriodMs = nowTick - lastTick;
        lastTick      = nowTick;

        /* 翻转板载 LED */
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
    }
}

/* ====================================================================
 * 任务 2：串口事件任务（队列驱动，阻塞等待）
 * ==================================================================== */

static void UartEvtTask(void *argument)
{
    MotorFeedback_t fb;                 /* 一帧解析成功后的输出结果         */
    UartRxMsg_t     msg;                /* 从队列取出的一条原始消息         */
    osStatus_t      rxStatus;

    (void)argument;

    /* 任务启动时初始化一次协议状态机（清状态 + 清统计） */
    ProtoParser_Init(&s_parser);

    /* 调度器已启动、任务正常运行时再开 DMA 接收：
     * 这样串口中断里调用 osMessageQueuePut 时内核一定处于运行态，安全。 */
    g_uartDmaReady = (UartDma_Start(s_huart, s_uartQueue) == 0) ? 1U : 0U;

    for (;;) {
        /* 阻塞等待队列消息：
         *   timeout = osWaitForever —— 队列空时任务进入阻塞态，
         *   不占用 CPU、不轮询任何标志；中断入队后调度器自动唤醒本任务。
         *   msg_prio 填 NULL 表示不关注消息优先级。
         */
        rxStatus = osMessageQueueGet(s_uartQueue, &msg, NULL, osWaitForever);

        if (rxStatus == osOK) {
            /* 把这条原始字节块逐字节喂给解包状态机。
             * 一条 DMA 消息里可能包含半帧 / 一帧 / 多帧（粘包分包），
             * 状态机内部跨消息保持状态，直到拼出完整帧。
             * 帧头 CRC8、整帧 CRC16、命令码校验都在 ProtoParser_FeedByte 里完成。 */
            for (uint16_t i = 0U; i < msg.len; i++) {
                if (ProtoParser_FeedByte(&s_parser, msg.data[i], &fb) != 0U) {
                    /* 一帧校验通过：更新全局反馈变量 */
                    g_motorSeq      = fb.seq;
                    g_motorSpeed    = fb.speed;
                    g_motorPosition = fb.position;
                    g_motorCurrent  = fb.current;

#if (APP_SEND_FEEDBACK_ON_RX != 0U)
                    /* 把这一帧的 speed / current / position 回发到串口 */
                    Feedback_SendText(&fb);
#endif
                }
            }
        }
        /* 队列取消息失败（osWaitForever 下基本不会发生）直接进入下一轮阻塞等待。 */
    }
}

/* ====================================================================
 * 初始化：队列 + 任务（DMA 在事件任务启动后开启）
 * ==================================================================== */

void AppTasks_Init(UART_HandleTypeDef *huart)
{
    osThreadAttr_t taskAttr = {0};      /* 必须整体清零：未用字段不能留垃圾值 */

    if ((huart == NULL) || (s_uartQueue != NULL)) {
        return;                         /* 参数非法或已初始化过，防止重复创建 */
    }
    s_huart = huart;

    /* 1) 创建串口消息队列：
     *    深度 UART1_QUEUE_DEPTH，每条消息大小为 UartRxMsg_t。 */
    s_uartQueue = osMessageQueueNew(UART1_QUEUE_DEPTH, sizeof(UartRxMsg_t), NULL);
    if (s_uartQueue == NULL) {
        return;
    }

    /* 2) 创建 LED 任务。
     *    注意：CMSIS-V2 的 stack_size 单位是【字节】，
     *    app_config.h 中栈大小按“字”定义，这里 ×4 换算成字节。 */
    taskAttr.name       = "LedTask";
    taskAttr.stack_size = LED_TASK_STACK_SIZE * 4U;
    taskAttr.priority   = LED_TASK_PRIO;
    s_ledTask = osThreadNew(LedTask, NULL, &taskAttr);

    /* 3) 创建串口事件任务 */
    taskAttr.name       = "UartEvtTask";
    taskAttr.stack_size = UART_EVT_TASK_STACK_SIZE * 4U;
    taskAttr.priority   = UART_EVT_TASK_PRIO;
    s_evtTask = osThreadNew(UartEvtTask, NULL, &taskAttr);

    /* 调试提示：若任务创建失败，s_ledTask / s_evtTask 会为 NULL，
     * 多数情况是 FreeRTOS 堆（configTOTAL_HEAP_SIZE）不够，调到 4096 以上。 */
}