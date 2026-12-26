/**
 ******************************************************************************
 * @file    uart_dma.c
 * @brief   串口 DMA 空闲接收实现（中断侧极简：拷贝入队 + 重启接收）
 *
 *  职责边界（严格按任务要求）：
 *    ✅ 中断回调里只做：把本次收到的字节复制成一条消息放进队列、重新启动 DMA 接收
 *    ❌ 不在中断里找帧头、不解析 speed/position/current、不做 CRC 校验
 *    ✅ 解包 / CRC 全部交给串口事件任务（见 app_tasks.c + motor_proto.c）
 ******************************************************************************
 */

#include "uart_dma.h"

/* ------------------------- 模块内私有变量 ------------------------- */

static UART_HandleTypeDef *s_huart   = NULL;      /* 绑定的串口句柄      */
static osMessageQueueId_t  s_queue   = NULL;      /* 事件任务消费的队列  */

/* DMA 直接写入的接收缓冲：DMA 硬件往这里搬字节，CPU 不参与逐字节搬运 */
static uint8_t s_dmaRx[UART1_RX_BUF_SIZE];

/* 调试统计：入队失败（队列满）次数，可在调试器里观察是否丢帧 */
static volatile uint32_t s_queueDropCnt = 0U;

/* ------------------------- 内部：启动一次 DMA 空闲接收 ------------------------- */
/*
 * 使用 HAL_UARTEx_ReceiveToIdle_DMA：
 *   - 收到一帧（线路 IDLE）或缓冲收满（DMA TC）时进 HAL_UARTEx_RxEventCallback；
 *   - HAL 默认还会使能 DMA 半传输中断（HT），用于“双缓冲”场景。
 *     本工程不需要 HT：半满时回调会把一半缓冲当一帧入队并重启 DMA，可能打断
 *     正在进行的传输。因此启动后把 DMA 的 HT 中断关掉，只保留 IDLE / TC 事件。
 */
static int uart_start_receive(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(s_huart, s_dmaRx, UART1_RX_BUF_SIZE) != HAL_OK) {
        return -1;
    }
    if (s_huart->hdmarx != NULL) {
        __HAL_DMA_DISABLE_IT(s_huart->hdmarx, DMA_IT_HT);       /* 关掉半传输中断 */
    }
    return 0;
}

/* ------------------------- 启动接收 ------------------------- */

int UartDma_Start(UART_HandleTypeDef *huart, osMessageQueueId_t queue)
{
    if ((huart == NULL) || (queue == NULL) || (huart->hdmarx == NULL)) {
        return -1;
    }

    s_huart = huart;
    s_queue = queue;

    /* 启动“DMA + 空闲中断”接收（失败返回非 0） */
    return uart_start_receive();
}

/* ------------------------- HAL 串口事件回调（中断上下文） ------------------------- */
/*
 * 触发条件：
 *   - 总线 IDLE（一帧数据发完，线路空闲）；
 *   - 或 DMA 收满整缓冲（TC）。
 * HAL 把本次实际收到的字节数通过 Size 传入。
 *
 * 注意：本函数运行在中断上下文，只做“拷贝 + 入队 + 重启接收”，
 *       绝不在此处解析协议、算 CRC 或调用 printf。
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    UartRxMsg_t msg;
    osStatus_t  status;
    uint16_t    i;

    /* 只处理我们绑定的串口，其它串口事件直接忽略 */
    if ((huart != s_huart) || (Size == 0U)) {
        return;
    }

    /* 1) 组装一条原始消息：长度 + 原始字节拷贝。不在此处做任何解析 */
    msg.len = (Size > UART1_RX_BUF_SIZE) ? UART1_RX_BUF_SIZE : Size;
    for (i = 0U; i < msg.len; i++) {
        msg.data[i] = s_dmaRx[i];
    }

    /* 2) 消息入队。
     *    中断上下文调用 CMSIS-V2 队列接口：timeout 必须为 0（不等待）。
     *    msg_prio 填 0；队列满时消息丢弃，由 s_queueDropCnt 统计。
     */
    status = osMessageQueuePut(s_queue, &msg, 0U, 0U);
    if (status != osOK) {
        s_queueDropCnt++;        /* 队列满 / 入队失败，记录丢帧 */
    }

    /* 3) 重新启动 DMA 接收，准备收下一批字节（Normal 模式下上一轮已停止） */
    uart_start_receive();
}

/* ------------------------- 串口错误回调（中断上下文） ------------------------- */
/*
 * 出现溢出 ORE、噪声 NE、帧错误 FE 等情况时，HAL 会进这里。
 * 若不处理并重启，DMA/串口可能一直停在错误状态，再也收不到数据。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != s_huart) {
        return;
    }

    /* 清掉 HAL 层挂起的错误标志（F1 上读 SR 再读 DR 即可清除 ORE/NE/FE/PE） */
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);

    /* 错误恢复后重启 DMA 接收 */
    uart_start_receive();
}

/* ------------------------- 供调试观察的只读接口 ------------------------- */

uint32_t UartDma_GetDropCount(void)
{
    return s_queueDropCnt;
}

/* ------------------------- 任务上下文发送（串口回发数据用） ------------------------- */

int UartDma_Send(const uint8_t *data, uint16_t len)
{
    if ((s_huart == NULL) || (data == NULL) || (len == 0U)) {
        return -1;
    }

    /* 任务上下文阻塞发送：115200 波特率下 40 字节约 3.5ms，超时 100ms 足够。
     * 注意：本函数绝不能在中断回调里调用。 */
    if (HAL_UART_Transmit(s_huart, (uint8_t *)data, len, UART_TX_TIMEOUT_MS) != HAL_OK) {
        return -2;
    }
    return 0;
}