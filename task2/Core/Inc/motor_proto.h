/**
 ******************************************************************************
 * @file    motor_proto.h
 * @brief   电机反馈帧协议：解析状态机（CRC 校验调用 CRC8_CRC16.h 库）
 * @target  STM32F103C8T6 + FreeRTOS (CMSIS-V2)
 * @note    解包与 CRC 校验只在串口事件任务中调用，中断里不碰本层
 ******************************************************************************
 */

#ifndef MOTOR_PROTO_H
#define MOTOR_PROTO_H

#include "app_config.h"
#include <stdint.h>

/* 解析成功后输出的电机反馈数据 */
typedef struct {
    uint8_t  seq;        /* 帧序号           */
    int16_t  speed;      /* 转速             */
    int32_t  position;   /* 位置/脉冲计数     */
    int16_t  current;    /* 电流 mA          */
} MotorFeedback_t;

/* 解包状态机内部状态（跨多条串口消息连续拼帧，容忍粘包/分包/错帧） */
typedef enum {
    PARSER_WAIT_SOF = 0,     /* 等待帧头 SOF = 0xA5          */
    PARSER_RECV_HEADER,      /* 收剩余 4 字节头：LEN(2)+SEQ+CRC8 */
    PARSER_RECV_BODY         /* 收 cmd_id(2)+数据(8)+CRC16(2) */
} ParserState_t;

typedef struct {
    ParserState_t state;                  /* 当前状态                 */
    uint8_t  buf[PROTO_FRAME_LEN];        /* 正在拼的整帧缓冲         */
    uint8_t  idx;                         /* 已存字节数               */
    uint16_t dataLen;                     /* 本帧数据域长度 LEN       */
    uint16_t frameLen;                    /* 本帧总长度               */
    uint32_t okCnt;                       /* 累计解析成功帧数         */
    uint32_t errCnt;                      /* 累计 CRC/格式错误次数    */
} ProtoParser_t;

/**
 * @brief  初始化状态机（任务启动时调用一次，同时清零统计计数）
 */
void ProtoParser_Init(ProtoParser_t *p);

/**
 * @brief  向状态机喂入一个串口字节
 * @param  p     状态机句柄
 * @param  byte  当前收到的字节
 * @param  out   解析成功时输出解包结果
 * @retval 1 = 收到一帧 CRC8/CRC16 均校验通过的有效帧，out 已更新；
 *         0 = 帧未收完 / 校验失败 / 正在等帧头
 */
uint8_t ProtoParser_FeedByte(ProtoParser_t *p, uint8_t byte, MotorFeedback_t *out);

#endif /* MOTOR_PROTO_H */