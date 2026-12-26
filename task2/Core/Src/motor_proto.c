/**
 ******************************************************************************
 * @file    motor_proto.c
 * @brief   电机反馈帧协议实现：帧同步 + CRC 校验 + 小端解包
 *
 *  帧格式（一帧 17 字节，小端）：
 *    [0]      SOF 0xA5
 *    [1..2]   data_length = 8 (LE)
 *    [3]      seq
 *    [4]      CRC8  = get_CRC8_check_sum(buf[0..3], 4, 0xFF)
 *    [5..6]   cmd_id = 0x0201 (LE)
 *    [7..8]   speed   (int16 LE)
 *    [9..12]  position(int32 LE)
 *    [13..14] current (int16 LE)
 *    [15..16] CRC16 = get_CRC16_check_sum(buf[0..14], 15, 0xFFFF) (LE)
 *
 *  CRC 校验全部调用 CRC8_CRC16.h 中你提供的库函数：
 *    verify_CRC8_check_sum()  —— 传入“头 4 字节 + CRC8”，共 5 字节
 *    verify_CRC16_check_sum() —— 传入整帧（数据 + 2 字节 CRC16）
 ******************************************************************************
 */

#include "motor_proto.h"
#include "CRC8_CRC16.h"        /* 你的 CRC 库：get/verify_CRC8/16_check_sum */

/* 整帧内各段起始偏移 */
#define OFS_LEN_LO         1U   /* data_length 低字节 */
#define OFS_LEN_HI         2U   /* data_length 高字节 */
#define OFS_SEQ            3U   /* 帧序号             */
#define OFS_CRC8           4U   /* 帧头 CRC8          */
#define OFS_CMD_LO         5U   /* cmd_id 低字节      */
#define OFS_CMD_HI         6U   /* cmd_id 高字节      */
#define OFS_DATA           7U   /* 数据域起始         */

/* ---------- 内部工具：小端字节流拼成有符号数 ---------- */

/* 2 字节小端 -> int16（低位在前） */
static int16_t BytesToI16LE(const uint8_t *b)
{
    return (int16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
}

/* 4 字节小端 -> int32（低位在前） */
static int32_t BytesToI32LE(const uint8_t *b)
{
    return (int32_t)((uint32_t)b[0] |
                     ((uint32_t)b[1] <<  8) |
                     ((uint32_t)b[2] << 16) |
                     ((uint32_t)b[3] << 24));
}

/* ---------- 内部：只复位状态，不清统计计数 ---------- */

static void parser_reset(ProtoParser_t *p)
{
    p->state    = PARSER_WAIT_SOF;
    p->idx      = 0U;
    p->dataLen  = 0U;
    p->frameLen = 0U;
}

/* ---------- 对外初始化 ---------- */

void ProtoParser_Init(ProtoParser_t *p)
{
    if (p == NULL) {
        return;
    }
    parser_reset(p);
    p->okCnt  = 0U;
    p->errCnt = 0U;
}

/* ---------- 逐字节解包 ---------- */

uint8_t ProtoParser_FeedByte(ProtoParser_t *p, uint8_t byte, MotorFeedback_t *out)
{
    /* 参数保护 */
    if ((p == NULL) || (out == NULL)) {
        return 0U;
    }

    switch (p->state) {

    /* 状态 1：等帧头 0xA5 */
    case PARSER_WAIT_SOF:
        if (byte == PROTO_SOF) {
            p->buf[0] = byte;
            p->idx    = 1U;
            p->state  = PARSER_RECV_HEADER;
        }
        break;

    /* 状态 2：收 LEN(2) + SEQ(1) + CRC8(1)，凑满 5 字节后校验帧头 */
    case PARSER_RECV_HEADER:
        p->buf[p->idx] = byte;
        p->idx++;

        if (p->idx >= PROTO_HEADER_LEN) {
            /* 帧头 CRC8 校验：buf[0..3] 计算值必须等于 buf[4] */
            if (verify_CRC8_check_sum(p->buf, PROTO_HEADER_LEN) == 0U) {
                p->errCnt++;

                /* 重新同步：这次“假帧头”后面可能紧跟着真正的 0xA5，
                 * 在已收的 5 字节里从第 2 个字节开始找下一个 0xA5，
                 * 找到就把剩余字节挪到 buf 开头继续拼头，避免丢真帧。 */
                uint8_t k;
                for (k = 1U; k < PROTO_HEADER_LEN; k++) {
                    if (p->buf[k] == PROTO_SOF) {
                        break;
                    }
                }
                if (k < PROTO_HEADER_LEN) {
                    uint8_t remain = (uint8_t)(PROTO_HEADER_LEN - k);
                    for (uint8_t j = 0U; j < remain; j++) {
                        p->buf[j] = p->buf[k + j];
                    }
                    p->idx   = remain;              /* 剩余 1~4 字节，仍在收头阶段 */
                    p->state = PARSER_RECV_HEADER;
                } else {
                    parser_reset(p);
                }
                break;
            }

            /* 取 data_length（小端）。本协议只接受固定的 8 字节数据域 */
            p->dataLen = (uint16_t)((uint16_t)p->buf[OFS_LEN_LO] |
                                    ((uint16_t)p->buf[OFS_LEN_HI] << 8));
            if (p->dataLen != PROTO_DATA_LEN) {
                p->errCnt++;
                parser_reset(p);
                break;
            }

            /* 算出整帧长度，进入收包体状态 */
            p->frameLen = (uint16_t)(PROTO_HEADER_LEN + PROTO_CMD_LEN +
                                     p->dataLen + PROTO_CRC16_LEN);
            p->state    = PARSER_RECV_BODY;
        }
        break;

    /* 状态 3：收 cmd_id(2) + 数据域(8) + CRC16(2)，凑满整帧后校验 */
    case PARSER_RECV_BODY:
        p->buf[p->idx] = byte;
        p->idx++;

        if (p->idx >= p->frameLen) {
            uint16_t cmdId = (uint16_t)((uint16_t)p->buf[OFS_CMD_LO] |
                                        ((uint16_t)p->buf[OFS_CMD_HI] << 8));

            /* ① 命令码必须匹配电机反馈帧；② 整帧 CRC16 必须通过 */
            if ((cmdId == PROTO_CMD_ID_MOTOR) &&
                (verify_CRC16_check_sum(p->buf, p->frameLen) != 0U)) {

                /* 校验通过：从数据域按小端解包三个字段 */
                const uint8_t *d = &p->buf[OFS_DATA];
                out->seq      = p->buf[OFS_SEQ];
                out->speed    = BytesToI16LE(&d[PROTO_OFF_SPEED]);
                out->position = BytesToI32LE(&d[PROTO_OFF_POSITION]);
                out->current  = BytesToI16LE(&d[PROTO_OFF_CURRENT]);

                p->okCnt++;
                parser_reset(p);     /* 一帧完成，回到等帧头，继续下一帧 */
                return 1U;
            }

            /* 命令码不对 / CRC16 错误：整帧丢弃，重新找帧头 */
            p->errCnt++;
            parser_reset(p);
        }
        break;

    default:
        parser_reset(p);
        break;
    }

    return 0U;
}