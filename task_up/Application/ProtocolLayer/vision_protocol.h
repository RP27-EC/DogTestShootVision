/* vision_protocol.h - 视觉通信协议（USB CDC 双向） */

#ifndef __VISION_PROTOCOL_H
#define __VISION_PROTOCOL_H

#include <stdint.h>

/* 视觉离线判定超时，ms */
#define VISION_OFFLINE_TIMEOUT_MS  100u

/* 电控 -> 视觉 数据帧（20 字节） */
typedef struct __attribute__((packed))
{
    uint8_t  SOF;        /* 帧头 0xA5 */
    uint8_t  mode;       /* 1自瞄 2小符 3大符 4转前哨 5停前哨 6基地 */
    uint8_t  CRC8;       /* 帧头 CRC8 */
    uint8_t  is_ready;   /* 是否允许打弹 */
    uint8_t  my_color;   /* 0红 1蓝 */
    uint8_t  is_start;   /* 比赛开始 0/1 */
    float    yaw;        /* 当前 yaw 角 */
    float    pitch;      /* 当前 pitch 角 */
    float    roll;       /* 当前 roll 角 */
    uint16_t CRC16;      /* 整帧 CRC16 */
} ElectricalToVisionFrame;

/* 视觉 -> 电控 数据帧（17 字节） */
typedef struct __attribute__((packed))
{
    uint8_t  SOF;                 /* 帧头 0xA5 */
    uint8_t  mode;                /* 视觉模式 */
    uint8_t  CRC8;                /* 帧头 CRC8 */
    float    yaw;                 /* 目标 yaw 角 */
    float    pitch;               /* 目标 pitch 角 */
    uint8_t  is_find_target;      /* 是否找到目标 */
    uint8_t  is_enable_shootting; /* 是否打弹 */
    uint8_t  is_keep_shooting;    /* 连发标志 */
    uint8_t  is_find_buff;        /* 是否找到 buff */
    uint16_t CRC16;               /* 整帧 CRC16 */
} VisionToElectricalFrame;

/* 视觉状态 */
typedef struct
{
    uint8_t  rx_online;   /* 接收在线 */
    uint8_t  tx_online;   /* 发送在线 */
    uint32_t rx_tick;     /* 最近有效接收时刻，ms */
    uint32_t tx_tick;     /* 最近成功发送时刻，ms */
} Vision_Status_t;

/* 视觉对象 */
typedef struct
{
    ElectricalToVisionFrame EtoV;
    VisionToElectricalFrame VtoE;
    Vision_Status_t         status;
} Vision_t;

extern Vision_t vision;

void Vision_Init(void);
void Vision_Board_Update(void);                          /* 刷新 EtoV 各字段 */
void Vision_DataTx(void);                                /* 发送一帧 EtoV */
void Vision_RxPush(const uint8_t *buf, uint16_t len);    /* 收字节入队（ISR） */
void Vision_ReceivePoll(void);                           /* 出队解析（任务） */
void Vision_HearBeat(void);                              /* 离线判定 */

#endif
