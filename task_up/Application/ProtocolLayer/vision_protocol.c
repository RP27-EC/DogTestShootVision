/* vision_protocol.c - 视觉通信协议（USB CDC 双向） */

#include "vision_protocol.h"
#include "communicate.h"
#include "gimbal.h"
#include "imu_sensor.h"
#include "launcher.h"
#include "crc.h"
#include "usbd_cdc_if.h"
#include <string.h>

#define VISION_SOF          0xA5u
#define VISION_RX_BUF_SIZE  256u
#define VISION_RX_BUF_MASK  (VISION_RX_BUF_SIZE - 1u)

Vision_t vision;

static uint8_t vision_tx_buf[2][sizeof(ElectricalToVisionFrame)];
static uint8_t vision_tx_sel;

/* 接收环形缓冲：单生产者(ISR) / 单消费者(任务) */
static volatile uint8_t  vision_rx_buf[VISION_RX_BUF_SIZE];
static volatile uint16_t vision_rx_head;
static volatile uint16_t vision_rx_tail;

void Vision_Init(void)
{
    memset(&vision, 0, sizeof(vision));
    vision.EtoV.SOF = VISION_SOF;
    vision_rx_head = 0u;
    vision_rx_tail = 0u;
}

/* 收字节入队，ISR 上下文调用 */
void Vision_RxPush(const uint8_t *buf, uint16_t len)
{
    uint16_t head = vision_rx_head;
    uint16_t i;

    for (i = 0; i < len; i++)
    {
        uint16_t next = (uint16_t)((head + 1u) & VISION_RX_BUF_MASK);
        if (next == vision_rx_tail)
        {
            break;   /* 缓冲满，丢弃后续字节 */
        }
        vision_rx_buf[head] = buf[i];
        head = next;
    }
    vision_rx_head = head;
}

/* 出队一个字节，无数据返回 0 */
static uint8_t Vision_RxPop(uint8_t *byte)
{
    if (vision_rx_tail == vision_rx_head)
    {
        return 0u;
    }
    *byte = vision_rx_buf[vision_rx_tail];
    vision_rx_tail = (uint16_t)((vision_rx_tail + 1u) & VISION_RX_BUF_MASK);
    return 1u;
}

/* 校验并接收一帧完整数据 */
static uint8_t Vision_RxParseFrame(const uint8_t *frame)
{
    if (frame[0] != VISION_SOF)
    {
        return 0u;
    }
    if (Verify_CRC8_Check_Sum((uint8_t *)frame, 3) == 0u)
    {
        return 0u;
    }
    if (Verify_CRC16_Check_Sum((uint8_t *)frame, sizeof(VisionToElectricalFrame)) == 0u)
    {
        return 0u;
    }
    memcpy(&vision.VtoE, frame, sizeof(VisionToElectricalFrame));
    vision.status.rx_online = 1u;
    vision.status.rx_tick   = HAL_GetTick();
    return 1u;
}

/* 任务上下文出队解析，收满一帧后再校验 CRC。 */
void Vision_ReceivePoll(void)
{
    static uint8_t  acc[sizeof(VisionToElectricalFrame)];
    static uint16_t acc_len = 0u;
    uint8_t byte;

    while (Vision_RxPop(&byte) != 0u)
    {
        if (acc_len == 0u)
        {
            if (byte != VISION_SOF)
            {
                continue;   /* 等待帧头 */
            }
        }
        acc[acc_len++] = byte;
        if (acc_len == sizeof(acc))
        {
            acc_len = 0u;
            if (Vision_RxParseFrame(acc) == 0u)
            {
                /* 坏帧可能已包含下一帧的帧头，保留该位置起的字节。 */
                const uint8_t *next_sof = memchr(&acc[1], VISION_SOF, sizeof(acc) - 1u);
                if (next_sof != NULL)
                {
                    acc_len = (uint16_t)((acc + sizeof(acc)) - next_sof);
                    memmove(acc, next_sof, acc_len);
                }
            }
        }
    }
}

/* 刷新电控 -> 视觉各字段，由控制任务周期调用 */
void Vision_Board_Update(void)
{
    vision.EtoV.SOF      = VISION_SOF;
    vision.EtoV.is_ready = Launcher_IsReadyToShoot();
    vision.EtoV.my_color = Board_Rx_Info.state_pkt.my_color;
    vision.EtoV.is_start = Board_Rx_Info.state_pkt.game_start;
    vision.EtoV.yaw      = Gimbal.base_info.yaw_imu_angle;
    vision.EtoV.pitch    = Gimbal.base_info.pitch_imu_angle;
    vision.EtoV.roll     = imu_dev.info->base_info.roll;

    if (Board_Rx_Info.state_pkt.vision_mode == 0u)
    {
        vision.EtoV.mode = 1u;   /* 视觉模式默认自瞄 */
    }
    else
    {
        vision.EtoV.mode = Board_Rx_Info.state_pkt.vision_mode;
    }
}

/* 发送一帧 EtoV，由控制任务周期调用；双缓冲避免覆盖在途传输 */
void Vision_DataTx(void)
{
    uint8_t *buf = vision_tx_buf[vision_tx_sel];

    memcpy(buf, &vision.EtoV, sizeof(ElectricalToVisionFrame));
    Append_CRC8_Check_Sum(buf, 3);
    Append_CRC16_Check_Sum(buf, sizeof(ElectricalToVisionFrame));

    if (CDC_Transmit_FS(buf, sizeof(ElectricalToVisionFrame)) == USBD_OK)
    {
        vision_tx_sel ^= 1u;   /* 该缓冲已交给 USB，下一帧换另一个 */
        vision.status.tx_online = 1u;
        vision.status.tx_tick   = HAL_GetTick();
    }
    else
    {
        vision.status.tx_online = 0u;   /* 忙/失败：下次复用当前缓冲重发 */
    }
}

/* 离线判定，由监控任务周期调用 */
void Vision_HearBeat(void)
{
    if ((vision.status.rx_tick != 0u) &&
        ((uint32_t)(HAL_GetTick() - vision.status.rx_tick) > VISION_OFFLINE_TIMEOUT_MS))
    {
        vision.status.rx_online = 0u;
    }
}
