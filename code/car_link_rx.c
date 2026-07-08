#include "car_link_rx.h"
#include <stddef.h>

// =============================================================
//  车机有线串口接收端解析核心 (库无关)
//  设计同构于发送端 + 光流驱动: 状态机逐字节解析, 带异或校验
//  接收端要点 (区别于无线): 关键帧必须校验, 失败丢弃并计数, 不静默接受
// =============================================================

// --- 解析状态机 ---
typedef enum {
    RX_WAIT_HEAD = 0,   // 等帧头 0xA5
    RX_WAIT_CMD,        // 等命令字
    RX_WAIT_LEN,        // 等载荷长度
    RX_WAIT_PAYLOAD,    // 收载荷
    RX_WAIT_CHECKSUM,   // 等校验字节
    RX_WAIT_TAIL        // 等帧尾 0x5A
} CarLinkRx_State_t;

// 帧间超时阈值: PollTimeout 连续调用多少次仍未收到新字节则复位
#define CARLINK_RX_TIMEOUT_TICKS  (5u)

// --- 内部状态 ---
static CarLinkRx_State_t   s_state;
static uint8_t             s_cmd;
static uint8_t             s_len;
static uint8_t             s_payload[CARLINK_RX_PAYLOAD_MAX];
static uint8_t             s_payload_idx;
static uint8_t             s_checksum_calc;   // 边收边累积的异或校验
static uint8_t             s_timeout_cnt;     // 帧间超时计数
static uint8_t             s_got_byte;        // 本超时周期内是否收到过字节
static CarLinkRx_Handler_t s_handler;
static CarLinkRx_Stats_t   s_stats;

// 状态机复位到帧头等待
static void carlink_rx_reset(void)
{
    s_state = RX_WAIT_HEAD;
    s_payload_idx = 0u;
    s_checksum_calc = 0u;
}

void CarLinkRx_Init(void)
{
    carlink_rx_reset();
    s_cmd = 0u;
    s_len = 0u;
    s_timeout_cnt = 0u;
    s_got_byte = 0u;
    s_handler = NULL;
    s_stats.frame_ok = 0u;
    s_stats.checksum_err = 0u;
    s_stats.frame_err = 0u;
    s_stats.timeout_reset = 0u;
}

void CarLinkRx_SetHandler(CarLinkRx_Handler_t handler)
{
    s_handler = handler;
}

uint8_t CarLinkRx_FeedByte(uint8_t byte)
{
    uint8_t frame_done = 0u;

    s_got_byte = 1u;
    s_timeout_cnt = 0u;

    switch (s_state)
    {
    case RX_WAIT_HEAD:
        if (byte == CARLINK_RX_FRAME_HEAD) {
            s_state = RX_WAIT_CMD;
        }
        break;

    case RX_WAIT_CMD:
        s_cmd = byte;
        s_checksum_calc = byte;          // 校验从 CMD 起累积
        s_state = RX_WAIT_LEN;
        break;

    case RX_WAIT_LEN:
        s_len = byte;
        s_checksum_calc ^= byte;
        if (s_len > CARLINK_RX_PAYLOAD_MAX) {
            // 长度异常: 丢弃, 复位 (防越界 / 脏数据)
            s_stats.frame_err++;
            carlink_rx_reset();
        } else if (s_len == 0u) {
            s_payload_idx = 0u;
            s_state = RX_WAIT_CHECKSUM;  // 无载荷, 直接等校验
        } else {
            s_payload_idx = 0u;
            s_state = RX_WAIT_PAYLOAD;
        }
        break;

    case RX_WAIT_PAYLOAD:
        s_payload[s_payload_idx++] = byte;
        s_checksum_calc ^= byte;
        if (s_payload_idx >= s_len) {
            s_state = RX_WAIT_CHECKSUM;
        }
        break;

    case RX_WAIT_CHECKSUM:
        if (byte == s_checksum_calc) {
            s_state = RX_WAIT_TAIL;      // 校验通过, 等帧尾
        } else {
            // 校验失败: 丢弃整帧, 计数, 不回调
            s_stats.checksum_err++;
            carlink_rx_reset();
        }
        break;

    case RX_WAIT_TAIL:
        if (byte == CARLINK_RX_FRAME_TAIL) {
            // === 一帧合法完成, 回调上层 ===
            s_stats.frame_ok++;
            frame_done = 1u;
            if (s_handler != NULL) {
                s_handler(s_cmd, (s_len > 0u) ? s_payload : NULL, s_len);
            }
        } else {
            s_stats.frame_err++;
        }
        carlink_rx_reset();
        break;

    default:
        carlink_rx_reset();
        break;
    }

    return frame_done;
}

void CarLinkRx_PollTimeout(void)
{
    // 本周期没收到字节, 且卡在半截帧 → 累计超时, 超阈值复位
    if (s_got_byte == 0u && s_state != RX_WAIT_HEAD) {
        if (++s_timeout_cnt >= CARLINK_RX_TIMEOUT_TICKS) {
            s_stats.timeout_reset++;
            carlink_rx_reset();
            s_timeout_cnt = 0u;
        }
    }
    s_got_byte = 0u;
}

const CarLinkRx_Stats_t *CarLinkRx_GetStats(void)
{
    return &s_stats;
}
