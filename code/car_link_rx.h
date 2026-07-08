#ifndef CAR_LINK_RX_H
#define CAR_LINK_RX_H

#include <stdint.h>

// =============================================================
//  车机有线串口 —— 接收端解析参考 (车端板, 库无关纯解析核心)
//  对端发送端: 视觉处理板 code/car_link.c
//  帧结构: [HEAD 0xA5][CMD][LEN][PAYLOAD...][CHECKSUM][TAIL 0x5A]
//          CHECKSUM = CMD ^ LEN ^ PAYLOAD 各字节异或
//  本文件不含任何 UART/芯片相关代码, 移植时:
//    1. UART RX 中断里把收到的字节 fifo 缓存
//    2. 主循环/任务里逐字节调用 CarLinkRx_FeedByte()
//    3. 注册回调 CarLinkRx_SetHandler() 接收解析出的完整帧
// =============================================================

// --- 协议常量 (必须与发送端一致) ---
#define CARLINK_RX_FRAME_HEAD   (0xA5u)
#define CARLINK_RX_FRAME_TAIL   (0x5Au)
#define CARLINK_RX_PAYLOAD_MAX  (16u)

// --- 命令字典 (与发送端 car_link.h 对齐) ---
#define CARLINK_RX_CMD_TEST_A   (0x01u)   // 翻转测试命令 A
#define CARLINK_RX_CMD_TEST_B   (0x02u)   // 翻转测试命令 B

// --- 解析统计 (用于观测链路质量, 可选) ---
typedef struct {
    uint32_t frame_ok;        // 成功解析帧数
    uint32_t checksum_err;    // 校验失败帧数
    uint32_t frame_err;       // 帧头/帧尾/长度异常数
    uint32_t timeout_reset;   // 帧间超时复位次数
} CarLinkRx_Stats_t;

// --- 帧回调原型: 解析出一条合法帧时调用 ---
//   cmd     命令字
//   payload 载荷指针 (len=0 时为 NULL 或不可解引用)
//   len     载荷字节数
typedef void (*CarLinkRx_Handler_t)(uint8_t cmd, const uint8_t *payload, uint8_t len);

// =============================================================
//  对外接口
// =============================================================

// 初始化解析器 (复位状态机与统计)
void CarLinkRx_Init(void);

// 注册帧回调
void CarLinkRx_SetHandler(CarLinkRx_Handler_t handler);

// 喂入单字节 (UART 收到的每个字节都调用一次)
//   返回 1 = 本字节使一帧解析完成, 0 = 帧未完成
uint8_t CarLinkRx_FeedByte(uint8_t byte);

// 帧间超时复位 (可选): 若长时间停在半截帧, 调用此函数把状态机拉回帧头等待
//   建议在固定周期任务里调用 (见 .c 说明)
void CarLinkRx_PollTimeout(void);

// 读取统计快照 (可选, 用于调试)
const CarLinkRx_Stats_t *CarLinkRx_GetStats(void);

#endif /* CAR_LINK_RX_H */
