#ifndef CAR_LINK_H
#define CAR_LINK_H

#include "zf_common_typedef.h"

// =============================================================
//  车机有线串口 —— 发送端 (本工程为视觉处理板, 只发不收)
//  链路: UART_2 (P10_1 TX / P10_0 RX), 115200, 无流控
//  详见 docs/车机有线串口通信移植指导.md
// =============================================================

// --- 串口资源配置 (引脚硬绑定到 UART_2, 不能写成 UART_3) ---
#define CARLINK_UART_INDEX     (UART_2)
#define CARLINK_UART_BAUDRATE  (115200)
#define CARLINK_UART_TX_PIN    (UART2_TX_P10_1)   // 单片机 TX → 车 RX
#define CARLINK_UART_RX_PIN    (UART2_RX_P10_0)   // 单片机 RX → 车 TX (发送端不收, 仅占位)

// --- 协议帧定义: [HEAD][CMD][LEN][PAYLOAD...][CHECKSUM][TAIL] ---
//   CHECKSUM = CMD ^ LEN ^ PAYLOAD 各字节异或 (与接收端约定一致)
#define CARLINK_FRAME_HEAD     (0xA5u)
#define CARLINK_FRAME_TAIL     (0x5Au)
#define CARLINK_PAYLOAD_MAX    (16u)              // 单帧最大载荷字节数

// --- 命令字典 (发送端→车) ---
#define CARLINK_CMD_TEST_A     (0x01u)            // 翻转测试命令 A
#define CARLINK_CMD_TEST_B     (0x02u)            // 翻转测试命令 B
#define CARLINK_CMD_NAV        (0x10u)            // 导航数据: 两个角度 + 两个距离

// =============================================================
//  对外接口
// =============================================================

// 初始化车机串口 (uart_init + 发送端无需开 RX 中断)
void CarLink_Init(void);

// 发送一帧: 自动封装帧头/长度/校验/帧尾; payload 可为 NULL (len=0)
void CarLink_SendFrame(uint8 cmd, const uint8 *payload, uint8 len);

// 发送导航数据: v到中心距离/角度 + v到圆形距离/角度 + valid
void CarLink_SendNavInfo(int16_t dist_center, float angle_center,
                         int16_t dist_circle, float angle_circle,
                         int     valid);

// 循环交替发送测试 (非阻塞, 放主循环里每圈调用):
//   内部按 tick 计时, 到点才发 A/B 命令并翻转, 不阻塞图像处理主循环
//   A→1s→B→1s→A... 供接收端"操作翻转"验证
void CarLink_LoopTest(void);

// 10ms 节拍喂入 (放 10ms PIT 中断里调用, 为非阻塞 LoopTest 提供计时基准)
void CarLink_Tick10ms(void);

#endif /* CAR_LINK_H */
