#include "zf_common_headfile.h"
#include "car_link.h"

// =============================================================
//  车机有线串口发送端实现
//  设计要点 (区别于无线链路, 详见移植指导文档):
//    - 点对点 MCU↔MCU, 无 RTS 流控, 整帧直接 uart_write_buffer 写出
//    - 关键帧带异或校验, 不裸发, 防接收端误触发
//    - 发送端只发不收, 不开 RX 中断
//    - 循环测试用 10ms 中断节拍计时, 非阻塞, 不拖累图像处理主循环
// =============================================================

#define CARLINK_LOOP_INTERVAL_MS  (1000u)   // 循环测试发送间隔 (ms)
#define CARLINK_TICK_MS           (10u)     // 节拍周期 (与 10ms PIT 中断对齐)
#define CARLINK_LOOP_TICKS        (CARLINK_LOOP_INTERVAL_MS / CARLINK_TICK_MS)

// 非阻塞计时: 由 10ms 中断累加, 主循环判断是否到点
static volatile uint32 s_tick_cnt = 0u;

// -------------------------------------------------------------
//  初始化
// -------------------------------------------------------------
void CarLink_Init(void)
{
    // 仅初始化串口收发引脚与波特率; 发送端不开 uart_rx_interrupt
    uart_init(CARLINK_UART_INDEX, CARLINK_UART_BAUDRATE,
              CARLINK_UART_TX_PIN, CARLINK_UART_RX_PIN);
}

// -------------------------------------------------------------
//  发送一帧 (自动封帧 + 异或校验)
//  帧结构: [HEAD][CMD][LEN][PAYLOAD...][CHECKSUM][TAIL]
// -------------------------------------------------------------
void CarLink_SendFrame(uint8 cmd, const uint8 *payload, uint8 len)
{
    uint8 frame[5 + CARLINK_PAYLOAD_MAX];   // HEAD+CMD+LEN+payload+SUM+TAIL
    uint8 idx = 0;
    uint8 checksum;
    uint8 i;

    // 载荷超限则截断到最大值, 防数组越界
    if (len > CARLINK_PAYLOAD_MAX) {
        len = CARLINK_PAYLOAD_MAX;
    }

    frame[idx++] = CARLINK_FRAME_HEAD;
    frame[idx++] = cmd;
    frame[idx++] = len;

    // 校验从 CMD 起累积异或 (CMD ^ LEN ^ payload[...])
    checksum = (uint8)(cmd ^ len);
    for (i = 0u; i < len; i++) {
        frame[idx++] = payload[i];
        checksum ^= payload[i];
    }

    frame[idx++] = checksum;
    frame[idx++] = CARLINK_FRAME_TAIL;

    // 有线点对点: 直接阻塞写整帧 (无 RTS 丢包逻辑)
    uart_write_buffer(CARLINK_UART_INDEX, frame, idx);
}

// -------------------------------------------------------------
//  10ms 节拍喂入 (放 10ms PIT 中断里调用)
// -------------------------------------------------------------
void CarLink_Tick10ms(void)
{
    s_tick_cnt++;
}

// -------------------------------------------------------------
//  发送导航数据 (CMD=0x10)
//  载荷 16 字节，全部小端（低字节在前，ARM Cortex-M7 原生小端无需翻转）
//  ┌──────┬──────────────┬──────────────┬──────────────┬──────────────┬──────┐
//  │偏移  │ 字段         │ 类型         │ 字节数       │ 含义         │ 范围  │
//  ├──────┼──────────────┼──────────────┼──────────────┼──────────────┼──────┤
//  │ 0~1  │ dist_center  │ int16        │ 2            │ V形到中心距离│ px   │
//  │ 2~5  │ angle_center │ float32      │ 4            │ V形到中心角度│ °    │
//  │ 6~7  │ dist_circle  │ int16        │ 2            │ V形到圆形距离│ px   │
//  │ 8~11 │ angle_circle │ float32      │ 4            │ 圆形相对V开口角度│ °    │
//  │12~15 │ valid        │ int32        │ 4            │ 有效标志     │ 0/1  │
//  └──────┴──────────────┴──────────────┴──────────────┴──────────────┴──────┘
// -------------------------------------------------------------
void CarLink_SendNavInfo(int16_t dist_center, float angle_center,
                         int16_t dist_circle, float angle_circle,
                         int     valid)
{
    uint8 payload[16];               // 载荷缓冲区，最大 16 字节
    uint8 idx = 0;                   // 写入索引，每写入 1 字节后自增
    uint8 i;                         // 循环计数器

    // [0][1] dist_center  int16 → 2 字节小端
    payload[idx++] = (uint8)(dist_center & 0xFF);       // 取最低 8 位 → payload[0]
    payload[idx++] = (uint8)((dist_center >> 8) & 0xFF); // 右移 8 位取高 8 位 → payload[1]

    // [2][3][4][5] angle_center  float32 → 4 字节小端
    {
        union { float f; uint8 b[4]; } u; // 共用体：浮点数和字节数组共享同一块 4 字节内存
        u.f = angle_center;               // 写入 float，IEEE754 单精度 32 位格式
        for (i = 0; i < 4; i++) payload[idx++] = u.b[i]; // 按小端逐字节取出 b[0]~b[3] 写入载荷
    }

    // [6][7] dist_circle  int16 → 2 字节小端
    payload[idx++] = (uint8)(dist_circle & 0xFF);       // 取最低 8 位 → payload[6]
    payload[idx++] = (uint8)((dist_circle >> 8) & 0xFF); // 右移 8 位取高 8 位 → payload[7]

    // [8][9][10][11] angle_circle  float32 → 4 字节小端
    {
        union { float f; uint8 b[4]; } u; // 共用体：浮点数和字节数组共享同一块 4 字节内存
        u.f = angle_circle;               // 写入 float
        for (i = 0; i < 4; i++) payload[idx++] = u.b[i]; // 按小端逐字节取出
    }

    // [12][13][14][15] valid  int32 → 4 字节小端
    payload[idx++] = (uint8)(valid & 0xFF);       // byte0: 低 8 位  → payload[12]
    payload[idx++] = (uint8)((valid >> 8) & 0xFF); // byte1: 次低 8 位 → payload[13]
    payload[idx++] = (uint8)((valid >> 16) & 0xFF);// byte2: 次高 8 位 → payload[14]
    payload[idx++] = (uint8)((valid >> 24) & 0xFF);// byte3: 高 8 位  → payload[15]

    CarLink_SendFrame(CARLINK_CMD_NAV, payload, idx); // 封装帧头/校验/帧尾后通过 UART2 发出
}

// -------------------------------------------------------------
//  循环交替发送测试 (非阻塞): A / B 两条命令低频轮流发
//  主循环每圈调用, 内部按 tick 计时, 到点才发并翻转, 不阻塞图像处理
//  接收端每收到一帧即可翻转一次动作, 用于验证物理链路与协议收发
// -------------------------------------------------------------
void CarLink_LoopTest(void)
{
    static uint32 s_last_send_tick = 0u;   // 上次发送时刻 (tick 数)
    static uint8  toggle = 0u;             // 0→发 A, 1→发 B, 每次翻转

    // 未到间隔则直接返回, 不阻塞主循环
    if ((s_tick_cnt - s_last_send_tick) < CARLINK_LOOP_TICKS) {
        return;
    }
    s_last_send_tick = s_tick_cnt;

    if (toggle == 0u) {
        CarLink_SendFrame(CARLINK_CMD_TEST_A, NULL, 0u);   // 翻转命令 A
    } else {
        CarLink_SendFrame(CARLINK_CMD_TEST_B, NULL, 0u);   // 翻转命令 B
    }
    toggle ^= 1u;
}
