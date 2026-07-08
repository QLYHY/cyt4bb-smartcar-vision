# 基于CYT4BB的21届智能车飞跃雷区信标视觉

> CYT4BB 智能车视觉处理系统 - 全国大学生智能汽车竞赛 信标组 视觉方案

基于 [Infineon Traveo II CYT4BB](https://www.infineon.com/cms/en/product/microcontroller/32-bit-traveo-ii-arm-cortex-m4-m7/) 双核 MCU 的智能车竞赛视觉处理方案，使用 [SEEKFREE（逐飞科技）CYT4BB 开源库](https://seekfree.taobao.com/) 作为底层驱动框架。

本系统实现了对"飞越雷区"信标场地中**圆形信标**（红色/蓝色）和**V形信标**（开口方向标识）的实时识别与跟踪，通过串口将导航参数发送给车控端，指导智能车完成信标识别与穿越任务。

## 功能特性

### 核心能力

- **图像采集**：MT9V03X 灰度摄像头，120×180 分辨率
- **图像处理流水线**：
  - 3×3 中值滤波去噪
  - Otsu 自适应阈值 + 三道防线鲁棒保护
  - 二值化 + DFS 连通域分析
  - Andrew's Monotone Chain 凸包算法
  - 凸缺陷方向分析 + 形状分类（圆形 / V形 / 不规则形）
  - 8 区域 ROI 双倍放大重检测（边缘信标补救）
  - 多结果合并去重 + 按距中心排序
- **V形-圆形融合导航**：
  - 遮盖状态机（NORMAL / FUSION / COVERED / ARRIVED）
  - 融合快照记忆坐标导航
  - V形角度 EMA 平滑 + 硬限幅滤波
  - V形邻近圆形抑制（防V臂尖误判为圆）
- **车机通信**：自定义 UART 帧协议，XOR 校验，含发送端和接收端解析库
- **显示输出**：IPS200 并口屏 / TFT180 SPI 屏幕，实时叠加识别结果

### 图像处理算法详解

```
摄像头原始图像 (120×180)
  → 3×3 中值滤波（去噪）
  → Otsu + 三道防线计算阈值
    ├─ 防线1: 亮区占比 < 0.1% → 复用上帧阈值
    ├─ 防线2: Otsu < 80 → 强制拉到80
    └─ 防线3: 帧间降幅 > 25 → 限幅平滑
  → 二值化（带阈值偏移量 threshold_offset）
  → DFS 连通域分析（面积过滤 10~1000）
  → Andrew's Monotone Chain 凸包计算
  → 形状判定（径向自适应放宽边缘阈值）
    ├─ 圆形: 凸度 ≥ 0.88 且 圆形度 ≤ 1.3
    ├─ V形: 凸度 < 0.88（最大角度间隙 ≥ 90°）
    └─ 不规则: 凸度 ≥ 0.88 但圆形度 > 1.3
  → 8个ROI区域（60×30）提取 → 2×最近邻放大 → 复用阈值二值化
    → 仅取圆形 → 坐标映射回原图
  → 合并去重（全图 + ROI，8px距离内视为重复）
  → V形邻近圆形抑制（9px半径内删除圆形）
  → 按距图像中心距离排序 → 输出识别结果
```

### V形-圆形融合导航

遮盖状态机处理圆形被车体遮挡或V-圆融合时的导航策略：

| 状态 | 条件 | 行为 |
|------|------|------|
| NORMAL | 圆形可见 | 实时更新坐标，V-圆距离 < 25px 时保存融合快照 |
| FUSION | 圆形消失 + 有快照 + V距快照圆 < 30px | 使用快照坐标导航（融合后记忆导航） |
| COVERED | 圆形消失 + V距记忆圆 < 40px | 使用记忆坐标（普通遮盖模式） |
| ARRIVED | V进入目标矩形 + 连续3帧 | 判定已到达，清除快照 |

V形角度两级滤波：
- 硬限幅：单帧角度变化 > 40° 视为离群值
- EMA 平滑：平滑系数 0.35，减小小抖动

## 硬件平台

| 项目 | 说明 |
|------|------|
| 主控芯片 | CYT4BB7 (Cortex-M7 双核) |
| 开发环境 | IAR Embedded Workbench 9.40.1 |
| 摄像头 | MT9V03X 灰度数字摄像头（总钻风） |
| 显示屏 | IPS200 并口屏 / 1.8寸 TFT |
| 通信接口 | UART2 (P10_1 TX / P10_0 RX), 115200bps |

## 工程结构

```
my visual processing/
├── code/                     # 用户核心代码
│   ├── image.c/h             # 图像处理主入口（中值滤波/Otsu/二值化/连通域/凸包/形状分类/导航参数/遮盖状态机）
│   ├── car_link.c/h          # 车机串口通信发送端（UART2/115200bps/自定义帧协议/XOR校验）
│   └── car_link_rx.c/h       # 车机串口通信接收端解析库（状态机逐字节解析/超时复位/统计信息）
├── user/                     # 主程序入口
│   ├── main_cm7_0.c          # CM7_0 核主程序（摄像头采集→图像处理→显示叠加→串口发送，完整视觉处理主循环）
│   ├── main_cm7_1.c          # CM7_1 核主程序模板（可扩展第二核并行任务）
│   ├── cm7_0_isr.c           # CM7_0 中断服务（PIT定时器、UART、GPIO外部中断）
│   └── cm7_1_isr.c           # CM7_1 中断服务
├── iar/                      # IAR 工程
│   ├── project_config/       # 工程配置文件（.ewp/.eww/.ewd 双核工程）
│   │   └── settings/         # 调试配置
│   └── icf/                  # 链接脚本（linker_directives_tviibh.icf）
├── .vscode/                  # VS Code 辅助配置
└── .gitignore               # Git 忽略规则（IAR编译产物/烧录文件等）
```

### 双核架构

- **CM7_0**（主核）：运行完整视觉处理流水线，连接摄像头、显示屏，处理图像并通过 UART2 发送导航数据到车控板
- **CM7_1**（副核）：预留扩展核，可运行并行的车控逻辑或辅助计算任务

## 车机通信协议

UART2 串口传输，波特率 115200，自定义帧格式，XOR 校验：

| HEAD | CMD | LEN | PAYLOAD | CHECKSUM | TAIL |
|------|-----|-----|---------|----------|------|
| 0xA5 | 1B  | 1B  | 0~16B   | XOR校验  | 0x5A |

校验规则：`CHECKSUM = CMD ^ LEN ^ PAYLOAD[0] ^ ... ^ PAYLOAD[N]`

命令类型：

| 命令 | 值 | 载荷 | 说明 |
|------|-----|------|------|
| TEST_A | 0x01 | 无 | 链路测试A |
| TEST_B | 0x02 | 无 | 链路测试B |
| NAV | 0x10 | 16字节 | 导航数据 |

导航数据帧载荷结构（小端字节序）：

| 偏移 | 字段 | 类型 | 说明 |
|------|------|------|------|
| 0~1 | dist_center | int16 | V形质心到图像中心的像素距离 |
| 2~5 | angle_center | float32 | V形相对于图像中心的绝对角度(°) |
| 6~7 | dist_circle | int16 | V形质心到最近圆形的像素距离 |
| 8~11 | angle_circle | float32 | 圆形相对于V形开口方向的相对角度(°) |
| 12~15 | valid | int32 | 有效标志 (0/1) |

配套提供的 `car_link_rx.c/h` 接收端解析库与平台无关，仅需在 UART 中断中喂入字节即可自动完成帧解析和校验。

## 许可证

本项目基于 [GPL 3.0](https://www.gnu.org/licenses/gpl-3.0.html) 开源许可证发布。

底层 SEEKFREE CYT4BB 开源库版权归 [成都逐飞科技有限公司](https://seekfree.taobao.com/) 所有，同样基于 GPL 3.0 发布。

## 免责声明

本项目仅供智能车竞赛学习和研究使用。使用者应自行承担硬件连接和调试过程中的风险，作者不对因使用本代码而导致的任何硬件损坏或比赛失利负责。

## 参考链接

- [Infineon Traveo II 官方资料](https://www.infineon.com/cms/en/product/microcontroller/32-bit-traveo-ii-arm-cortex-m4-m7/)
- [SEEKFREE 逐飞科技](https://seekfree.taobao.com/)
- [IAR Embedded Workbench](https://www.iar.com/products/embedded-workbench/)
- [GNU General Public License v3.0](https://www.gnu.org/licenses/gpl-3.0.html)
