# CYT4BB 智能车视觉处理系统

基于 [Infineon Traveo II CYT4BB](https://www.infineon.com/cms/en/product/microcontroller/32-bit-traveo-ii-arm-cortex-m4-m7/) 双核 MCU 的智能车竞赛视觉处理方案，使用 [SEEKFREE（逐飞科技）CYT4BB 开源库](https://seekfree.taobao.com/) 作为底层驱动框架。

## 功能特性

- **图像采集**：MT9V03X 灰度摄像头，120×180 分辨率
- **图像处理流水线**：
  - 中值滤波去噪
  - Otsu 自适应阈值（带三道防线保护）
  - 二值化 + 连通域分析
  - 凸包计算 + 形状分类（圆形 / V形 / 不规则形）
  - 8 区域 ROI 放大重检测（边缘信标补救）
  - 多结果合并去重 + 按距中心排序
- **V形-圆形融合导航**：遮盖状态机、融合记忆坐标导航
- **车机通信**：自定义 UART 帧协议（发送端 + 接收端解析库）
- **显示输出**：IPS200 并口屏幕 / TFT180 SPI 屏幕

## 硬件平台

| 项目 | 说明 |
|------|------|
| 主控芯片 | CYT4BB7 (Cortex-M7 双核) |
| 开发环境 | IAR Embedded Workbench 9.40.1 |
| 摄像头 | MT9V03X 灰度数字摄像头（总钻风） |
| 显示屏 | IPS200 并口屏 / 1.8寸 TFT |
| 通信接口 | UART2, 115200bps |

## 工程结构

```
my visual processing/
├── code/                   # 用户核心代码
│   ├── image.c/h           # 图像处理（二值化→连通域→形状分类→导航）
│   ├── car_link.c/h        # 车机串口通信发送端
│   └── car_link_rx.c/h     # 车机串口通信接收端解析库
├── user/                   # 主程序入口
│   ├── main_cm7_0.c        # CM7_0 核主程序（视觉处理 + 显示）
│   ├── main_cm7_1.c        # CM7_1 核主程序模板
│   ├── cm7_0_isr.c         # CM7_0 中断服务
│   └── cm7_1_isr.c         # CM7_1 中断服务
├── iar/                    # IAR 工程
│   ├── project_config/     # 工程配置文件（.ewp/.eww/.ewd）
│   └── icf/                # 链接脚本（.icf）
└── .vscode/                # VS Code 辅助配置
```

## 图像处理算法

```
摄像头原始图像 (120×180)
  → 中值滤波（去噪）
  → Otsu + 三道防线计算阈值
  → 二值化
  → 连通域分析
  → 凸包计算 → 形状判定 (V形 / 圆形 / 不规则)
  → 8个ROI区域放大2倍重检测（边缘信标）
  → 合并去重（全图 + ROI）
  → 按距中心排序 → 输出识别结果
```

### 形状分类依据

- **圆形**：凸度 ≥ 0.88 且 圆形度 ≤ 1.3
- **V形**：凸度 < 0.88
- **不规则凸体**：凸度 ≥ 0.88 但 圆形度 > 1.3

### 导航参数

识别到的 V 形目标会计算出以下导航信息并通过串口发送给车控端：

- V 形质心到图像中心的距离和角度
- V 形质心到最近圆形的距离和角度
- 目标有效性标志

## 车机通信协议

UART2 串口传输，波特率 115200，自定义帧格式：

| HEAD | CMD | LEN | PAYLOAD | CHECKSUM | TAIL |
|------|-----|-----|---------|----------|------|
| 0xA5 | 1B  | 1B  | 0~16B   | XOR校验  | 0x5A |

命令类型：
- `0x01/0x02`：链路测试命令
- `0x10`：导航数据（角度+距离）

## 许可证

本项目基于 [GPL 3.0](https://www.gnu.org/licenses/gpl-3.0.html) 开源许可证发布。

底层 SEEKFREE CYT4BB 开源库版权归 [成都逐飞科技有限公司](https://seekfree.taobao.com/) 所有，同样基于 GPL 3.0 发布。

## 免责声明

本项目仅供智能车竞赛学习和研究使用。使用者应自行承担硬件连接和调试过程中的风险，作者不对因使用本代码而导致的任何硬件损坏或比赛失利负责。

## 参考链接

- [Infineon Traveo II 官方资料](https://www.infineon.com/cms/en/product/microcontroller/32-bit-traveo-ii-arm-cortex-m4-m7/)
- [SEEKFREE 逐飞科技](https://seekfree.taobao.com/)
- [IAR Embedded Workbench](https://www.iar.com/products/embedded-workbench/)
