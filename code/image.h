#ifndef IMAGE_H
#define IMAGE_H

#include <stdint.h>

/*
摄像头原始图
  → 中值滤波（去噪）
  → Otsu + 三道防线算出阈值
  → 二值化（>阈值变白，≤阈值变黑）
  → 找连通域 → 算凸包 → 判形状(V/圆/不规则)
  → 8个ROI区域放大2倍再走一遍（边缘信标补救）
  → 合并去重（全图结果 + ROI结果）
  → 按距中心排序
  → 输出到外部
*/ 

/* ======================== 图像尺寸定义 ======================== */
#define IMG_H 120
#define IMG_W 180

/* ======================== 识别参数配置 ======================== */
#define MAX_LABELS    30      // 最大连通域数量
#define MIN_AREA      10      // 最小面积过滤（像素）
#define MAX_AREA      1000    // 最大面积过滤（像素）
#define MAX_BOUNDARY  1000    // 单个连通域最大边界点数
#define MAX_HULL      256     // 凸包最大顶点数

/* ======================== 形状分类阈值 ======================== */
#define CONVEXITY_THRESHOLD   0.88f   // 凸度阈值，低于此值判定为V形
#define CIRCULARITY_THRESHOLD 1.3f    // 圆形度阈值，低于此值且凸度高则判定为圆

/* ======================== 全局变量声明 ======================== */
extern uint8_t  img_buf[IMG_H][IMG_W];  // 处理后的图像缓冲区
extern int check;                        // 调试用：当前Otsu阈值 
extern int check1;                       // 调试用：当前Otsu阈值
extern int show_flag;                  // 显示标志位

#define threshold_offset 40  // Otsu 阈值偏移量，正值更严格（更多背景）

#define OTSU_LOWER_BOUND   80  // Otsu 计算出的阈值不得低于此值（防噪声被切为前景）
#define THRESHOLD_MAX_DROP 25   // 阈值相比上一帧最多降 25（防信标消失时阈值骤降）
#define BRIGHT_PIXEL_LEVEL 190  // 灰度 ≥160 算"亮像素"
#define BRIGHT_RATIO_MIN   0.001f

#define ROI_CORNER_W  60    //每个子窗口像素
#define ROI_CORNER_H  30
#define ROI_SCALE      2    //2倍最近临近放大
#define ROI_COUNT      8    //8个ROI窗口
#define ROI_DEDUP_DIST 8    //ROI检测圆形与全图结果的去重距离阈值

#define RADIAL_START       0.25f    //距离中心25%以上开始放宽阈值（覆盖中段圆）
#define RADIAL_CONV_LOOSEN 0.08f    //凸度阈值线性降低
#define RADIAL_CIRC_LOOSEN 0.5f     //圆形度阈值线性放宽
#define V_ANGLE_SMOOTH     0.35f    //V形角度EMA平滑系数(0~1)，越小越稳但越滞后
#define V_ANGLE_MAX_DELTA  40.0f    //V形角度单帧允许最大变化(°)，超过此值视为离群
#define V_SUPPRESS_RADIUS  9       //V形周围抑制圆形距离，防V臂尖误判为圆
#define FUSION_WATCH_ZONE  25      //V-圆距离小于此值时保存融合快照
#define FUSION_TRIGGER_RADIUS 30   //圆消失后V距快照圆心小于此值触发融合记忆导航
#define FUSION_ARRIVED_MARGIN 8    //融合态arrived判定时扩大圆形bbox的像素裕量
#define NAV_CIRCLE_HOLD_FRAMES 3   //V到圆距离消抖：圆消失后保持最后值帧数

/* ======================== 形状类型定义 ======================== */
typedef enum {
    SHAPE_UNKNOWN = 0,   // 未知/边界点不足
    SHAPE_CIRCLE,        // 圆形（凸度高 + 圆形度好）
    SHAPE_V_SHAPE,       // V形/开口形（凸度低，有缺口）
    SHAPE_IRREGULAR      // 不规则凸体（凸度高但不够圆）
} ShapeType;

/* ======================== 连通域结果结构体 ======================== */
typedef struct {
    uint16_t id;              // 编号（按距中心距离排序，1号最近）
    ShapeType type;           // 形状类型
    uint16_t area;            // 面积（像素数）
    uint16_t cx, cy;          // 质心坐标
    uint16_t x1, y1, x2, y2; // 外接矩形（已做边界保护）
    float circularity;        // 圆形度：凸包周长²/(4π×面积)，理想圆=1.0
    float convexity;          // 凸度：面积/凸包面积，理想凸体=1.0
    float angle;              // V形开口方向角度(0-360°)，圆形/不规则形时为-1
} ComponentInfo;

/* ======================== 导航参数结构体 ======================== */
typedef struct {
    int16_t v_to_center_dist;   // V形质心到图像中心的像素距离
    float   v_to_center_angle;  // V形相对于图像中心的角度(°)  0=右 90=上 180=左 270=下
    int16_t v_to_circle_dist;   // V形质心到最近圆形质心的像素距离
    float   v_to_circle_angle;  // 最近圆形相对于V形开口方向的角度(°)  0=开口正前方  逆时针0→360
    int     valid;              // 1=有效(V形存在)  0=无效(未找到V形)
} NavInfo;

/* ======================== 遮盖状态机结构体 ======================== */
typedef struct {
    uint16_t target_cx;         // 目标圆形质心（遮盖时用记忆坐标）
    uint16_t target_cy;
    uint8_t  target_valid;      // 1=有目标  0=无目标
    uint8_t  covered;           // 1=圆形被遮盖(使用记忆)
    uint8_t  arrived;           // 1=V形已到达圆形上方
} CoverageResult;

/* ======================== 函数声明 ======================== */
void Image_Process(const uint8_t* input_gray);
int  Image_GetComponentCount(void);
ComponentInfo Image_GetComponent(int index);
void Image_GetNavInfo(NavInfo *info);
void Image_GetCoverageResult(CoverageResult *out);

/* ======================== 显示接口 ======================== */

// 显示驱动选择：1=IPS200Pro（SPI，控件式），0=IPS200（并口，直接绘制）
#define USE_IPS200PRO  1

#if USE_IPS200PRO
// 创建显示所需的全部控件（image + label），需在 ips200pro_init() 之后调用一次
void Image_DisplayInit(void);
#endif

// 刷新本帧识别结果（图像 + 识别框 + 遮盖状态文字）
// 需在 Image_Process() 之后、同一帧内调用
void Image_DisplayResults(const uint8_t *raw_image);

/* ======================== 显示坐标配置 ======================== */
#define IMG_DISP_X        0
#define IMG_DISP_Y        0
#define IMG_DISP_W        240
#define IMG_DISP_H        180

#define ARRIVED_TEXT_Y    80
#define TARGET_CX_Y       110
#define TARGET_CY_Y       130
#define COVERED_TEXT_Y    150

/* debug 标签坐标（由 main 使用） */
#define KEY_STATE_Y       230
#define SHOW_FLAG_Y       210
#define DEBUG_LABEL_X     16
#define DEBUG_LABEL_W     60
#define DEBUG_LABEL_H     20

#endif // IMAGE_H
