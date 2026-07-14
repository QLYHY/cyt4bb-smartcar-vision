#include "image.h"
#include "zf_common_headfile.h"
#include <math.h>
#include <string.h>

/* ======================== 全局变量 ======================== */
int check = 0;
int check1 = 0;
int show_flag=0;
int error_flag=0;

/* ======================== 静态内存分配 ======================== */
/* 所有大型数组使用 static 分配，避免栈溢出 */
uint8_t  img_buf[IMG_H][IMG_W];          // 图像处理缓冲区（滤波/二值化后）
static uint8_t label_map[IMG_H][IMG_W];  // 连通域标记图（0=未标记，1=已标记）
static ComponentInfo components[MAX_LABELS]; // 识别结果数组
static int component_count = 0;             // 当前识别到的连通域数量

/* 凸包算法用到的静态缓冲区（每次只处理一个连通域，复用即可） */
static int16_t boundary_x[MAX_BOUNDARY];  // 边界点 x 坐标集合
static int16_t boundary_y[MAX_BOUNDARY];  // 边界点 y 坐标集合
static int16_t sorted_idx[MAX_BOUNDARY];  // 排序索引（间接排序，避免移动坐标数据）
static int16_t hull_x[MAX_HULL];         // 凸包顶点 x 坐标
static int16_t hull_y[MAX_HULL];         // 凸包顶点 y 坐标

static uint8_t filtered_img[IMG_H][IMG_W];              //滤波后的图像
static uint8_t full_frame_binary[IMG_H][IMG_W];         //全图二值化结果
static uint8_t morph_temp[IMG_H][IMG_W];                //形态学操作临时缓冲区
static ComponentInfo full_frame_results[MAX_LABELS];    //全图识别结果数组
static int full_frame_count = 0;                        //全图识别到的连通域数量
static ComponentInfo roi_circles[MAX_LABELS];           //ROI窗口检测到的圆形数组
static int roi_circle_count = 0;                        //ROI窗口检测到的圆形数量

/* ======================== 图像预处理函数 ======================== */

/**
 * @brief  3x3 中值滤波，去除椒盐噪声
 *         对每个像素取 3x3 邻域的中值，结果写入临时数组后拷贝回 img_buf
 *         边缘像素（第0行/列和最后一行/列）不处理
 */
static void median_filter(void) {
    uint8_t window[9];
    static uint8_t temp_img[IMG_H][IMG_W];

    for (int y = 1; y < IMG_H - 1; y++) {
        for (int x = 1; x < IMG_W - 1; x++) {
            /* 收集 3x3 邻域 */
            int k = 0;
            for (int dy = -1; dy <= 1; dy++) {
                for (int dx = -1; dx <= 1; dx++) {
                    window[k++] = img_buf[y + dy][x + dx];
                }
            }
            /* 冒泡排序取中值（第5个元素，索引4） */
            for (int i = 0; i < 5; i++) {
                for (int j = i + 1; j < 9; j++) {
                    if (window[i] > window[j]) {
                        uint8_t t = window[i]; window[i] = window[j]; window[j] = t;
                    }
                }
            }
            temp_img[y][x] = window[4];
        }
    }
    memcpy(img_buf, temp_img, IMG_H * IMG_W);
}

static uint8_t last_valid_threshold = 128;

/**
 * @brief  大津法（Otsu）自动计算二值化阈值
 *         遍历所有灰度级，最大化前景/背景的类间方差
 * @return 最佳分割阈值，如果图像均匀则返回128
 */
static uint8_t get_otsu_threshold(void) {
    uint32_t hist[256] = {0};

    /* 统计灰度直方图 */
    for (int i = 0; i < IMG_H * IMG_W; i++) {
        hist[((uint8_t*)img_buf)[i]]++;
    }

    float total = IMG_H * IMG_W;
    float sum = 0;
    for (int i = 0; i < 256; i++) sum += (float)i * hist[i];

    float sumB = 0, wB = 0, max_var = 0;
    uint8_t threshold = 128;

    /* 遍历所有可能的阈值，找最大类间方差 */
    for (int i = 0; i < 256; i++) {
        wB += hist[i];
        if (wB == 0) continue;       // 背景为空，跳过
        float wF = total - wB;
        if (wF == 0) break;          // 前景为空，后续无需计算
        sumB += (float)i * hist[i];
        float mB = sumB / wB;        // 背景平均灰度
        float mF = (sum - sumB) / wF; // 前景平均灰度
        float var = wB * wF * (mB - mF) * (mB - mF); // 类间方差
        if (var > max_var) {
            max_var = var;
            threshold = (uint8_t)i;
        }
    }
    return threshold;
}

/**
 * @brief  鲁棒阈值：三道防线防止 Otsu 在无信标场景下崩盘
 *         1. 亮区占比 <0.1% → 无信标，复用上帧有效阈值
 *         2. Otsu < OTSU_LOWER_BOUND → 强制拉到下界
 *         3. 帧间降幅 > THRESHOLD_MAX_DROP → 限幅平滑
 */
static uint8_t get_robust_threshold(void) {
    uint8_t otsu = get_otsu_threshold();

    uint32_t bright_count = 0;
    for (int i = 0; i < IMG_H * IMG_W; i++) {
        if (((uint8_t*)img_buf)[i] >= BRIGHT_PIXEL_LEVEL) {
            bright_count++;
        }
    }

    if ((float)bright_count / (IMG_H * IMG_W) < BRIGHT_RATIO_MIN) {
        return last_valid_threshold;
    }

    if (otsu < OTSU_LOWER_BOUND) {
        otsu = OTSU_LOWER_BOUND;
    }

    int delta = (int)otsu - (int)last_valid_threshold;
    if (delta < -THRESHOLD_MAX_DROP) {
        otsu = last_valid_threshold - THRESHOLD_MAX_DROP;
    }
    if (delta < -THRESHOLD_MAX_DROP&&otsu < OTSU_LOWER_BOUND) {
        otsu = last_valid_threshold - THRESHOLD_MAX_DROP;
        error_flag=1;
    }

    last_valid_threshold = otsu;
    return otsu;
}

/* ======================== 凸包算法函数 ======================== */

/**
 * @brief  二维叉积 (B-A) × (C-A)
 *         >0 表示 A→B→C 左转，<0 右转，=0 共线
 *         使用 int32_t 避免坐标相乘溢出
 */
static int32_t cross2d(int16_t ax, int16_t ay, int16_t bx, int16_t by, int16_t cx, int16_t cy) {
    return (int32_t)(bx - ax) * (cy - ay) - (int32_t)(by - ay) * (cx - ax);
}

/**
 * @brief  对边界点按 (x, y) 升序建立排序索引
 *         使用插入排序（边界点通常 < 200，插入排序足够高效）
 *         通过 sorted_idx[] 间接排序，不移动 boundary_x/y 中的原始数据
 * @param  n  边界点数量
 */
static void sort_boundary_indices(int n) {
    for (int i = 0; i < n; i++) sorted_idx[i] = i;
    for (int i = 1; i < n; i++) {
        int16_t key = sorted_idx[i];
        int j = i - 1;
        while (j >= 0) {
            int16_t sj = sorted_idx[j];
            /* 先比 x，x 相同比 y */
            if (boundary_x[sj] > boundary_x[key] ||
                (boundary_x[sj] == boundary_x[key] && boundary_y[sj] > boundary_y[key])) {
                sorted_idx[j + 1] = sj;
                j--;
            } else {
                break;
            }
        }
        sorted_idx[j + 1] = key;
    }
}

/**
 * @brief  Andrew's Monotone Chain 凸包算法
 *         时间复杂度 O(n log n)（排序占主导），扫描部分 O(n)
 *         输入：boundary_x/y[] 和 sorted_idx[]（已排序）
 *         输出：hull_x/y[]，返回凸包顶点数
 * @param  n  边界点数量
 * @return 凸包顶点数（≥3），若点数不足返回0
 */
static int convex_hull(int n) {
    if (n < 3) return 0;
    int hull_count = 0;

    /* 构建下凸包：从左到右扫描，维护左转性质 */
    for (int i = 0; i < n; i++) {
        int idx = sorted_idx[i];
        while (hull_count >= 2 &&
               cross2d(hull_x[hull_count-2], hull_y[hull_count-2],
                       hull_x[hull_count-1], hull_y[hull_count-1],
                       boundary_x[idx], boundary_y[idx]) <= 0) {
            hull_count--;  // 右转或共线，弹出栈顶
        }
        hull_x[hull_count] = boundary_x[idx];
        hull_y[hull_count] = boundary_y[idx];
        hull_count++;
    }

    /* 构建上凸包：从右到左扫描，起点从下凸包倒数第二个点开始 */
    int lower_size = hull_count + 1;
    for (int i = n - 2; i >= 0; i--) {
        int idx = sorted_idx[i];
        while (hull_count >= lower_size &&
               cross2d(hull_x[hull_count-2], hull_y[hull_count-2],
                       hull_x[hull_count-1], hull_y[hull_count-1],
                       boundary_x[idx], boundary_y[idx]) <= 0) {
            hull_count--;
        }
        hull_x[hull_count] = boundary_x[idx];
        hull_y[hull_count] = boundary_y[idx];
        hull_count++;
    }

    /* 去掉末尾与起点重复的顶点 */
    if (hull_count > 1) hull_count--;
    return hull_count;
}

/* ======================== 凸包特征计算函数 ======================== */

/**
 * @brief  Shoelace（鞋带）公式计算多边形面积
 *         返回面积的2倍（避免除2带来的精度损失，调用者按需 ×0.5）
 * @param  px, py  多边形顶点坐标数组
 * @param  n       顶点数
 * @return 面积的2倍（始终为正数）
 */
static float polygon_area2(const int16_t *px, const int16_t *py, int n) {
    float area = 0;
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        area += (float)px[i] * py[j] - (float)px[j] * py[i];
    }
    return area < 0 ? -area : area;
}

/**
 * @brief  计算凸包周长
 *         逐边累加欧几里得距离
 * @param  px, py  凸包顶点坐标数组
 * @param  n       顶点数
 * @return 周长（像素单位）
 */
static float hull_perimeter(const int16_t *px, const int16_t *py, int n) {
    float peri = 0;
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        float dx = (float)(px[j] - px[i]);
        float dy = (float)(py[j] - py[i]);
        peri += sqrtf(dx * dx + dy * dy);
    }
    return peri;
}

/**
 * @brief  凸缺陷分析：基于最大角度间隙的开口方向检测
 *
 *         原理：从质心观察凸包顶点的角度分布，V形开口方向没有凸包顶点，
 *         形成最大的角度间隙。间隙的中点方向即为开口方向。
 *
 *         为什么缺陷深度法对宽V形（120°）不可用：
 *         V形凸包是三角形，三条边为桥接边（跨开口）和两条臂边。
 *         臂边的对侧是另一条臂的边界点，距离远 → 缺陷深度大；
 *         桥接边的对侧是V形底部内点，距离近 → 缺陷深度小。
 *         120°V形中臂边缺陷深度 > 桥接边缺陷深度，算法选错边，
 *         弧端点在两臂之间跳变，方向在两个尖端之间来回跳。
 *
 *         最大角度间隙法的优势：
 *         - 不依赖缺陷深度，彻底避免臂边深度大于桥接边的问题
 *         - 间隙大小由V形几何结构决定，对像素化噪声不敏感
 *         - 凸包顶点由整体结构决定，角度分布稳定
 *         - 算法简单，计算量小（只需算角度和排序）
 *
 * @param  hull_n  凸包顶点数
 * @param  cx, cy  连通域质心坐标
 * @param  boundary_count  边界点数量（本方法未使用，保留接口兼容）
 * @return 开口方向角度(0-360°)，无显著开口时返回 -1
 *         0°=右, 90°=上, 180°=左, 270°=下
 */
static float find_defect_direction(int hull_n, float cx, float cy, int boundary_count) {
    (void)boundary_count;  // 本方法不使用边界点

    if (hull_n < 3) return -1.0f;

    /* 第一步：计算每个凸包顶点相对于质心的角度 */
    float angles[MAX_HULL];
    for (int i = 0; i < hull_n; i++) {
        float dx = (float)hull_x[i] - cx;
        float dy = (float)hull_y[i] - cy;
        /* 图像坐标系 y 轴向下，取反使角度符合数学惯例（逆时针） */
        angles[i] = atan2f(-dy, dx) * 180.0f / 3.14159265f;
        if (angles[i] < 0) angles[i] += 360.0f;
    }

    /* 第二步：角度排序（升序），使用选择排序（MAX_HULL ≤ 256，足够高效） */
    for (int i = 0; i < hull_n - 1; i++) {
        int min_idx = i;
        for (int j = i + 1; j < hull_n; j++) {
            if (angles[j] < angles[min_idx]) min_idx = j;
        }
        if (min_idx != i) {
            float t = angles[i]; angles[i] = angles[min_idx]; angles[min_idx] = t;
        }
    }

    /* 第三步：找最大角度间隙
     * 相邻两个角度之差即为间隙，最后一个到第一个需跨 360°
     * V形开口方向没有凸包顶点，所以间隙最大 */
    float max_gap = 0;
    float gap_mid = 0;

    for (int i = 0; i < hull_n; i++) {
        int j = (i + 1) % hull_n;
        /* 下一个角度（跨越 360° 时加 360） */
        float next_angle = (j == 0) ? (angles[0] + 360.0f) : angles[j];
        float gap = next_angle - angles[i];

        if (gap > max_gap) {
            max_gap = gap;
            gap_mid = angles[i] + gap * 0.5f;
            if (gap_mid >= 360.0f) gap_mid -= 360.0f;
        }
    }

    /* 最大间隙 < 90°，认为没有显著开口（圆形/不规则形的间隙通常 < 60°） */
    if (max_gap < 90.0f) return -1.0f;

    return gap_mid;
}

/* ======================== 连通域分析函数 ======================== */

/**
 * @brief  按质心到图像中心的距离排序连通域（近→远），并重新编号
 *         1号 = 离中心最近的目标，2号次近...
 */
static void sort_by_distance(void) {
    int center_x = IMG_W / 2;
    int center_y = IMG_H / 2;

    /* 选择排序（MAX_LABELS ≤ 30，足够高效） */
    for (int i = 0; i < component_count - 1; i++) {
        int min_idx = i;
        int32_t min_dist = (int32_t)(components[i].cx - center_x) * (components[i].cx - center_x)
                         + (int32_t)(components[i].cy - center_y) * (components[i].cy - center_y);
        for (int j = i + 1; j < component_count; j++) {
            int32_t dist = (int32_t)(components[j].cx - center_x) * (components[j].cx - center_x)
                         + (int32_t)(components[j].cy - center_y) * (components[j].cy - center_y);
            if (dist < min_dist) {
                min_dist = dist;
                min_idx = j;
            }
        }
        if (min_idx != i) {
            ComponentInfo tmp = components[i];
            components[i] = components[min_idx];
            components[min_idx] = tmp;
        }
    }

    /* 重新编号 */
    for (int i = 0; i < component_count; i++) {
        components[i].id = (uint16_t)(i + 1);
    }
}

/**
 * @brief  连通域标记 + 边界点提取 + 凸包分析 + 形状分类
 *         完整的处理流水线：
 *         1. DFS 遍历每个连通域，记录面积、质心、外接矩形、边界点
 *         2. 对边界点排序后计算凸包
 *         3. 由凸包计算圆形度、凸度
 *         4. 凸缺陷分析得到V形开口方向
 *         5. 基于凸度和圆形度进行形状分类
 *         6. 按距中心距离排序并编号
 */
static void label_and_analyze(void) {
    static int16_t stack_x[IMG_H * IMG_W];  // DFS 栈（x坐标）
    static int16_t stack_y[IMG_H * IMG_W];  // DFS 栈（y坐标）

    memset(label_map, 0, sizeof(label_map));
    component_count = 0;

    for (int y = 1; y < IMG_H - 1; y++) {
        for (int x = 1; x < IMG_W - 1; x++) {
            /* 找到未标记的前景像素，开始新的连通域 */
            if (img_buf[y][x] == 255 && label_map[y][x] == 0) {
                if (component_count >= MAX_LABELS) goto done;

                /* ---- DFS 遍历连通域 ---- */
                int top = 0;
                stack_x[top] = x; stack_y[top] = y;
                label_map[y][x] = 1;

                uint16_t x1 = x, x2 = x, y1 = y, y2 = y;  // 外接矩形
                uint16_t area = 0;
                int32_t sum_x = 0, sum_y = 0;  // 质心累加
                int boundary_count = 0;          // 边界点计数

                while (top >= 0) {
                    int cx = stack_x[top];
                    int cy = stack_y[top--];
                    area++;
                    sum_x += cx;
                    sum_y += cy;

                    /* 更新外接矩形 */
                    if (cx < x1) x1 = (uint16_t)cx;
                    if (cx > x2) x2 = (uint16_t)cx;
                    if (cy < y1) y1 = (uint16_t)cy;
                    if (cy > y2) y2 = (uint16_t)cy;

                    /* 4邻域搜索 + 边界点判断 */
                    int is_boundary = 0;
                    int dx[] = {0, 0, -1, 1}, dy[] = {-1, 1, 0, 0};
                    for (int k = 0; k < 4; k++) {
                        int nx = cx + dx[k], ny = cy + dy[k];
                        if (nx >= 0 && nx < IMG_W && ny >= 0 && ny < IMG_H) {
                            if (img_buf[ny][nx] == 255 && label_map[ny][nx] == 0) {
                                label_map[ny][nx] = 1;
                                stack_x[++top] = (int16_t)nx;
                                stack_y[top] = (int16_t)ny;
                            } else if (img_buf[ny][nx] == 0) {
                                is_boundary = 1;  // 与背景相邻 → 边界点
                            }
                        }
                    }

                    /* 记录边界点坐标 */
                    if (is_boundary && boundary_count < MAX_BOUNDARY) {
                        boundary_x[boundary_count] = (int16_t)cx;
                        boundary_y[boundary_count] = (int16_t)cy;
                        boundary_count++;
                    }
                }

                /* ---- 面积过滤 ---- */
                if (area < MIN_AREA || area > MAX_AREA) continue;

                /* ---- 填充基本信息 ---- */
                ComponentInfo *c = &components[component_count];
                c->area = area;
                c->cx = (uint16_t)(sum_x / area);
                c->cy = (uint16_t)(sum_y / area);

                /* 外接矩形边界保护：确保不超出图像范围 */
                c->x1 = (x1 > 0) ? x1 : 0;
                c->y1 = (y1 > 0) ? y1 : 0;
                c->x2 = (x2 < IMG_W - 1) ? x2 : (IMG_W - 1);
                c->y2 = (y2 < IMG_H - 1) ? y2 : (IMG_H - 1);

                /* ---- 凸包分析（边界点不足3个则跳过） ---- */
                if (boundary_count < 3) {
                    c->type = SHAPE_UNKNOWN;
                    c->circularity = 0;
                    c->convexity = 1.0f;
                    c->angle = -1.0f;
                    component_count++;
                    continue;
                }

                /* 排序边界点并计算凸包 */
                sort_boundary_indices(boundary_count);
                int hull_n = convex_hull(boundary_count);

                if (hull_n < 3) {
                    c->type = SHAPE_UNKNOWN;
                    c->circularity = 0;
                    c->convexity = 1.0f;
                    c->angle = -1.0f;
                    component_count++;
                    continue;
                }

                /* ---- 计算凸包特征 ---- */
                float hull_area = polygon_area2(hull_x, hull_y, hull_n) * 0.5f;
                float hull_peri = hull_perimeter(hull_x, hull_y, hull_n);

                /* 圆形度 = 凸包周长² / (4π × 面积)，理想圆 = 1.0 */
                c->circularity = (hull_peri * hull_peri) / (12.566f * (float)area);

                /* 凸度 = 面积 / 凸包面积，理想凸体 = 1.0 */
                c->convexity = (hull_area > 1.0f) ? (float)area / hull_area : 1.0f;

                /* ---- 凸缺陷方向分析 ---- */
                float defect_angle = find_defect_direction(hull_n, (float)c->cx, (float)c->cy, boundary_count);

                /* 径向自适应参数：信标离图像中心越远，畸变越大 → 放宽圆形判定阈值 */
                float cx_f = (float)c->cx;
                float cy_f = (float)c->cy;
                float center_x = IMG_W * 0.5f;
                float center_y = IMG_H * 0.5f;
                float max_dist = sqrtf(center_x * center_x + center_y * center_y);
                float dist = sqrtf((cx_f - center_x) * (cx_f - center_x) + (cy_f - center_y) * (cy_f - center_y));
                float radial = dist / max_dist;

                float conv_thresh = CONVEXITY_THRESHOLD;
                float circ_thresh = CIRCULARITY_THRESHOLD;

                if (radial > RADIAL_START) {
                    float factor = (radial - RADIAL_START) / (1.0f - RADIAL_START);
                    conv_thresh -= RADIAL_CONV_LOOSEN * factor;
                    circ_thresh += RADIAL_CIRC_LOOSEN * factor;
                }

                if (c->convexity > conv_thresh) {
                    if (c->circularity < circ_thresh) {
                        c->type = SHAPE_CIRCLE;
                    } else {
                        c->type = SHAPE_IRREGULAR;
                    }
                    c->angle = -1.0f;
                } else {
                    c->type = SHAPE_V_SHAPE;
                    c->angle = (defect_angle >= 0) ? defect_angle : 0;
                }

                component_count++;
            }
        }
    }

    /* 按距中心距离排序并重新编号 */
done:
    sort_by_distance();
}

/* ======================== 形态学函数 ======================== */

/**
 * @brief  3×3 形态学闭运算（膨胀 → 腐蚀），迭代2次
 *         用于修复二值图中前景边缘断裂/细小孔洞：先膨胀填缝，再腐蚀还原尺寸
 *         迭代2次可桥接 2px 缝隙，且比单次大核更受控
 *         缓冲区 morph_temp 静态分配，零栈开销
 */
static void morph_close(void) {
    for (int iter = 0; iter < 2; iter++) {
        /* 膨胀：前景(255)填充到相邻背景(0) */
        memset(morph_temp, 0, IMG_H * IMG_W);
        for (int y = 1; y < IMG_H - 1; y++) {
            for (int x = 1; x < IMG_W - 1; x++) {
                uint8_t hit = 0;
                for (int dy = -1; dy <= 1 && !hit; dy++) {
                    for (int dx = -1; dx <= 1 && !hit; dx++) {
                        if (img_buf[y + dy][x + dx] == 255) hit = 255;
                    }
                }
                morph_temp[y][x] = hit;
            }
        }
        /* 腐蚀：消除膨胀造成的毛刺，恢复目标原始尺寸 */
        for (int y = 1; y < IMG_H - 1; y++) {
            for (int x = 1; x < IMG_W - 1; x++) {
                uint8_t miss = 255;
                for (int dy = -1; dy <= 1 && miss; dy++) {
                    for (int dx = -1; dx <= 1 && miss; dx++) {
                        if (morph_temp[y + dy][x + dx] == 0) miss = 0;
                    }
                }
                img_buf[y][x] = miss;
            }
        }
    }
}

/* ======================== 对外接口函数 ======================== */

/**
 * @brief  图像处理主入口
 *         流水线：拷贝→中值滤波→鲁棒Otsu→二值化→闭运算→连通域+凸包+分类(全图)
 *                ↓ 保存全图结果
 *                →8个ROI提取(60×30)→2x最近邻→复用全图阈值二值化→连通域+凸包
 *                ↓ 只取圆形→坐标映射回原图
 *                →合并去重→还原全图二值化→排序
 * @param  input_gray  摄像头原始灰度图（IMG_H × IMG_W 字节）
 */
void Image_Process(const uint8_t* input_gray) {
    /* === 阶段1：全图预处理 === */
    memcpy(img_buf, input_gray, IMG_H * IMG_W);
    median_filter();
    memcpy(filtered_img, img_buf, IMG_H * IMG_W);

    /* === 阶段2：鲁棒阈值二值化 === */
    int threshold = (int)get_robust_threshold() + threshold_offset;
    if (threshold > 255) threshold = 255;
    check = threshold;

    for (int i = 0; i < IMG_H * IMG_W; i++) {
        ((uint8_t*)img_buf)[i] = (((uint8_t*)img_buf)[i] > threshold) ? 255 : 0;
    }

    /* 闭运算：修复二值图中V形边缘断裂，3×3膨胀→腐蚀，1~2像素宽的缝隙可被桥接 */
    //morph_close();

    /* === 阶段3：全图连通域+凸包+分类 === */
    label_and_analyze();

    memcpy(full_frame_binary, img_buf, IMG_H * IMG_W);
    full_frame_count = component_count;
    memcpy(full_frame_results, components, full_frame_count * sizeof(ComponentInfo));

    /* === 阶段4：8个ROI边缘放大检测（四角+四边中点，60×30 → 120×60） === */

    static const uint8_t roi_x[ROI_COUNT] = {0, 60, 120, 0, 120, 0, 60, 120};
    static const uint8_t roi_y[ROI_COUNT] = {0, 0, 0, 45, 45, 90, 90, 90};

    roi_circle_count = 0;

    for (int r = 0; r < ROI_COUNT; r++) {
        /* 快速预检：ROI区域最亮像素低于原始Otsu阈值 → 无信标 → 跳过整个ROI */
        uint8_t max_pixel = 0;
        for (int y = 0; y < ROI_CORNER_H; y++) {
            for (int x = 0; x < ROI_CORNER_W; x++) {
                uint8_t p = filtered_img[roi_y[r] + y][roi_x[r] + x];
                if (p > max_pixel) max_pixel = p;
            }
        }
        if ((int)max_pixel < threshold - threshold_offset) {
            continue;
        }

        memset(img_buf, 0, IMG_H * IMG_W);

        /* 从滤波后全图提取ROI区域像素 → 2x最近邻放大到img_buf左上角 */
        int roi_scaled_h = ROI_CORNER_H * ROI_SCALE;
        int roi_scaled_w = ROI_CORNER_W * ROI_SCALE;

        for (int y = 0; y < ROI_CORNER_H; y++) {
            for (int x = 0; x < ROI_CORNER_W; x++) {
                uint8_t p = filtered_img[roi_y[r] + y][roi_x[r] + x];
                int dy = y * ROI_SCALE;
                int dx = x * ROI_SCALE;
                img_buf[dy][dx] = p;
                img_buf[dy][dx + 1] = p;
                img_buf[dy + 1][dx] = p;
                img_buf[dy + 1][dx + 1] = p;
            }
        }

        /* 复用全图阈值进行二值化，同一帧光照不变 */
        for (int y = 0; y < roi_scaled_h; y++) {
            for (int x = 0; x < roi_scaled_w; x++) {
                img_buf[y][x] = (img_buf[y][x] > threshold) ? 255 : 0;
            }
        }

        label_and_analyze();

        /* 只取圆形，坐标从2x放大空间映射回原图空间 */
        for (int j = 0; j < component_count && roi_circle_count < MAX_LABELS; j++) {
            if (components[j].type == SHAPE_CIRCLE) {
                ComponentInfo *rc = &roi_circles[roi_circle_count];
                *rc = components[j];
                rc->cx = (uint16_t)(rc->cx / ROI_SCALE + roi_x[r]);
                rc->cy = (uint16_t)(rc->cy / ROI_SCALE + roi_y[r]);
                rc->area = (uint16_t)(rc->area / (ROI_SCALE * ROI_SCALE));
                rc->x1 = (uint16_t)(rc->x1 / ROI_SCALE + roi_x[r]);
                rc->y1 = (uint16_t)(rc->y1 / ROI_SCALE + roi_y[r]);
                rc->x2 = (uint16_t)(rc->x2 / ROI_SCALE + roi_x[r]);
                rc->y2 = (uint16_t)(rc->y2 / ROI_SCALE + roi_y[r]);
                roi_circle_count++;
            }
        }
    }

    /* === 阶段5：合并去重+排序+还原全图二值化 === */

    /* 合并：全图结果打底 → ROI圆形按距离去重（≤8像素→替换，>8像素→新增） */
    component_count = full_frame_count;
    memcpy(components, full_frame_results, full_frame_count * sizeof(ComponentInfo));

    for (int i = 0; i < roi_circle_count; i++) {
        ComponentInfo *rc = &roi_circles[i];
        int dup = 0;
        for (int j = 0; j < component_count; j++) {
            if (components[j].type == SHAPE_CIRCLE) {
                int dx = (int)rc->cx - (int)components[j].cx;
                int dy = (int)rc->cy - (int)components[j].cy;
                if (dx * dx + dy * dy < ROI_DEDUP_DIST * ROI_DEDUP_DIST) {
                    components[j] = *rc;
                    dup = 1;
                    break;
                }
            }
        }
        if (!dup && component_count < MAX_LABELS) {
            components[component_count++] = *rc;
        }
    }

    /* V形邻近圆形抑制：V存在时删除距V质心<V_SUPPRESS_RADIUS的圆形（防V臂尖误判为圆） */
    {
        ComponentInfo *v = NULL;
        for (int i = 0; i < component_count; i++) {
            if (components[i].type == SHAPE_V_SHAPE) { v = &components[i]; break; }
        }
        if (v) {
            int keep = 0;
            for (int i = 0; i < component_count; i++) {
                if (components[i].type == SHAPE_CIRCLE) {
                    int dx = (int)components[i].cx - (int)v->cx;
                    int dy = (int)components[i].cy - (int)v->cy;
                    if (dx * dx + dy * dy < V_SUPPRESS_RADIUS * V_SUPPRESS_RADIUS)
                        continue;
                }
                if (keep != i) components[keep] = components[i];
                keep++;
            }
            component_count = keep;
        }
    }

    sort_by_distance();

    memcpy(img_buf, full_frame_binary, IMG_H * IMG_W);
}

/**
 * @brief  获取当前识别到的连通域数量
 * @return 连通域数量（0 ~ MAX_LABELS）
 */
int Image_GetComponentCount(void) {
    return component_count;
}

/**
 * @brief  获取指定索引的连通域信息
 * @param  index  索引（0 ~ component_count-1），按距中心距离排序
 * @return 连通域信息结构体，索引越界则返回全零结构体
 */
ComponentInfo Image_GetComponent(int index) {
    if (index >= 0 && index < component_count) {
        return components[index];
    }
    ComponentInfo empty = {0};
    return empty;
}

/**
 * @brief  获取导航参数：V形到图像中心的距离和角度，以及V形到最近圆形的距离和角度
 *         坐标系：y轴向上为正
 *           v_to_center_angle: 绝对角度，0°=右 90°=上 180°=左 270°=下
 *           v_to_circle_angle: 相对V形开口方向的角度，正值=开口左侧，负值=开口右侧
 * @param  info  输出结构体，valid=0表示未找到V形
 */
void Image_GetNavInfo(NavInfo *info) {
    info->valid = 0;
    info->v_to_center_dist = 0;
    info->v_to_center_angle = 0.0f;
    info->v_to_circle_dist = 0;
    info->v_to_circle_angle = 0.0f;

    /* 查找V形（每个连通域最多一个V形） */
    ComponentInfo *v_shape = NULL;
    for (int i = 0; i < component_count; i++) {
        if (components[i].type == SHAPE_V_SHAPE) {
            v_shape = &components[i];
            break;
        }
    }
    if (v_shape == NULL) return;

    /* V形角度两级滤波防突变：硬限幅除离群 + EMA 平滑小抖动 */
    {
        static float smooth_angle = -1.0f;
        float raw = v_shape->angle;
        if (smooth_angle < 0.0f) {
            smooth_angle = raw;
        } else {
            float diff = raw - smooth_angle;
            if (diff > 180.0f)  diff -= 360.0f;
            if (diff < -180.0f) diff += 360.0f;
            /* 硬限幅：单帧 diff 过大→判别为离群值 → 裁剪到允许范围 */
            if (diff > V_ANGLE_MAX_DELTA)  diff = V_ANGLE_MAX_DELTA;
            if (diff < -V_ANGLE_MAX_DELTA) diff = -V_ANGLE_MAX_DELTA;
            smooth_angle += diff * V_ANGLE_SMOOTH;
            if (smooth_angle >= 360.0f) smooth_angle -= 360.0f;
            if (smooth_angle < 0.0f)    smooth_angle += 360.0f;
        }
        v_shape->angle = smooth_angle;
    }

    float vx = (float)v_shape->cx;
    float vy = (float)v_shape->cy;
    float cx = IMG_W * 0.5f;
    float cy = IMG_H * 0.5f;

    /* V形到图像中心：dy = cy - vy 将图像y轴(向下)转换为数学y轴(向上) */
    float dx = vx - cx;
    float dy = cy - vy;
    info->v_to_center_dist = (int16_t)sqrtf(dx * dx + dy * dy);
    info->v_to_center_angle = atan2f(dy, dx) * 180.0f / 3.14159265f;
    if (info->v_to_center_angle < 0.0f) info->v_to_center_angle += 360.0f;

    /* 遍历所有圆形，找出距V形质心最近的一个 */
    ComponentInfo *nearest_circle = NULL;
    int32_t min_dist2 = 0x7FFFFFFF;
    for (int i = 0; i < component_count; i++) {
        if (components[i].type == SHAPE_CIRCLE) {
            int32_t ddx = (int32_t)components[i].cx - (int32_t)v_shape->cx;
            int32_t ddy = (int32_t)components[i].cy - (int32_t)v_shape->cy;
            int32_t dist2 = ddx * ddx + ddy * ddy;
            if (dist2 < min_dist2) {
                min_dist2 = dist2;
                nearest_circle = &components[i];
            }
        }
    }

    /* V到圆距离消抖：圆消失后保持最后值 NAV_CIRCLE_HOLD_FRAMES 帧 */
    {
        static int16_t hold_dist = 0;
        static float   hold_angle = 0.0f;
        static uint8_t hold_remain = 0;

        if (nearest_circle != NULL) {
            float ddx = (float)((int32_t)nearest_circle->cx - (int32_t)v_shape->cx);
            float ddy = (float)((int32_t)v_shape->cy - (int32_t)nearest_circle->cy);
            info->v_to_circle_dist = (int16_t)sqrtf(ddx * ddx + ddy * ddy);

            float abs_angle = atan2f(ddy, ddx) * 180.0f / 3.14159265f;
            if (abs_angle < 0.0f) abs_angle += 360.0f;
            float rel_angle = abs_angle - v_shape->angle;
            if (rel_angle < 0.0f) rel_angle += 360.0f;
            info->v_to_circle_angle = rel_angle;

            hold_dist = info->v_to_circle_dist;
            hold_angle = info->v_to_circle_angle;
            hold_remain = NAV_CIRCLE_HOLD_FRAMES;
        } else if (hold_remain > 0) {
            info->v_to_circle_dist = hold_dist;
            info->v_to_circle_angle = hold_angle;
            hold_remain--;
        }
    }

    info->valid = 1;
}

/* ======================== 遮盖状态机 ======================== */

#define COVERAGE_DIST    40
#define ARRIVAL_FRAMES   3

static uint16_t circle_mem_cx, circle_mem_cy;
static uint16_t circle_mem_x1, circle_mem_y1, circle_mem_x2, circle_mem_y2;
static uint8_t  circle_mem_valid;
static uint8_t  arrival_frames;

/* 融合快照：V接近圆时保存，融合后凭记忆导航 */
static uint8_t  fusion_snap_valid;
static uint16_t fusion_snap_v_cx, fusion_snap_v_cy;
static uint16_t fusion_snap_c_cx, fusion_snap_c_cy;
static uint16_t fusion_snap_c_x1, fusion_snap_c_y1, fusion_snap_c_x2, fusion_snap_c_y2;
static uint8_t  fusion_arrival_frames;

/**
 * @brief  遮盖状态机 + 融合快照：圆形被车体遮住或V-圆融合时，用记忆位置继续导航
 *         状态转移：
 *           NORMAL → 圆形可见，更新circle_mem，V-圆<FUSION_WATCH_ZONE时保存融合快照
 *           FUSION  → 圆形消失 + 有融合快照 + V距快照圆<FUSION_TRIGGER_RADIUS → 用快照导航
 *           COVERED → 圆形消失 + V距circle_mem<COVERAGE_DIST → 遮盖模式
 *           ARRIVED → V进入记忆外接矩形 + 连续 ARRIVAL_FRAMES 帧 → 判定到达
 * @param  out  输出：目标坐标 + 状态标志
 */
void Image_GetCoverageResult(CoverageResult *out) {
    out->target_valid = 0;
    out->covered = 0;
    out->arrived = 0;
    out->target_cx = 0;
    out->target_cy = 0;

    uint16_t v_cx = 0, v_cy = 0;
    uint8_t  v_found = 0;
    int      circle_idx = -1;
    int32_t  min_d2 = 0x7FFFFFFF;

    for (int i = 0; i < component_count; i++) {
        if (components[i].type == SHAPE_V_SHAPE) {
            v_cx = components[i].cx;
            v_cy = components[i].cy;
            v_found = 1;
        }
    }
    if (!v_found) return;

    for (int i = 0; i < component_count; i++) {
        if (components[i].type == SHAPE_CIRCLE) {
            int32_t dx = (int32_t)components[i].cx - v_cx;
            int32_t dy = (int32_t)components[i].cy - v_cy;
            int32_t d2 = dx * dx + dy * dy;
            if (d2 < min_d2) {
                min_d2 = d2;
                circle_idx = i;
            }
        }
    }

    if (circle_idx >= 0) {
        /* ---- 圆形可见：正常模式 ---- */
        out->target_cx = components[circle_idx].cx;
        out->target_cy = components[circle_idx].cy;
        out->target_valid = 1;

        circle_mem_cx = components[circle_idx].cx;
        circle_mem_cy = components[circle_idx].cy;
        circle_mem_x1 = components[circle_idx].x1;
        circle_mem_y1 = components[circle_idx].y1;
        circle_mem_x2 = components[circle_idx].x2;
        circle_mem_y2 = components[circle_idx].y2;
        circle_mem_valid = 1;
        arrival_frames = 0;

        /* V-圆接近时保存融合快照（圆还在，尚未融合） */
        if (min_d2 < FUSION_WATCH_ZONE * FUSION_WATCH_ZONE) {
            fusion_snap_v_cx = v_cx;
            fusion_snap_v_cy = v_cy;
            fusion_snap_c_cx = components[circle_idx].cx;
            fusion_snap_c_cy = components[circle_idx].cy;
            fusion_snap_c_x1 = components[circle_idx].x1;
            fusion_snap_c_y1 = components[circle_idx].y1;
            fusion_snap_c_x2 = components[circle_idx].x2;
            fusion_snap_c_y2 = components[circle_idx].y2;
            fusion_snap_valid = 1;
            fusion_arrival_frames = 0;
        } else {
            fusion_snap_valid = 0;
        }
        return;
    }

    /* ---- 圆形不可见 ---- */

    /* 优先判断融合态：有快照 + V在快照圆附近 → 融合后记忆导航 */
    if (fusion_snap_valid) {
        int32_t dx = (int32_t)v_cx - fusion_snap_c_cx;
        int32_t dy = (int32_t)v_cy - fusion_snap_c_cy;
        if (dx * dx + dy * dy < FUSION_TRIGGER_RADIUS * FUSION_TRIGGER_RADIUS) {
            out->target_cx = fusion_snap_c_cx;
            out->target_cy = fusion_snap_c_cy;
            out->target_valid = 1;
            out->covered = 1;

            /* arrived判定：用扩大bbox（V质心融合后漂移，加裕量） */
            int x1 = (fusion_snap_c_x1 > FUSION_ARRIVED_MARGIN) ? (int)fusion_snap_c_x1 - FUSION_ARRIVED_MARGIN : 0;
            int y1 = (fusion_snap_c_y1 > FUSION_ARRIVED_MARGIN) ? (int)fusion_snap_c_y1 - FUSION_ARRIVED_MARGIN : 0;
            int x2 = fusion_snap_c_x2 + FUSION_ARRIVED_MARGIN;
            int y2 = fusion_snap_c_y2 + FUSION_ARRIVED_MARGIN;
            if (x2 >= IMG_W) x2 = IMG_W - 1;
            if (y2 >= IMG_H) y2 = IMG_H - 1;

            if (v_cx >= (uint16_t)x1 && v_cx <= (uint16_t)x2 &&
                v_cy >= (uint16_t)y1 && v_cy <= (uint16_t)y2) {
                fusion_arrival_frames++;
                if (fusion_arrival_frames >= ARRIVAL_FRAMES) {
                    out->arrived = 1;
                    fusion_snap_valid = 0;
                }
            } else {
                fusion_arrival_frames = 0;
            }
            return;
        }
        /* V远离快照圆 → 快照失效 */
        fusion_snap_valid = 0;
    }

    /* 兜底：普通遮盖模式 */
    if (!circle_mem_valid) return;

    {
        int32_t dx = (int32_t)v_cx - circle_mem_cx;
        int32_t dy = (int32_t)v_cy - circle_mem_cy;
        if (dx * dx + dy * dy >= COVERAGE_DIST * COVERAGE_DIST) return;

        out->target_cx = circle_mem_cx;
        out->target_cy = circle_mem_cy;
        out->target_valid = 1;
        out->covered = 1;
    }

    if (v_cx >= circle_mem_x1 && v_cx <= circle_mem_x2 &&
        v_cy >= circle_mem_y1 && v_cy <= circle_mem_y2) {
        arrival_frames++;
        if (arrival_frames >= ARRIVAL_FRAMES) {
            out->arrived = 1;
        }
    }
}

/* ======================== 显示接口实现 ======================== */

#if USE_IPS200PRO

/* 控件 ID（Image_DisplayInit 分配，Image_DisplayResults 复用） */
static uint16 disp_image_id;
static uint16 label_arrived_id;
static uint16 label_target_cx_id;
static uint16 label_target_cy_id;
static uint16 label_covered_id;

/**
 * @brief  创建显示所需的全部 IPS200Pro 控件（仅需调用一次）
 *         在 ips200pro_init() 之后调用
 */
void Image_DisplayInit(void)
{
    disp_image_id = ips200pro_image_create(IMG_DISP_X, IMG_DISP_Y,
                                           IMG_DISP_W, IMG_DISP_H);

    label_arrived_id  = ips200pro_label_create(DEBUG_LABEL_X, ARRIVED_TEXT_Y,
                                               DEBUG_LABEL_W, DEBUG_LABEL_H);
    label_target_cx_id = ips200pro_label_create(DEBUG_LABEL_X, TARGET_CX_Y,
                                                DEBUG_LABEL_W, DEBUG_LABEL_H);
    label_target_cy_id = ips200pro_label_create(DEBUG_LABEL_X, TARGET_CY_Y,
                                                DEBUG_LABEL_W, DEBUG_LABEL_H);
    label_covered_id  = ips200pro_label_create(DEBUG_LABEL_X, COVERED_TEXT_Y,
                                               DEBUG_LABEL_W, DEBUG_LABEL_H);
}

/**
 * @brief  刷新本帧识别结果到 IPS200Pro 屏幕
 *         调用顺序：Image_Process() → Image_DisplayResults()
 * @param  raw_image  摄像头原始灰度图（用于 show_flag==1 时直接显示原图）
 */
void Image_DisplayResults(const uint8_t *raw_image)
{
    const uint8_t *image_data = (show_flag == 0) ? img_buf[0] : raw_image;
    int count = Image_GetComponentCount();
    int rect_id = 1;          // 矩形 ID 1~5
    int line_id = 1;          // 线段 ID 1~10

    /* ---- 1. 绘制边界框 + V形方向箭头（使用原始图像坐标，widget 内部缩放）---- */
    for (int i = 0; i < count && rect_id <= 5; i++) {
        ComponentInfo c = Image_GetComponent(i);

        int dw = c.x2 - c.x1;
        int dh = c.y2 - c.y1;
        if (dw < 1) dw = 1;
        if (dh < 1) dh = 1;

        uint16_t color;
        switch (c.type) {
            case SHAPE_CIRCLE:    color = RGB565_BLUE;   break;
            case SHAPE_V_SHAPE:   color = RGB565_RED;    break;
            case SHAPE_IRREGULAR: color = RGB565_YELLOW; break;
            default:              color = RGB565_WHITE;  break;
        }

        ips200pro_image_draw_rectangle(disp_image_id, rect_id++,
                                       c.x1, c.y1, (uint16_t)dw, (uint16_t)dh,
                                       color);

        /* V形开口方向箭头 */
        if (c.type == SHAPE_V_SHAPE && c.angle >= 0 && line_id <= 10) {
            float rad = c.angle * 3.14159265f / 180.0f;
            int end_x = c.cx + (int16_t)(20.0f * cosf(rad));
            int end_y = c.cy - (int16_t)(20.0f * sinf(rad));

            if (end_x < 0) end_x = 0; else if (end_x > IMG_W - 1) end_x = IMG_W - 1;
            if (end_y < 0) end_y = 0; else if (end_y > IMG_H - 1) end_y = IMG_H - 1;

            ips200pro_image_line_uint16_struct line[2];
            line[0].x = (uint16_t)c.cx;
            line[0].y = (uint16_t)c.cy;
            line[1].x = (uint16_t)end_x;
            line[1].y = (uint16_t)end_y;

            ips200pro_image_draw_line(disp_image_id, line_id++,
                                      line, 2,
                                      IMAGE_LINE_TYPE_UINT16, RGB565_RED);
        }
    }

    /* ---- 2. 发送图像数据 + 叠加层到屏幕（控件内部缩放） ---- */
    ips200pro_image_display(disp_image_id, image_data,
                            IMG_W, IMG_H, IMAGE_GRAYSCALE, 0);

    /* ---- 3. 更新遮盖状态机标签 ---- */
    CoverageResult cr;
    Image_GetCoverageResult(&cr);

    ips200pro_label_show_string(label_arrived_id,
                                cr.arrived ? "ARRIVED" : "");

    if (cr.target_valid) {
        ips200pro_label_printf(label_target_cx_id, "%d", cr.target_cx);
        ips200pro_label_printf(label_target_cy_id, "%d", cr.target_cy);
        ips200pro_label_show_string(label_covered_id,
                                    cr.covered ? "COVERED" : "");
    } else {
        ips200pro_label_show_string(label_target_cx_id, "");
        ips200pro_label_show_string(label_target_cy_id, "");
        ips200pro_label_show_string(label_covered_id, "");
    }
}

#else /* USE_IPS200PRO == 0: 使用 IPS200 并口屏直接绘制 */

void Image_DisplayResults(const uint8_t *raw_image)
{
    /* ---- 1. 绘制灰度图像 ---- */
    if (show_flag == 0)
        ips200_show_gray_image(IMG_DISP_X, IMG_DISP_Y,
                               img_buf[0], IMG_W, IMG_H,
                               IMG_DISP_W, IMG_DISP_H, 0);
    else if (show_flag == 1)
        ips200_show_gray_image(IMG_DISP_X, IMG_DISP_Y,
                               raw_image, IMG_W, IMG_H,
                               IMG_DISP_W, IMG_DISP_H, 0);

    /* ---- 2. 绘制遮盖状态机文字 ---- */
    CoverageResult cr;
    Image_GetCoverageResult(&cr);

    if (cr.arrived)
        ips200_show_string(16, ARRIVED_TEXT_Y, "ARRIVED");

    if (cr.target_valid) {
        ips200_show_int(16, TARGET_CX_Y, cr.target_cx, 4);
        ips200_show_int(16, TARGET_CY_Y, cr.target_cy, 4);
        if (cr.covered)
            ips200_show_string(16, COVERED_TEXT_Y, "COVERED");
    }

    /* ---- 3. 绘制连通域边界框 + V形方向箭头 ---- */
    int count = Image_GetComponentCount();
    const int scale_x = 240 * 256 / IMG_W;
    const int scale_y = 180 * 256 / IMG_H;

    for (int i = 0; i < count; i++) {
        ComponentInfo c = Image_GetComponent(i);

        uint16_t dx1 = (uint16_t)((c.x1 * scale_x) >> 8);
        uint16_t dy1 = (uint16_t)((c.y1 * scale_y) >> 8);
        uint16_t dx2 = (uint16_t)((c.x2 * scale_x) >> 8);
        uint16_t dy2 = (uint16_t)((c.y2 * scale_y) >> 8);

        if (dx1 > 239) dx1 = 239;
        if (dy1 > 179) dy1 = 179;
        if (dx2 > 239) dx2 = 239;
        if (dy2 > 179) dy2 = 179;

        uint16_t color;
        switch (c.type) {
            case SHAPE_CIRCLE:    color = RGB565_BLUE;   break;
            case SHAPE_V_SHAPE:   color = RGB565_RED;    break;
            case SHAPE_IRREGULAR: color = RGB565_YELLOW; break;
            default:              color = RGB565_WHITE;  break;
        }

        ips200_draw_line(dx1, dy1, dx1, dy2, color);
        ips200_draw_line(dx1, dy1, dx2, dy1, color);
        ips200_draw_line(dx2, dy2, dx1, dy2, color);
        ips200_draw_line(dx2, dy2, dx2, dy1, color);

        if (c.type == SHAPE_V_SHAPE && c.angle >= 0) {
            uint16_t disp_cx = (uint16_t)((c.cx * scale_x) >> 8);
            uint16_t disp_cy = (uint16_t)((c.cy * scale_y) >> 8);

            float rad = c.angle * 3.14159265f / 180.0f;
            int end_x = disp_cx + (int16_t)(20.0f * cosf(rad));
            int end_y = disp_cy - (int16_t)(20.0f * sinf(rad));

            if (end_x < 0) end_x = 0;
            if (end_x > 239) end_x = 239;
            if (end_y < 0) end_y = 0;
            if (end_y > 179) end_y = 179;

            ips200_draw_line(disp_cx, disp_cy, (uint16_t)end_x, (uint16_t)end_y, RGB565_RED);
        }
    }
}

#endif /* USE_IPS200PRO */
