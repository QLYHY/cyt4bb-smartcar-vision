/*********************************************************************************************************************
* CYT4BB Opensourec Library 即（ CYT4BB 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 CYT4BB 开源库的一部分
*
* CYT4BB 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          main_cm7_0
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          IAR 9.40.1
* 适用平台          CYT4BB
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2024-1-4       pudding            first version
********************************************************************************************************************/

#include "zf_common_headfile.h"
// 打开新的工程或者工程移动了位置务必执行以下操作
// 第一步 关闭上面所有打开的文件
// 第二步 project->clean  等待下方进度条走完

// *************************** 例程硬件连接说明 ***************************
// 接入总钻风灰度数字摄像头 对应主板摄像头接口 请注意线序
//      模块管脚            单片机管脚
//      SCL                 查看 zf_device_mt9v03x.h 中 MT9V03X_COF_UART_TX 宏定义 默认 P17_1 总钻风 SCL 引脚 要接在单片机对应的 GPIO 上
//      SDA                 查看 zf_device_mt9v03x.h 中 MT9V03X_COF_UART_RX 宏定义 默认 P17_2 总钻风 SDA 引脚 要接在单片机对应的 GPIO 上
//      D0                  查看 zf_device_mt9v03x.h 中 MT9V03X_D0_PIN      宏定义 默认 P18_0
//      D1                  查看 zf_device_mt9v03x.h 中 MT9V03X_D1_PIN      宏定义 默认 P18_1
//      D2                  查看 zf_device_mt9v03x.h 中 MT9V03X_D2_PIN      宏定义 默认 P18_2
//      D3                  查看 zf_device_mt9v03x.h 中 MT9V03X_D3_PIN      宏定义 默认 P18_3
//      D4                  查看 zf_device_mt9v03x.h 中 MT9V03X_D4_PIN      宏定义 默认 P18_4
//      D5                  查看 zf_device_mt9v03x.h 中 MT9V03X_D5_PIN      宏定义 默认 P18_5
//      D6                  查看 zf_device_mt9v03x.h 中 MT9V03X_D6_PIN      宏定义 默认 P18_6
//      D7                  查看 zf_device_mt9v03x.h 中 MT9V03X_D7_PIN      宏定义 默认 P18_7
//      PCLK                查看 zf_device_mt9v03x.h 中 MT9V03X_PCLK_PIN    宏定义 默认 P06_5
//      VSYNC               查看 zf_device_mt9v03x.h 中 MT9V03X_VSY_PIN     宏定义 默认 P06_6
// 接入1.8寸TFT模块
//      模块管脚            单片机管脚
//      SCL                 查看 zf_device_tft180.h 中 TFT180_SCL_PIN 宏定义 默认 P15_3
//      SDA                 查看 zf_device_tft180.h 中 TFT180_SDA_PIN 宏定义 默认 P15_5
//      RES                 查看 zf_device_tft180.h 中 TFT180_RES_PIN 宏定义 默认 P15_1
//      DC                  查看 zf_device_tft180.h 中 TFT180_DC_PIN  宏定义 默认 P15_0
//      CS                  查看 zf_device_tft180.h 中 TFT180_CS_PIN  宏定义 默认 P15_2
//      BL                  查看 zf_device_tft180.h 中 TFT180_BL_PIN  宏定义 默认 P15_4
//      GND                 核心板电源地 GND
//      3V3                 核心板 3V3 电源


// *************************** 例程测试说明 ***************************
// 1.核心板烧录完成本例程 将核心板插在主板上 插到底
// 2.摄像头接在主板的摄像头接口 注意线序1.8寸TFT模块插入主板屏幕接口
// 3.主板上电 或者核心板链接完毕后上电 核心板按下复位按键
// 4.屏幕会显示初始化信息然后显示摄像头图像
// 如果发现现象与说明严重不符 请参照本文件最下方 例程常见问题说明 进行排查

// **************************** 代码区域 ****************************

#define ARRIVED_TEXT_Y   80
#define TARGET_CX_Y     110
#define TARGET_CY_Y     130
#define COVERED_TEXT_Y  150

static void DrawOverlays(void) {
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

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);    // 系统时钟250MHz
    debug_init();                     // 调试串口
    pit_ms_init(PIT_CH0, 10);         // 定时器10ms
    ips200_init(IPS200_TYPE_PARALLEL8); // LCD显示
    mt9v03x_init();                   // 摄像头初始化
    key_init(10);                     // 按键扫描
    CarLink_Init();                   // 串口通信初始化

    while (true) {
        ips200_show_int(16, 230, key_get_state(KEY_4), 4);
        ips200_show_uint(16, 210, show_flag, 4);

        if (mt9v03x_finish_flag) {    // 摄像头帧就绪
            Image_Process(mt9v03x_image[0]);  // 图像处理（二值化→连通域→形状分类）

            // 显示：0=处理后图像，1=原始图像
            if (show_flag == 0)
                ips200_show_gray_image(0, 0, img_buf[0], IMG_W, IMG_H, 240, 180, 0);
            else if (show_flag == 1)
                ips200_show_gray_image(0, 0, mt9v03x_image[0], IMG_W, IMG_H, 240, 180, 0);

            // 遮盖状态机：处理圆形被V形融合/遮挡
            CoverageResult cr;
            Image_GetCoverageResult(&cr);

            if (cr.arrived)           // V形到达信标上方
                ips200_show_string(16, ARRIVED_TEXT_Y, "ARRIVED");

            if (cr.target_valid) {    // 有目标坐标
                ips200_show_int(16, TARGET_CX_Y, cr.target_cx, 4);
                ips200_show_int(16, TARGET_CY_Y, cr.target_cy, 4);
                if (cr.covered)       // 圆形被遮盖/融合，使用记忆坐标
                    ips200_show_string(16, COVERED_TEXT_Y, "COVERED");
            }

            DrawOverlays();           // 绘制识别结果叠加层

            // 发送导航参数给车控端
            {
                NavInfo nav;
                Image_GetNavInfo(&nav);
                CarLink_SendNavInfo(nav.v_to_center_dist, nav.v_to_center_angle,
                                    nav.v_to_circle_dist, nav.v_to_circle_angle,
                                    nav.valid);
            }

            mt9v03x_finish_flag = 0;  // 清除帧标志
        }
    }
}

// **************************** 代码区域 ****************************

// *************************** 例程常见问题说明 ***************************
// 遇到问题时请按照以下问题检查列表检查
// 问题1：屏幕不显示
//      如果使用主板测试，主板必须要用电池供电 检查屏幕供电引脚电压
//      检查屏幕是不是插错位置了 检查引脚对应关系
//      如果对应引脚都正确 检查一下是否有引脚波形不对 需要有示波器
//      无法完成波形测试则复制一个GPIO例程将屏幕所有IO初始化为GPIO翻转电平 看看是否受控
// 问题2：显示 reinit 字样
//      检查接线是否正常
//      主板供电是否使用电量充足的电池供电
// 问题2：显示图像杂乱 错位
//      检查摄像头信号线是否有松动
