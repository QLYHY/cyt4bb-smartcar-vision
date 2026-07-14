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

extern volatile uint32_t g_sys_tick;                  // cm7_0_isr.c 中定义（10ms递增）

#if USE_IPS200PRO
static uint16 label_key_id;
static uint16 label_show_flag_id;
static uint16 label_fps_id;
#endif

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);                    // 系统时钟250MHz
    debug_init();                                     // 调试串口
    pit_ms_init(PIT_CH0, 10);                         // 定时器10ms

#if USE_IPS200PRO
    ips200pro_init("CYT4BB 信标视觉",
                   IPS200PRO_TITLE_BOTTOM, 0);        // IPS200Pro LCD 初始化
    Image_DisplayInit();                              // 创建图像+标签控件
#else
    ips200_init(IPS200_TYPE_SPI);               // IPS200 SPI初始化
#endif
    mt9v03x_init();                                   // 摄像头初始化
    key_init(10);                                     // 按键扫描
    CarLink_Init();                                   // 串口通信初始化

#if USE_IPS200PRO
    /* 创建 debug 标签 */
    label_key_id      = ips200pro_label_create(DEBUG_LABEL_X, KEY_STATE_Y,
                                               DEBUG_LABEL_W, DEBUG_LABEL_H);
    label_show_flag_id = ips200pro_label_create(DEBUG_LABEL_X, SHOW_FLAG_Y,
                                                DEBUG_LABEL_W, DEBUG_LABEL_H);
    label_fps_id       = ips200pro_label_create(DEBUG_LABEL_X, 250,
                                                DEBUG_LABEL_W + 10, DEBUG_LABEL_H);
#endif

    /* FPS 计算变量 */
    uint32_t last_tick  = 0;
    uint32_t last_frames = 0;
    uint32_t frame_count = 0;

    while (true) {
#if USE_IPS200PRO
        ips200pro_label_printf(label_key_id,      "%d", key_get_state(KEY_4));
        ips200pro_label_printf(label_show_flag_id, "%d", show_flag);
#else
        ips200_show_int (16, KEY_STATE_Y,  key_get_state(KEY_4),  4);
        ips200_show_uint(16, SHOW_FLAG_Y,  show_flag,             4);
#endif

        if (mt9v03x_finish_flag) {                    // 摄像头帧就绪
            frame_count++;

            Image_Process(mt9v03x_image[0]);               // 图像处理
            Image_DisplayResults(mt9v03x_image[0]);        // 显示结果

            /* 发送导航参数给车控端 */
            {
                NavInfo nav;
                Image_GetNavInfo(&nav);
                CarLink_SendNavInfo(nav.v_to_center_dist, nav.v_to_center_angle,
                                    nav.v_to_circle_dist, nav.v_to_circle_angle,
                                    nav.valid);
            }

            /* FPS 统计（每 500ms 更新） */
            {
                uint32_t now = g_sys_tick;
                if (now - last_tick >= 50) {
                    uint32_t elapsed = now - last_tick;
                    if (elapsed > 0) {
                        uint32_t fps = (frame_count - last_frames) * 1000 / (elapsed * 10);
#if USE_IPS200PRO
                        ips200pro_label_printf(label_fps_id, "FPS:%d", fps);
#else
                        ips200_show_int(16, 250, (int)fps, 3);
#endif
                    }
                    last_tick   = now;
                    last_frames = frame_count;
                }
            }

            mt9v03x_finish_flag = 0;                  // 清除帧标志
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
