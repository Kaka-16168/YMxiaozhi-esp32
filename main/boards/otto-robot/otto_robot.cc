#include <driver/i2c_master.h>
#include <driver/ledc.h>
#include <driver/spi_common.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <sys/time.h>
#include <time.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <new>

#include "application.h"
#include "button.h"
#include "codecs/no_audio_codec.h"
#include "config.h"
#include "display/lcd_display.h"
#include "esp32_camera.h"
#include "lamp_controller.h"
#include "led/single_led.h"
#include "mcp_server.h"
#include "otto_emoji_display.h"
#include "power_manager.h"
#include "system_reset.h"
#include "websocket_control_server.h"
#include "wifi_board.h"
#include "assets/lang_config.h"
#include <wifi_manager.h>

#define TAG "OttoRobot"

// ============================================================
// 【闹钟播报】内容按闹钟语义生成，到点主动出声
// ------------------------------------------------------------
// 内置 OGG 一律不用：OGG_WELCOME 是「你好呀，我的朋友」，
// OGG_ACTIVATION 是「在登录面板添加设备」，都是人声且内容不搭。
//
// ① 语义文本：BuildAlarmSpeech() 按 alarm_name 生成
//    「起床」→「主人，该起床了」、「上班」→「主人，该上班了」，
//    「吃药」→「主人，该吃药了」，未命中→「主人，时间到了」。
//    屏幕显示 + 语音播报用的都是这一句，内容完全可控。
// ② 到点主动 TTS（默认开）：AnnounceAlarmSpeech() 调 Application::Alert()
//    主动发起一轮播报 —— 这正是关机时「正在归位」能被念出来的同一条
//    TTS 通路，用角色音色念，不是预录音效。
//    接口由编译期探测自动兜底：Alert 可用就播，签名不符/不存在就自动
//    回退纯屏幕播报并打日志，不会让固件编译失败。想彻底静音把
//    OTTO_ALARM_TTS 改 0。
// ③ 离线人声（可选）：把录好的 OGG 放进 assets，在 config.h 里加一行
//      #define OTTO_ALARM_OGG "alarm"
//    断网时也能响。默认未定义 = 不播本地音效。
// 唤醒 / 断网反馈仍保持静音，避免无 AEC 时的麦克风回采。
// ============================================================

// 到点 TTS 播报开关：1=主动播报；0=只显示屏幕文字。
// 编译期可用 -DOTTO_ALARM_TTS=0 覆盖，无需改本文件。
#ifndef OTTO_ALARM_TTS
#define OTTO_ALARM_TTS 1
#endif

// ===== 编译期探测 Application::Alert(title, message) 是否可用 =====
// 小智固件不同版本里这个"主动播报"接口的签名/存在性并不一致，直接写死
// 调用一旦对不上就是编译失败（前几轮已经在接口上吃过亏）。
// 这里用 SFINAE 自动判断：可用就真播，不可用就自动回退成纯屏幕播报并
// 在日志里说明原因 —— 无论你的固件版本是哪种，这份文件都能编过。
// 标签分发的写法兼容 C++11，不依赖 if constexpr。
template <typename...>
struct OttoMakeVoid { using type = void; };
template <typename... Ts>
using OttoVoidT = typename OttoMakeVoid<Ts...>::type;

template <typename T, typename = void>
struct OttoHasAlert : std::false_type {};
template <typename T>
struct OttoHasAlert<T, OttoVoidT<decltype(std::declval<T&>().Alert("", ""))>>
    : std::true_type {};

template <typename T>
static void OttoAlertDispatch(T& app, const char* title, const char* msg, std::true_type) {
    app.Alert(title, msg);
}
template <typename T>
static void OttoAlertDispatch(T&, const char*, const char*, std::false_type) {
    ESP_LOGW(TAG, "此固件版本无 Application::Alert(title,message)，闹钟回退为纯屏幕播报");
}

// ===== 板型识别引脚 =====
// 官方 README：固件启动时把 GPIO15 / GPIO16 配成输入 + 弱下拉，连续采样稳定为高
// 即判定为 CAM 板。这两个脚号若你的 config.h 里已有同名宏，以 config.h 为准。
#ifndef OTTO_BOARD_DETECT_GPIO_1
#define OTTO_BOARD_DETECT_GPIO_1  GPIO_NUM_15
#endif
#ifndef OTTO_BOARD_DETECT_GPIO_2
#define OTTO_BOARD_DETECT_GPIO_2  GPIO_NUM_16
#endif

extern void InitializeOttoController(const HardwareConfig& hw_config);

// ============================================================
// 与 otto_controller.cc 之间的接口（C 链接，符号不受 name mangling 影响）
// ============================================================
extern "C" {
// 开机：把 6 个舵机逐个、错开时间拉回中位，避免同时上电冲击电流把板子拖重启
void OttoController_BootHomeSequence(void);
// 温柔招手互动（无手部舵机时自动退化为身体轻摇，不会报错）
void OttoController_GentleWave(void);
// 软关机前：等动作收尾 + 6 个舵机逐位错峰归位（阻塞，返回时已全部复位）
void OttoController_HomeBeforeSleep(void);
// 软关机：舵机归位后停在中位进入待机（保持 LEDC 通道，唤醒直接可用）
void OttoController_Sleep(void);
// 唤醒：解除待机闸门，舵机恢复可动作
void OttoController_Wakeup(void);
// 唤醒：6 个舵机逐位错峰归位（与开机相同，独立任务不阻塞）
void OttoController_WakeHomeSequence(void);
// 当前是否有动作正在执行
bool OttoController_IsBusy(void);
// 清空动作队列（闹钟打断用）
void OttoController_ClearQueue(void);
}

class OttoRobot : public WifiBoard {
private:
    LcdDisplay* display_;
    PowerManager* power_manager_;
    Button boot_button_;
    WebSocketControlServer* ws_control_server_;
    HardwareConfig hw_config_;
    AudioCodec* audio_codec_;
    i2c_master_bus_handle_t i2c_bus_;
    Camera* camera_;
    bool is_camera_board_;
    bool has_camera_;
    OttoCameraType camera_type_;

    // ======== 闹钟相关 ========
    esp_timer_handle_t alarm_timer_ = nullptr;      // 到点定时器（单次）
    esp_timer_handle_t alarm_tick_timer_ = nullptr; // 播报节拍定时器（单次自续）
    TaskHandle_t alarm_tick_task_ = nullptr;     // 【修复6】当前播报任务，非空表示正在播
    std::string alarm_name_;
    int  alarm_round_ = 0;      // 已播报轮次
    bool alarm_active_ = false; // 闹钟是否处于播报中
    bool screen_off_ = false;   // 屏幕是否处于软关机黑屏态
    // 背光是否真的被我们调暗到 0。与 screen_off_ 分开记：框架在语音唤醒时
    // 可能把 screen_off_ 清掉，但背光亮度不会自己恢复；只认 screen_off_
    // 就会漏掉"有回应却一直黑屏"。此标志仅由 TurnScreenOn/Off 与关机序列维护。
    // 用默认成员初始化（不进初始化列表），避免 -Werror=reorder。
    bool backlight_dimmed_ = false;
    // 关机序列（归位 → 关屏 → 下电）是否正在跑。用于挡住模型连说两次"关机"
    // 导致起两个任务同时抢舵机。默认成员初始化，不进初始化列表。
    bool shutdown_in_progress_ = false;
    // 【修复】关机后的唤醒抑制窗口（毫秒）。
    // 关机时框架还在 speaking 说"再见啦~"，回话结束后会有一次
    // speaking -> listening 的状态跳变。上一版用 prev != cur 判"活跃态"，
    // 把这次回落当成了语音唤醒，于是"说关机 → 屏幕黑了 → 1.4 秒后自动亮回来"。
    // 抑制期内一律不处理状态跳变。默认成员初始化，不进初始化列表。
    int wake_suppress_ms_ = 0;

    // ======== 开机阶段 ========
    // kBootEarly   构造期：只起屏幕，背光亮起就返回，不碰任何慢外设
    // kBootUiUp    首帧已上屏：补音频 / 摄像头 / 舵机控制器 / MCP 工具
    // kBootSettled 一切就绪：舵机才逐个归位
    enum BootPhase { kBootEarly, kBootUiUp, kBootSettled };
    BootPhase boot_phase_ = kBootEarly;
    int boot_wait_ms_ = 0;

    // ======== 启动闸门 ========
    // 按钮回调注册的瞬间就可能被 GPIO 中断或 LVGL 输入事件派发，
    // 而此时构造函数还没跑完（power_manager_ / audio_codec_ 尚为 nullptr，
    // alarm_* 定时器句柄也未初始化）。回调一旦走进 WakeUpFromSoftShutdown()
    // 就会解引用半成品对象 → Core panic (LoadProhibited)。
    // 所以回调第一件事就是查这个闸门，构造函数全部做完才置 true。
    bool boot_ready_ = false;
    bool boot_done_ = false;    // 【修复1】开机归位只做一次的闸门

    // OV2640 有两个可能的 PID，抽成小函数避免长条件写错
    static bool pid_is_ov2640(uint16_t pid) {
        return pid == OTTO_OV2640_PID_1 || pid == OTTO_OV2640_PID_2;
    }

    // ------------------------------------------------------------
    // 硬件识别
    // ------------------------------------------------------------
    // ===== 官方「硬件版本自动识别」=====
    // README 约定：启动时把 GPIO15 / GPIO16 配成输入 + 内部弱下拉，连续采样
    // 若干次都稳定为高，判定为 CAM 板；否则按无摄像头板处理。
    // CAM 板的识别不依赖摄像头模组是否真的插着——没插也会走 CAMERA_VERSION_CONFIG，
    // 只是跳过摄像头初始化继续启动。这个区分是必需的：两套配置的舵机/音频/
    // 摄像头脚位不同，套错配置就会撞引脚（表现为 ledc "GPIO is not usable"）。
    // 探测完立刻把这两个脚还原成输入浮空，不占用驱动。
    bool DetectHardwareVersion() {
#if OTTO_HARDWARE_VERSION == OTTO_VERSION_CAMERA
        return true;
#elif OTTO_HARDWARE_VERSION == OTTO_VERSION_NO_CAMERA
        return false;
#else
        const gpio_num_t pins[2] = {OTTO_BOARD_DETECT_GPIO_1, OTTO_BOARD_DETECT_GPIO_2};
        gpio_config_t cfg = {};
        cfg.pin_bit_mask = (1ULL << pins[0]) | (1ULL << pins[1]);
        cfg.mode = GPIO_MODE_INPUT;
        cfg.pull_up_en = GPIO_PULLUP_DISABLE;
        cfg.pull_down_en = GPIO_PULLDOWN_ENABLE;   // 弱下拉，靠外部上拉区分板型
        cfg.intr_type = GPIO_INTR_DISABLE;
        if (gpio_config(&cfg) != ESP_OK) {
            ESP_LOGW(TAG, "板型识别 GPIO 配置失败，按无摄像头版处理");
            return false;
        }
        esp_rom_delay_us(5000);                     // 等下拉稳定
        bool cam = true;
        for (int i = 0; i < 8; ++i) {
            if (gpio_get_level(pins[0]) == 0 || gpio_get_level(pins[1]) == 0) { cam = false; break; }
            esp_rom_delay_us(1000);
        }
        // 探测结束，释放引脚（还原为输入、不上不下），交给后续驱动接管
        gpio_config_t release = {};
        release.pin_bit_mask = cfg.pin_bit_mask;
        release.mode = GPIO_MODE_INPUT;
        release.pull_up_en = GPIO_PULLUP_DISABLE;
        release.pull_down_en = GPIO_PULLDOWN_DISABLE;
        release.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&release);
        if (!cam) {
            ESP_LOGI(TAG, "板型识别：GPIO%d/GPIO%d 未稳定为高 → 无摄像头版",
                     (int)pins[0], (int)pins[1]);
        }
        return cam;
#endif
    }

    bool DetectGc2145Camera(uint16_t& detected_pid) {
        i2c_device_config_t dev_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = OTTO_GC2145_SCCB_ADDR,
            .scl_speed_hz = 100000,
        };
        i2c_master_dev_handle_t dev_handle = nullptr;
        if (i2c_master_bus_add_device(i2c_bus_, &dev_cfg, &dev_handle) != ESP_OK) {
            return false;
        }

        // GC2145 在异常状态下可能不响应 SCCB，先软复位（0xfe bit7），再切到 page 0。
        uint8_t reset_cmd[2] = {0xFE, 0x80};
        if (i2c_master_transmit(dev_handle, reset_cmd, sizeof(reset_cmd), 200) == ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }

        uint8_t page0_cmd[2] = {0xFE, 0x00};
        bool found = false;
        if (i2c_master_transmit(dev_handle, page0_cmd, sizeof(page0_cmd), 200) == ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(5));

            const uint8_t reg_high = 0xF0;
            const uint8_t reg_low = 0xF1;
            uint8_t pid_high = 0;
            uint8_t pid_low = 0;
            if (i2c_master_transmit_receive(dev_handle, &reg_high, 1, &pid_high, 1, 200) ==
                    ESP_OK &&
                i2c_master_transmit_receive(dev_handle, &reg_low, 1, &pid_low, 1, 200) == ESP_OK) {
                uint16_t pid = (pid_high << 8) | pid_low;
                ESP_LOGD(TAG, "GC2145 探测 PID=0x%04X", pid);
                if (pid == OTTO_GC2145_PID) {
                    detected_pid = pid;
                    found = true;
                }
            }
        }

        i2c_master_bus_rm_device(dev_handle);
        return found;
    }

    // 【关键】摄像头 XCLK 必须独占一条 LEDC 定时器/通道，与舵机彻底隔离。
    // 舵机运行时靠定时器产生 50Hz PWM；而摄像头 XCLK 是 16MHz。
    // 若共用同一定时器，ledc_timer_config() 会把定时器频率从 50Hz 改写成
    // 16MHz，6 路舵机 PWM 瞬间全部崩掉，机器人直接瘫痪，必须重新初始化
    // 才能恢复。原来的 LEDC_TIMER_1 正是风险点（不同库版本里舵机可能用
    // TIMER_0 或 TIMER_1），所以这里统一挪到空闲的 TIMER_2 / CHANNEL_2：
    // 无论舵机实际占用 0 还是 1，都不会被碰到。
    // 收尾的 ledc_stop / ledc_timer_rst 也只作用于这条通道，绝不碰舵机。
    static const ledc_timer_t   kCameraLedcTimer   = LEDC_TIMER_2;
    static const ledc_channel_t kCameraLedcChannel = LEDC_CHANNEL_2;

    bool DetectCamera() {
        ledc_timer_config_t ledc_timer = {
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .duty_resolution = LEDC_TIMER_2_BIT,
            .timer_num = kCameraLedcTimer,
            .freq_hz = CAMERA_XCLK_FREQ,
            .clk_cfg = LEDC_AUTO_CLK,
        };
        esp_err_t ret = ledc_timer_config(&ledc_timer);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "摄像头 XCLK 定时器配置失败: %s", esp_err_to_name(ret));
            return false;
        }

        ledc_channel_config_t ledc_channel = {
            .gpio_num = CAMERA_XCLK,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = kCameraLedcChannel,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = kCameraLedcTimer,
            .duty = 2,
            .hpoint = 0,
        };
        ret = ledc_channel_config(&ledc_channel);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "摄像头 XCLK 通道配置失败: %s", esp_err_to_name(ret));
            ledc_timer_rst(LEDC_LOW_SPEED_MODE, kCameraLedcTimer);
            return false;
        }

        vTaskDelay(pdMS_TO_TICKS(100));
        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port = I2C_NUM_0,
            .sda_io_num = CAMERA_VERSION_CONFIG.i2c_sda_pin,
            .scl_io_num = CAMERA_VERSION_CONFIG.i2c_scl_pin,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags =
                {
                    .enable_internal_pullup = 1,
                },
        };

        ret = i2c_new_master_bus(&i2c_bus_cfg, &i2c_bus_);
        if (ret != ESP_OK) {
            // 只停自己那条通道（CHANNEL_2），再复位 TIMER_2，绝不碰舵机定时器
            ledc_stop(LEDC_LOW_SPEED_MODE, kCameraLedcChannel, 0 /*idle_level*/);
            ledc_timer_rst(LEDC_LOW_SPEED_MODE, kCameraLedcTimer);
            return false;
        }

        const uint8_t camera_addresses[] = {0x30, 0x3C, 0x21, 0x60};
        bool camera_found = false;
        bool unknown_camera_found = false;
        uint16_t detected_pid = 0;
        uint16_t unknown_pid = 0;

        for (size_t i = 0; i < sizeof(camera_addresses); i++) {
            uint8_t addr = camera_addresses[i];
            i2c_device_config_t dev_cfg = {
                .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                .device_address = addr,
                .scl_speed_hz = 100000,
            };

            i2c_master_dev_handle_t dev_handle;
            ret = i2c_master_bus_add_device(i2c_bus_, &dev_cfg, &dev_handle);
            if (ret == ESP_OK) {
                uint8_t data[2] = {0, 0};

                uint8_t reg_addr_8bit = 0x0A;
                ret = i2c_master_transmit_receive(dev_handle, &reg_addr_8bit, 1, data, 2, 200);
                if (ret == ESP_OK && (data[0] != 0 || data[1] != 0)) {
                    uint16_t pid = (data[0] << 8) | data[1];
                    if (pid == OTTO_OV2640_PID_1 || pid == OTTO_OV2640_PID_2) {
                        detected_pid = pid;
                        ESP_LOGI(TAG, "检测到摄像头 (OV2640方式) PID=0x%04X (地址=0x%02X)",
                                 detected_pid, addr);
                        camera_found = true;
                        i2c_master_bus_rm_device(dev_handle);
                        break;
                    }
                    unknown_pid = pid;
                    unknown_camera_found = true;
                }

                uint8_t reg_addr_high[2] = {0x30, 0x0A};
                uint8_t reg_addr_low[2] = {0x30, 0x0B};
                uint8_t pid_high = 0, pid_low = 0;

                ret = i2c_master_transmit_receive(dev_handle, reg_addr_high, 2, &pid_high, 1, 200);
                if (ret == ESP_OK) {
                    ret =
                        i2c_master_transmit_receive(dev_handle, reg_addr_low, 2, &pid_low, 1, 200);
                    if (ret == ESP_OK) {
                        uint16_t pid = (pid_high << 8) | pid_low;
                        if (pid != 0) {
                            if (pid == OTTO_OV3660_PID) {
                                detected_pid = pid;
                                ESP_LOGI(TAG, "检测到摄像头 (OV3660方式) PID=0x%04X (地址=0x%02X)",
                                         detected_pid, addr);
                                camera_found = true;
                                i2c_master_bus_rm_device(dev_handle);
                                break;
                            }
                            unknown_pid = pid;
                            unknown_camera_found = true;
                        }
                    }
                }

                i2c_master_bus_rm_device(dev_handle);
            }
        }

        // OV2640/OV3660 与 GC2145 的寄存器协议不同，先按各自方式探测；
        // 只有都没命中时才尝试 GC2145，避免软复位干扰已经识别到的 OV 传感器。
        if (!camera_found) {
            uint16_t gc2145_pid = 0;
            if (DetectGc2145Camera(gc2145_pid)) {
                detected_pid = gc2145_pid;
                camera_found = true;
                ESP_LOGI(TAG, "检测到摄像头 (GC2145方式) PID=0x%04X", detected_pid);
            } else if (unknown_camera_found) {
                detected_pid = unknown_pid;
                camera_found = true;
                ESP_LOGW(TAG, "摄像头 PID 未识别，按未知型号继续初始化: PID=0x%04X", detected_pid);
            }
        }

        if (!camera_found) {
            i2c_del_master_bus(i2c_bus_);
            i2c_bus_ = nullptr;
            // 只停自己那条通道（CHANNEL_2），再复位 TIMER_2，绝不碰舵机定时器
            ledc_stop(LEDC_LOW_SPEED_MODE, kCameraLedcChannel, 0 /*idle_level*/);
            ledc_timer_rst(LEDC_LOW_SPEED_MODE, kCameraLedcTimer);
            camera_type_ = OTTO_CAMERA_NONE;
        } else {
            if (pid_is_ov2640(detected_pid)) {   // OV2640 有两个可能的 PID
                camera_type_ = OTTO_CAMERA_OV2640;
                ESP_LOGI(TAG, "摄像头类型: OV2640 (PID=0x%04X)", detected_pid);
            } else if (detected_pid == OTTO_OV3660_PID) {
                camera_type_ = OTTO_CAMERA_OV3660;
                ESP_LOGI(TAG, "摄像头类型: OV3660 (PID=0x%04X)", detected_pid);
            } else if (detected_pid == OTTO_GC2145_PID) {
                camera_type_ = OTTO_CAMERA_GC2145;
                ESP_LOGI(TAG, "摄像头类型: GC2145 (PID=0x%04X)", detected_pid);
            } else {
                camera_type_ = OTTO_CAMERA_UNKNOWN;
                ESP_LOGW(TAG, "未知摄像头类型，PID=0x%04X", detected_pid);
            }
        }
        return camera_found;
    }

    // ------------------------------------------------------------
    // 基础外设初始化
    // ------------------------------------------------------------
    void InitializePowerManager() {
        // 两套 HardwareConfig 的 power_charge_detect_pin 都是 GPIO_NUM_NC，
        // 电量 ADC 也没接。此时仍去 new PowerManager 只会让它在
        // adc_continuous_start 上报 258、并刷一串 "not supported" 警告。
        // 这里直接判掉，GetBatteryLevel() 走硬编码 100% 的兜底路径。
        if (hw_config_.power_charge_detect_pin == GPIO_NUM_NC) {
            power_manager_ = nullptr;
            ESP_LOGI(TAG, "电源管理引脚未配置（GPIO_NUM_NC），跳过 PowerManager 创建");
            return;
        }
        power_manager_ = new PowerManager(hw_config_.power_charge_detect_pin,
                                          hw_config_.power_adc_unit, hw_config_.power_adc_channel);
    }

    void InitializeSpi() {
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = hw_config_.display_mosi_pin;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = hw_config_.display_clk_pin;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeLcdDisplay() {
        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = hw_config_.display_cs_pin;
        io_config.dc_gpio_num = hw_config_.display_dc_pin;
        io_config.spi_mode = DISPLAY_SPI_MODE;
        // 【按需求】屏幕 SPI 时钟 20MHz -> 40MHz，刷屏更快、UI 更跟手。
        // ST7789 在 40MHz 下通常可稳定工作；若出现花屏/闪屏，改回 20MHz 即可。
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = hw_config_.display_rst_pin;
        panel_config.rgb_ele_order = DISPLAY_RGB_ORDER;
        panel_config.bits_per_pixel = 16;

        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io, &panel_config, &panel));

        esp_lcd_panel_reset(panel);
        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, DISPLAY_INVERT_COLOR);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);

        display_ = new OttoEmojiDisplay(panel_io, panel, DISPLAY_WIDTH, DISPLAY_HEIGHT,
                                        DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X,
                                        DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            // ★ 闸门：构造函数未跑完，任何按键一律丢弃 ★
            // 这是 Core panic (LoadProhibited) 的根因防线——回调可能在
            // this 还没构造完成时就被派发，此时碰任何成员都是野指针。
            if (!boot_ready_) {
                ESP_LOGW(TAG, "按键事件在启动完成前到达，已丢弃");
                return;
            }
            // 软关机黑屏时，按一下开机键等于唤醒
            if (screen_off_) {
                WakeUpFromSoftShutdown();
                return;
            }
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
    }

    void InitializeAudioCodec() {
        if (hw_config_.audio_use_simplex) {
            audio_codec_ = new NoAudioCodecSimplex(
                hw_config_.audio_input_sample_rate, hw_config_.audio_output_sample_rate,
                hw_config_.audio_i2s_spk_gpio_bclk, hw_config_.audio_i2s_spk_gpio_lrck,
                hw_config_.audio_i2s_spk_gpio_dout, hw_config_.audio_i2s_mic_gpio_sck,
                hw_config_.audio_i2s_mic_gpio_ws, hw_config_.audio_i2s_mic_gpio_din);
        } else {
            audio_codec_ = new NoAudioCodecDuplex(
                hw_config_.audio_input_sample_rate, hw_config_.audio_output_sample_rate,
                hw_config_.audio_i2s_gpio_bclk, hw_config_.audio_i2s_gpio_ws,
                hw_config_.audio_i2s_gpio_dout, hw_config_.audio_i2s_gpio_din);
        }
    }

    void InitializeOttoController() { ::InitializeOttoController(hw_config_); }

    // ============================================================
    // 【优化 1】开机逐舵机归位
    // 由 otto_controller.cc 里的 OttoController_BootHomeSequence() 实现：
    // 6 个舵机一个一个 attach + 拉到中位，每个间隔 180ms，
    // 峰值电流从 6 个同时启动降到 1 个，避免上电冲击把板子拖重启。
    // ============================================================
    // ============================================================
    // 【开机顺序】三阶段推进：画面先出，舵机永远排在最后
    // ------------------------------------------------------------
    // 白屏的真凶不是舵机（它本来就在独立任务里，不阻塞），而是
    // InitializeAudioCodec()（I2S 驱动安装 + DMA 缓冲分配，阻塞几百毫秒）
    // 和 DetectCamera()（I2C 探 4 个地址 + 100ms 级复位延时）。这两段原先
    // 排在构造函数里，把 Application::Initialize() 的返回时间整体推后，
    // LVGL 首帧迟迟刷不出来 —— 背光亮着但没内容，就是白屏。
    //
    // 所以构造函数只做「不阻塞的事」就返回，音频/摄像头/舵机控制器全部
    // 挪到这里，等 kDeviceStateListening（首帧已上屏）才动手。
    // ============================================================
    // ============================================================
    // 【语音唤醒板级反馈】关机后喊「卡卡」屏幕必须跟着亮
    // ------------------------------------------------------------
    // 根因：WakeUpFromSoftShutdown() 原先只挂在【按键】回调上。语音唤醒
    // 走的是框架 Application 的 HandleWakeWordDetectedEvent，板级这条路径
    // 完全没接上 —— 所以"说关机 → 喊卡卡"时框架进了 listening，但
    // screen_off_ 仍是 true、背光仍是 0，表现就是"有回应却一直黑屏"。
    //
    // 这里用低频轮询兜住，但判据必须严格：
    //   【真唤醒】= 从待机 Idle 跳到活跃态（Listening / Connecting / Speaking）
    // 上一版写成 prev != cur，结果关机回话结束的 speaking -> listening
    // 也被当成唤醒，把刚关掉的屏幕又点亮（日志 231453 黑屏 → 232863 误判）。
    // 断网时框架会在 Connecting 里反复重连，那些跳变 prev 不是 Idle，
    // 自然被排除，不会把黑屏自己点亮。
    //
    // 再加一道 wake_suppress_ms_ 抑制窗口：关机开始后 6 秒内一律不处理
    // 状态跳变，覆盖"再见啦~"回话、goodbye、WiFi 省电切换那一串回落。
    //
    // ① 黑屏态被真唤醒 → WakeUpFromSoftShutdown() 强制亮屏 + 恢复舵机
    // ② 断网 → 【只打日志，不写屏幕】。写 "system" 会覆盖掉框架的
    //    配网/激活提示（激活码、连 WiFi 引导），这正是"激活没有跳转页面"
    //    的板级干扰源。
    //
    // 全程不播音效：内置 OGG 是欢迎语 / 配网提示等人声，既不搭场景，
    // 无 AEC 时还会被麦克风回采让模型接话。反馈全靠亮屏与表情。
    // ============================================================
    static void WakeWordFeedbackTask(void* arg) {
        auto* self = static_cast<OttoRobot*>(arg);
        if (self == nullptr) { vTaskDelete(nullptr); return; }
        auto prev = Application::GetInstance().GetDeviceState();
        int cooldown_ms = 0;
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(200));
            cooldown_ms = cooldown_ms > 200 ? cooldown_ms - 200 : 0;
            if (self->wake_suppress_ms_ > 0) {
                self->wake_suppress_ms_ =
                    self->wake_suppress_ms_ > 200 ? self->wake_suppress_ms_ - 200 : 0;
            }

            auto cur = Application::GetInstance().GetDeviceState();
            // 【真唤醒】= 从【非活跃态】进入【活跃态】。
            // 关键：speaking -> listening（关机回话结束）两边都是活跃态，
            // 不算唤醒 —— 这正是上一版"黑屏后自动亮回来"的误判来源。
            // 写成"是否活跃"的布尔组合，不依赖 kDeviceStateIdle 等具体
            // 枚举值，换固件版本也不会编译失败。
            const bool prev_active =
                (prev == kDeviceStateListening || prev == kDeviceStateConnecting ||
                 prev == kDeviceStateSpeaking);
            const bool cur_active =
                (cur == kDeviceStateListening || cur == kDeviceStateConnecting ||
                 cur == kDeviceStateSpeaking);
            const bool real_wake = cur_active && !prev_active;
            prev = cur;   // 抑制期内也要更新，否则解禁瞬间会拿旧状态误判

            if (self->wake_suppress_ms_ > 0) continue;   // 关机静默窗口
            if (!real_wake || cooldown_ms > 0) continue;
            cooldown_ms = 3000;   // 3 秒冷却，防一次唤醒连续触发多轮

            // 归位期间喊唤醒词：取消关机，别让屏幕在归位完成后又被关掉
            if (self->shutdown_in_progress_) {
                ESP_LOGW(TAG, "语音唤醒命中，取消正在进行的关机序列");
                self->shutdown_in_progress_ = false;
            }

            if (self->screen_off_ || self->backlight_dimmed_) {
                // 两个标志取或：框架可能已把 screen_off_ 清成 false，
                // 但 backlight_dimmed_ 仍为 true，只认前者会漏掉黑屏。
                ESP_LOGI(TAG, "语音唤醒命中（软关机黑屏态）：强制亮屏并恢复舵机");
                self->WakeUpFromSoftShutdown();
                continue;
            }
            // ② 没关机但网络不通：只记日志，绝不动 "system" 文字
            if (WifiManager::GetInstance().GetIpAddress().empty()) {
                ESP_LOGW(TAG, "唤醒词已命中，但当前无网络（不写屏幕，避免覆盖配网/激活提示）");
            }
        }
    }

    static void BootFinishTask(void* arg) {
        auto* self = static_cast<OttoRobot*>(arg);
        const int64_t t0 = esp_timer_get_time();
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(80));
            self->boot_wait_ms_ += 80;
            if (self->BootAdvance()) {
                break;
            }
        }
        ESP_LOGI(TAG, "开机尾巴总耗时 %lld ms", (esp_timer_get_time() - t0) / 1000);
        vTaskDelete(NULL);
    }

    // 返回 true 表示全部阶段做完，任务可以退出
    bool BootAdvance() {
        // 【修复1】终检闸门：归位只许发生一次。
        // BootFinishTask 若在阶段2 的慢外设初始化里被再次调度，上一轮已跑过归位，
        // 这一轮又会把 6 个舵机重新拉一遍，叠加在刚上电的舵机上形成二次浪涌——
        // 这正是日志里 Browmout detector was triggered 的成因之一。
        if (boot_done_) {
            return true;
        }
        // 3 秒兜底：万一网络异常、状态机一直没进 listening，
        // 也不能把音频和舵机饿死，超时强制推进。
        const bool ui_up = boot_phase_ >= kBootUiUp ||
                           Application::GetInstance().GetDeviceState() == kDeviceStateListening ||
                           boot_wait_ms_ >= 3000;

        if (boot_phase_ == kBootEarly) {
            if (!ui_up) {
                return false;
            }
            boot_phase_ = kBootUiUp;
            ESP_LOGI(TAG, "开机阶段：首帧已上屏，补初始化慢外设");

            // AudioCodec 已在构造函数里建完（框架构造函数返回后就要用它装
            // 音频流水线），这里绝不能重复 new，否则 I2S 驱动二次安装会失败。
            if (is_camera_board_) {
                has_camera_ = DetectCamera();
                if (!has_camera_) {
                    ESP_LOGW(TAG, "摄像头版未检测到摄像头，将跳过摄像头初始化");
                }
                if (has_camera_ && !InitializeCamera()) {
                    has_camera_ = false;
                }
            }

            // 舵机控制器要最后建：它注册动作类 MCP 工具，
            // 建早了模型可能在画面还没出来时就下令走路。
            InitializeOttoController();
            InitializeCustomMcpTools();
            return false;
        }

        if (boot_phase_ == kBootUiUp) {
            // 再让画面稳 500ms，舵机才开始动
            if (boot_wait_ms_ < 500) {
                return false;
            }
            boot_phase_ = kBootSettled;
            boot_done_ = true;      // 【修复1】落闸：后续任何重入都直接返回
            ESP_LOGI(TAG, "开机阶段：画面已稳，舵机开始逐个归位");
            OttoController_BootHomeSequence();
            ESP_LOGI(TAG, "开机舵机逐位归位完成");
            // 【按需求】阶段3 只做归位，不再显示"你好，我准备好了"，也不动表情，
            // 归位完成后不打扰已经上屏的画面。
            return true;
        }
        return true;
    }

    // BootShowReady() 已按需求移除：阶段3 归位后不再改画面。

    // ============================================================
    // 【优化 3】屏幕开关封装
    // ============================================================
    void TurnScreenOn() {
        if (GetBacklight() != nullptr) {
            GetBacklight()->RestoreBrightness();
        }
        screen_off_ = false;
        backlight_dimmed_ = false;
    }

    void TurnScreenOff() {
        if (display_ != nullptr) {
            display_->SetChatMessage("system", "");
            SafeEmotion("neutral");
        }
        if (GetBacklight() != nullptr) {
            GetBacklight()->SetBrightness(0);
        }
        screen_off_ = true;
        backlight_dimmed_ = true;
    }

    // ============================================================
    // 【优化 3】唤醒：舵机重新上电 + 自动亮屏
    // 软关机期间 MCU 和麦克风一直在跑，唤醒词照样能触发；
    // 语音链路本身由 Application 处理，这里只负责"把灯打开、把舵机叫醒"。
    // ============================================================
public:
    void WakeUpFromSoftShutdown() {
        // 【修复】这里原来有 `if (!screen_off_) return;` 早退。
        // 语音唤醒路径下 screen_off_ 可能已被别处清掉，早退会让亮屏代码一行都不执行，
        // 表现就是"喊了唤醒词、有回应但屏幕一直是黑的"。
        // 现在改为无条件走完亮屏流程，用 force 区分是否已经处于关机态。
        const bool was_off = screen_off_ || backlight_dimmed_;
        if (!was_off) {
            ESP_LOGI(TAG, "唤醒：未处于软关机态，仍强制亮屏一次");
        } else {
            ESP_LOGI(TAG, "从软关机唤醒（screen_off=%d, 背光熄灭=%d）",
                     screen_off_ ? 1 : 0, backlight_dimmed_ ? 1 : 0);
        }
        // 1. 若闹钟正在播报，唤醒视为"知道了"，直接收尾
        if (alarm_active_) {
            StopAlarmSequence(true);
        }

        // 2. 屏幕先亮，让用户立刻看到反馈
        TurnScreenOn();
        if (display_ != nullptr) {
            SafeEmotion("neutral");
            display_->SetChatMessage("system", "我在，正在复位...");
        }

        // 3. 【按需求】舵机恢复"通电"并走开机式逐位归位
        //    Wakeup() 先解除待机闸门（关机期间 QueueAction 会拒绝所有动作，
        //    舵机确实不动，等同断电）；WakeHomeSequence() 再起独立任务把
        //    6 个舵机逐个错峰拉回中立姿态 —— 和开机阶段三完全一样，
        //    视觉/体感就是"重新开机"，而不是简单地弹一下。
        OttoController_Wakeup();
        OttoController_WakeHomeSequence();

        // 4. 【静音】不播本地音效：内置 OGG 是人声（欢迎语 / 配网提示），
        //    和唤醒场景不搭，且无 AEC 时会被麦克风回采让模型接话。
        ESP_LOGI(TAG, "唤醒触发：屏幕已亮、舵机恢复通电并开始逐位复位（静音）");
    }

private:

    // ============================================================
    // 【优化 2】闹钟：播报 3 次 + 温柔招手
    // 用 tick 定时器驱动状态机，全程不阻塞任何任务，
    // 所以播报期间语音唤醒、按按键、关机都照样能打断。
    // ============================================================
    // 【修复6】节拍回调只负责"起一个任务"，不自己干活。
    // 原来回调直接调 AlarmTick()，而 AlarmTick 里有 vTaskDelay(700ms) 和
    // 一次招手动作（可能持续数秒）。ESP-Timer 是【单个】共享任务，
    // 回调赖着不走，期间所有 esp_timer 用户全部被堵死——
    // 闹钟自己续挂的下一轮、其它组件的定时器都排不上队。
    // 这就是"闹钟只响一声 / 关不掉"的另一个独立成因。
    static void AlarmTickCallback(void* arg) {
        auto* self = static_cast<OttoRobot*>(arg);
        if (self == nullptr) {
            return;
        }
        if (self->alarm_tick_task_ != nullptr) {
            ESP_LOGW(TAG, "上一轮闹钟还没播完，本轮跳过");
            return;
        }
        const BaseType_t rc = xTaskCreate(&OttoRobot::AlarmTickTaskEntry, "otto_alarm_tick",
                                          3072, self, 3, &self->alarm_tick_task_);
        if (rc != pdPASS) {
            ESP_LOGE(TAG, "闹钟播报任务创建失败");
            self->alarm_tick_task_ = nullptr;
        }
    }

    static void AlarmTickTaskEntry(void* arg) {
        auto* self = static_cast<OttoRobot*>(arg);
        if (self != nullptr) {
            self->AlarmTick();
        }
        self->alarm_tick_task_ = nullptr;   // 自清句柄，允许下一轮
        vTaskDelete(nullptr);
    }

    // 挂下一轮播报。delay_ms=0 表示立刻执行第一轮
    void AlarmScheduleNextTick(uint64_t delay_ms) {
        if (!alarm_active_ || alarm_tick_timer_ == nullptr) {
            return;
        }
        esp_timer_stop(alarm_tick_timer_);
        esp_timer_start_once(alarm_tick_timer_, delay_ms * 1000ULL);
    }

    // ======== 按闹钟语义生成播报文本 ========
    // 「起床」「上班」「吃药」「开会」等关键词映射到对应话术；
    // 没命中但有自定义名字时，直接把名字接在「主人，」后面念出来，
    // 这样「接孩子」「交报表」这类闹钟也能按意思播报。
    // 名字为空 / 默认「时间到了」时回落到固定话术「主人，时间到了」。
    static std::string BuildAlarmSpeech(const std::string& name) {
        static const struct { const char* kw; const char* text; } kRules[] = {
            {"起床", "主人，该起床了"}, {"早起", "主人，该起床了"}, {"醒来", "主人，该起床了"},
            {"上班", "主人，该上班了"}, {"工作", "主人，该上班了"}, {"出门", "主人，该上班了"},
            {"下班", "主人，该下班了"},
            {"吃药", "主人，该吃药了"}, {"服药", "主人，该吃药了"},
            {"吃饭", "主人，该吃饭了"}, {"早餐", "主人，该吃饭了"},
            {"午饭", "主人，该吃饭了"}, {"晚餐", "主人，该吃饭了"},
            {"开会", "主人，该开会了"}, {"会议", "主人，该开会了"},
            {"睡觉", "主人，该休息了"}, {"休息", "主人，该休息了"}, {"午睡", "主人，该休息了"},
            {"运动", "主人，该运动了"}, {"健身", "主人，该运动了"}, {"锻炼", "主人，该运动了"},
            {"学习", "主人，该学习了"}, {"看书", "主人，该学习了"}, {"作业", "主人，该学习了"},
        };
        for (const auto& r : kRules) {
            if (name.find(r.kw) != std::string::npos) {
                return r.text;
            }
        }
        if (!name.empty() && name != "时间到了" && name != "闹钟") {
            // 去掉模型常带的「闹钟」「提醒」尾巴，念起来更自然
            std::string clean = name;
            const char* tails[] = {"的闹钟", "闹钟", "提醒"};
            for (const char* t : tails) {
                const size_t pos = clean.rfind(t);
                if (pos != std::string::npos && pos + std::strlen(t) == clean.size()) {
                    clean.erase(pos);
                    break;
                }
            }
            if (!clean.empty()) {
                return "主人，" + clean;
            }
        }
        return "主人，时间到了";
    }

    // 闹钟播报统一入口：屏幕 / 表情 / 日志 + 主动 TTS + 可选离线 OGG。
    // with_voice=false 时只显示屏幕（用于静音轮次 / 调试）。
    void AnnounceAlarmSpeech(const std::string& speech, bool with_voice) {
        if (display_ != nullptr) {
            SafeEmotion("neutral");                 // 不用 excited：表情包里没这张图
            display_->SetChatMessage("system", speech.c_str());
        }
        ESP_LOGI(TAG, "闹钟播报: %s%s", speech.c_str(), with_voice ? "（含语音）" : "（仅屏幕）");

#if OTTO_ALARM_TTS
        if (with_voice) {
            // 【按需求】到点主动 TTS 播报。这是框架标准的"主动提示"入口，
            // 低电量提醒、OTA 提示都用同一条通路，联网时由服务端合成角色音色。
            // 走 OttoAlertDispatch：接口可用就播，不可用自动回退屏幕，
            // 不会因为签名差异让整个固件编译失败。
            // 想彻底静音把文件顶部 OTTO_ALARM_TTS 改成 0。
            OttoAlertDispatch(Application::GetInstance(), "闹钟", speech.c_str(),
                              OttoHasAlert<Application>{});
            ESP_LOGI(TAG, "闹钟语音播报已请求(TTS): %s", speech.c_str());
        }
#endif

#if defined(OTTO_ALARM_OGG)
        if (with_voice) {
            // 可选：断网也能响的本地人声 OGG（内容由你自己录，完全可控）
            Application::GetInstance().PlaySound(OTTO_ALARM_OGG);
            ESP_LOGI(TAG, "闹钟本地语音已播放: %s", OTTO_ALARM_OGG);
        }
#endif
    }

    void AlarmTick() {
        // 【关键】进回调第一件事就是确认自己还该不该播。
        // 关机 / 唤醒 / 重设闹钟都会把 alarm_active_ 置 false 并删掉定时器，
        // 但已派发到 esp_timer 任务的这次回调仍会执行到这里，
        // 若不拦住，就会出现"关机了闹钟还在响"。
        if (!alarm_active_) {
            return;
        }

        // 软关机态被闹钟叫醒：亮屏 + 解除待机闸门。
        // QueueAction 在 is_asleep_ 时会拒绝所有动作（关机后舵机确实不动），
        // 不先 Wakeup() 的话下面那句招手会被直接丢掉，只剩屏幕在闪。
        if (screen_off_ || backlight_dimmed_) {
            TurnScreenOn();
            OttoController_Wakeup();
            ESP_LOGI(TAG, "闹钟在软关机态触发：已亮屏并恢复舵机，开始播报");
        }

        alarm_round_++;
        // 先判超限再打轮次日志：原来会打出难看的「第 4/3 轮」，
        // 实际那一次只是负责收尾，并不播报。
        if (alarm_round_ > kAlarmMaxRounds) {
            ESP_LOGI(TAG, "闹钟已播满 %d 轮，收尾", kAlarmMaxRounds);
            StopAlarmSequence(true);
            return;
        }
        ESP_LOGI(TAG, "闹钟第 %d/%d 轮", alarm_round_, kAlarmMaxRounds);

        // 按闹钟语义生成话术（起床→「主人，该起床了」…），
        // 3 轮都带语音播报：这就是用户要的"到点能说出声音"，
        // 内容与 alarm_name 一致，不再是内置欢迎语那种不相干的人声。
        // 若嫌 3 遍太吵，把 true 改成 (alarm_round_ == 1) 即可只播第 1 轮。
        const std::string speech = BuildAlarmSpeech(alarm_name_);
        AnnounceAlarmSpeech(speech, true);

        // 关机可能在延时期间发生，再确认一次，别在关机后还抬手
        if (!alarm_active_) {
            return;
        }
        OttoController_GentleWave();

        // 本轮收尾，隔 kAlarmIntervalMs 再播下一轮（播满 3 轮由 StopAlarmSequence 收）
        AlarmScheduleNextTick(kAlarmIntervalMs);
    }

    // 停止播报。settle=true 表示收尾时让舵机安静归位
    void StopAlarmSequence(bool settle) {
        // 先置标志：这样已经排进 esp_timer 任务的回调会自行 return，
        // 不会再触发新一轮播报（这是"闹钟关不掉"的根因）
        const bool was_active = alarm_active_;
        alarm_active_ = false;
        alarm_round_  = 0;

        if (alarm_tick_timer_ != nullptr) {
            esp_timer_stop(alarm_tick_timer_);
            esp_timer_delete(alarm_tick_timer_);
            alarm_tick_timer_ = nullptr;
        }
        // 【修复2】等正在播报的那一轮真正退出，再往下走。
        // 标志已经置 false，播报任务会在 700ms 延时后自行结束；这里最多等 1.2 秒。
        // 不等的话，关机任务紧接着就进入待机，而播报任务还在
        // 队列里塞招手动作 —— 唤醒后这些积压动作会突然一起冒出来。
        // 【修复】第 3 轮播完时是【播报任务自己】调进来的，若这里也去等
        // alarm_tick_task_ 退出，就是"任务等自己"，必然白等 1.2 秒再打一条
        // "未在 1.2s 内退出"的假警告。只有从别的上下文（关机/唤醒/重设闹钟）
        // 进来时才需要等它收尾。
        if (alarm_tick_task_ != nullptr && xTaskGetCurrentTaskHandle() != alarm_tick_task_) {
            for (int i = 0; i < 60 && alarm_tick_task_ != nullptr; i++) {
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            if (alarm_tick_task_ != nullptr) {
                ESP_LOGW(TAG, "闹钟播报任务未在 3s 内退出（句柄遗留，不强制删除）");
            }
        }
        if (alarm_timer_ != nullptr) {
            esp_timer_stop(alarm_timer_);
            esp_timer_delete(alarm_timer_);
            alarm_timer_ = nullptr;
        }
        alarm_active_ = false;
        alarm_round_ = 0;

        if (settle && !screen_off_) {
            OttoController_ClearQueue();      // 丢掉还没播完的招手，别攒着一股脑补
            if (display_ != nullptr) {
                SafeEmotion("neutral");
                display_->SetChatMessage("system", "");
            }
        }
        if (was_active) {
            ESP_LOGI(TAG, "闹钟播报结束");
        }
    }

    static void AlarmStartCallback(void* arg) {
        auto* self = static_cast<OttoRobot*>(arg);
        if (self == nullptr) {
            return;
        }
        // 到点了：先清掉单次定时器句柄，再启动播报节拍
        if (self->alarm_timer_ != nullptr) {
            esp_timer_delete(self->alarm_timer_);
            self->alarm_timer_ = nullptr;
        }

        self->alarm_active_ = true;
        self->alarm_round_ = 0;

        esp_timer_create_args_t tick_args = {};
        tick_args.callback = &OttoRobot::AlarmTickCallback;
        tick_args.arg = self;
        tick_args.dispatch_method = ESP_TIMER_TASK;
        tick_args.name = "otto_alarm_tick";

        if (esp_timer_create(&tick_args, &self->alarm_tick_timer_) != ESP_OK) {
            ESP_LOGE(TAG, "闹钟节拍创建失败");
            self->alarm_active_ = false;
            return;
        }
        // 用 oneshot 而不是 periodic：AlarmTick 内部有 vTaskDelay(700ms)，
        // 若用周期定时器，回调会在 esp_timer 任务里堆积，第 2 轮还没跑完第 3 轮又进来，
        // 表现为"只响一声 / 播报错乱 / 收不了尾"。改成每轮自己重新挂下一次。
        self->AlarmScheduleNextTick(0);
        ESP_LOGI(TAG, "闹钟触发，开始 %d 轮播报: %s", OttoRobot::kAlarmMaxRounds,
                 BuildAlarmSpeech(self->alarm_name_).c_str());
    }

    // ============================================================
    // MCP 工具注册
    // ============================================================
    void InitializeCustomMcpTools() {
        auto& mcp_server = McpServer::GetInstance();

        // 1. 闹钟：按名称语义播报 3 次 + 温柔招手
        mcp_server.AddTool(
            "self.Alarm",
            "设置一个闹钟。到点后【设备自动用语音播报三遍】并温柔招手，无需模型再念："
            "“起床/早起”→“主人，该起床了”，“上班/工作/出门”→“主人，该上班了”，"
            "“吃药”→“主人，该吃药了”，“开会”→“主人，该开会了”，"
            "“吃饭/运动/学习”等同理；未匹配时默认“主人，时间到了”，自定义名称念作“主人，<名称>”。"
            "设置时只简短确认一句即可，不要加“你好呀，我的朋友”等寒暄、开场白或额外解释，"
            "也不要提前把提醒内容念出来（到点设备会自己播）。"
            "seconde_from_now: 多少秒后响铃；alarm_name: 闹钟的名称或提醒内容",
            PropertyList({
                Property("seconde_from_now", kPropertyTypeInteger, 10, 0, 86400),
                Property("alarm_name", kPropertyTypeString),
            }),
            [this](const PropertyList& properties) -> ReturnValue {
                int seconds = properties["seconde_from_now"].value<int>();
                std::string name = properties["alarm_name"].value<std::string>();

                if (seconds <= 0) {
                    return ReturnValue("闹钟时间必须大于 0 秒");
                }
                alarm_name_ = name.empty() ? "时间到了" : name;

                // 已有闹钟（含正在播报的）先整体清掉，再重设
                StopAlarmSequence(false);

                esp_timer_create_args_t args = {};
                args.callback = &OttoRobot::AlarmStartCallback;
                args.arg = this;
                args.dispatch_method = ESP_TIMER_TASK;
                args.name = "otto_alarm";

                if (esp_timer_create(&args, &alarm_timer_) != ESP_OK) {
                    return ReturnValue("闹钟创建失败");
                }
                esp_timer_start_once(alarm_timer_, (uint64_t)seconds * 1000000ULL);

                const std::string speech = BuildAlarmSpeech(alarm_name_);
                ESP_LOGI(TAG, "闹钟已设置: %d 秒后 -> %s（到点自动语音播报）",
                         seconds, speech.c_str());
                // 返回一句确定的短确认：既避免空返回时模型自己编出
                // "你好呀，我的朋友"，也不会把提醒内容在【设置时】就念一遍
                // （到点由 AnnounceAlarmSpeech 主动 TTS 播报，内容由 alarm_name 决定）。
                return ReturnValue("闹钟已设置");
            });

        // 2. 关机：先逐位归位（保持亮屏）→ 关屏 → 待机，仅保留语音唤醒
        mcp_server.AddTool(
            "self.Shutdown",
            "关闭机器人。先让 6 个舵机逐个归位复位（期间屏幕保持亮起并显示“正在归位...”），"
            "归位完成后才关屏并让舵机停在中位待机（不播语音、不要复述内容），"
            "只保留语音唤醒，叫一声“卡卡”就能重新开机亮屏。",
            PropertyList(),
            [this](const PropertyList& properties) -> ReturnValue {
                EnterSoftShutdown();
                // 空返回：不回传任何文本给模型，否则模型会自行复述成
                // "好的，我的朋友"这类多余的话。本机不播任何关机提示音。
                return ReturnValue("");
            });
    }

    // ============================================================
    // 【优化 3】软关机：逐位归位 → 关屏 → 待机，只留语音唤醒
    // MCU 与 I2S 麦克风全程不停，所以唤醒词随时可用；
    // 主要省下的是屏幕背光功耗。舵机停在中位（空载保持电流很小），
    // 【不 detach】：避免唤醒时重复 attach 触发 ledc 通道冲突、舵机不出力。
    //
    // 【关机修复】顺序原先是反的：EnterSoftShutdown() 同步就把背光调 0，
    // 后台任务 600ms 后直接收尾，舵机停在最后一个动作的任意姿态
    // —— 用户看到的就是"还没逐个复位就关了屏幕"。
    // 现在严格三段：亮屏显示"正在归位..." → 逐舵机错峰归位（阻塞）→ 关屏 → 待机。
    // ============================================================
    // 关机任务入口（static：符合 TaskFunction_t 的 C 签名）
    static void ShutdownPowerDownTask(void* arg) {
        // 自删 Guard：任何提前 return 的路径都会被析构函数 vTaskDelete(NULL)，不会漏
        struct Guard {
            ~Guard() { vTaskDelete(NULL); }
        } guard;

        OttoRobot* self = static_cast<OttoRobot*>(arg);
        if (self == nullptr) {
            return;
        }
        // 等关机回话播完再动舵机，声音不会被舵机电流噪声盖住
        vTaskDelay(pdMS_TO_TICKS(600));
        // 进入待机前再兜一次闹钟：这 600ms 里可能正好轮到下一轮播报，
        // 若不拦住，会出现"已关机但舵机又抬手招了一下"。
        self->StopAlarmSequence(false);

        // ① 逐舵机错峰归位：阻塞调用，返回时 6 个舵机已全部回到中立姿态。
        //    这段时间屏幕一直亮着，用户能完整看到归位过程。
        OttoController_HomeBeforeSleep();

        // 归位期间用户可能喊了唤醒词把关机取消，此时不要再关屏
        if (!self->shutdown_in_progress_) {
            ESP_LOGW(TAG, "关机序列在归位期间被唤醒取消：保持亮屏，舵机不进待机");
            return;
        }

        // ② 归位完成后才关屏（TurnScreenOff 内部会置 screen_off_ / backlight_dimmed_）
        self->TurnScreenOff();
        ESP_LOGI(TAG, "舵机全部归位完成，屏幕已关");

        // ③ 最后进入待机（不 detach，LEDC 通道保持有效）
        OttoController_Sleep();
        self->shutdown_in_progress_ = false;
        // 不再额外续抑制：黑屏完成后即可喊「卡卡」唤醒。
        // 状态回落已由"非活跃→活跃"判据排除，不会再误判成唤醒。
        ESP_LOGI(TAG, "软关机完成：舵机已归位待机、屏幕已关，等待语音唤醒");
    }

    void EnterSoftShutdown() {
        ESP_LOGI(TAG, "进入软关机序列");

        // 挡住模型连说两次"关机"：起两个任务同时抢舵机会把姿态搅乱
        if (shutdown_in_progress_) {
            ESP_LOGW(TAG, "关机序列已在进行中，忽略重复调用");
            return;
        }
        shutdown_in_progress_ = true;

        // 【修复】开启一段短抑制，只覆盖关机序列自身（回话 + 逐位归位）。
        // 原来设 6000ms，导致黑屏后要等好几秒喊「卡卡」才有反应 ——
        // 用户要的是"保留语音唤醒、屏幕跟着亮"，不能抑制那么久。
        // 误判已由 WakeWordFeedbackTask 的"非活跃→活跃"判据挡住
        // （speaking->listening 两边都是活跃态，不再算唤醒），
        // 所以这里只需盖住关机过程本身约 2.1 秒即可。
        wake_suppress_ms_ = 2500;

        // 1. 闹钟停掉（正在播报也一并收住）。
        //    StopAlarmSequence 会先置 alarm_active_=false 再删定时器，
        //    之后任何残留回调都会自行退出，不会"关机后闹钟又把它叫醒"。
        StopAlarmSequence(false);

        // 2. 立刻清掉动作队列，避免归位期间又插进新动作。
        //    归位本身不走队列（HomeBeforeSleep 直接 MoveSingle），不会被清掉。
        OttoController_ClearQueue();

        // 3. 【关键】屏幕保持亮起，把归位过程显示出来。
        //    原来在这里就 SetBrightness(0) 并置 screen_off_=true，
        //    用户根本看不到舵机复位，感觉是"动作没做完就被掐断"。
        //    关屏推迟到 ShutdownPowerDownTask 归位完成之后。
        if (display_ != nullptr) {
            display_->SetChatMessage("system", "正在归位...");
            SafeEmotion("neutral");
        }
        ESP_LOGI(TAG, "关机已开始：闹钟已停、动作队列已清，屏幕保持亮起等待舵机逐位归位");

        // 4. 后台任务：逐位归位 → 关屏 → 待机。
        //    归位约 1.5 秒，不能卡住 MCP 调用线程（否则语音回话都播不出来）。
        // 【修复】不用捕获 lambda：捕获了 this 的 lambda 无法转成 TaskFunction_t
        // （它要求纯 C 函数指针 void(*)(void*)），会报
        // "cannot convert ... to TaskFunction_t"。
        // 改为 static 成员函数当任务入口，this 走 xTaskCreate 的 pvParameters 传进去。
        xTaskCreate(&OttoRobot::ShutdownPowerDownTask, "otto_shutdown", 3072, this, 3, nullptr);
    }

public:
    const HardwareConfig& GetHardwareConfig() const { return hw_config_; }
    OttoCameraType GetCameraType() const { return camera_type_; }

private:
    static constexpr int kAlarmMaxRounds = 3;      // 播报轮数
    static constexpr int kAlarmIntervalMs = 3200;  // 每轮间隔：说话 + 招手约 2.5s，留余量

    void InitializeWebSocketControlServer() {
        ws_control_server_ = new WebSocketControlServer();
        if (!ws_control_server_->Start(8080)) {
            delete ws_control_server_;
            ws_control_server_ = nullptr;
            return;
        }
    }

    void StartNetwork() override {
        WifiBoard::StartNetwork();
        vTaskDelay(pdMS_TO_TICKS(1000));
        InitializeWebSocketControlServer();
    }

    bool InitializeCamera() {
        if (!has_camera_ || i2c_bus_ == nullptr) {
            return false;
        }

        // 释放检测阶段占用的 I2C 资源，避免与 esp_camera 初始化冲突。
        i2c_del_master_bus(i2c_bus_);
        i2c_bus_ = nullptr;
        // 停止【探测阶段】的 XCLK（TIMER_2 / CHANNEL_2），交由 esp_camera 接管。
        // 【严禁】在这里 ledc_stop 舵机那条定时器 —— 停掉它 6 个舵机引脚
        // 会全部变成 "not usable"，动作就没输出了。
        ledc_stop(LEDC_LOW_SPEED_MODE, kCameraLedcChannel, 0 /*idle_level*/);
        ledc_timer_rst(LEDC_LOW_SPEED_MODE, kCameraLedcTimer);

        camera_config_t config = {};
        // 【修复】esp_camera 接管 XCLK 后同样不能用 TIMER_0 / CHANNEL_0：
        // 原写法是 IDF 相机示例的默认值，但本工程里定时器 0 可能正是舵机
        // 的 50Hz PWM 源，16MHz XCLK 一配就会把舵机频率带跑。
        // 统一沿用探测阶段的 TIMER_2 / CHANNEL_2，全程与舵机隔离。
        config.ledc_channel = LEDC_CHANNEL_2;
        config.ledc_timer = LEDC_TIMER_2;
        config.pin_d0 = CAMERA_D0;
        config.pin_d1 = CAMERA_D1;
        config.pin_d2 = CAMERA_D2;
        config.pin_d3 = CAMERA_D3;
        config.pin_d4 = CAMERA_D4;
        config.pin_d5 = CAMERA_D5;
        config.pin_d6 = CAMERA_D6;
        config.pin_d7 = CAMERA_D7;
        config.pin_xclk = CAMERA_XCLK;
        config.pin_pclk = CAMERA_PCLK;
        config.pin_vsync = CAMERA_VSYNC;
        config.pin_href = CAMERA_HSYNC;
        config.pin_sccb_sda = CAMERA_VERSION_CONFIG.i2c_sda_pin;
        config.pin_sccb_scl = CAMERA_VERSION_CONFIG.i2c_scl_pin;
        config.sccb_i2c_port = 0;
        config.pin_pwdn = CAMERA_PWDN;
        config.pin_reset = CAMERA_RESET;
        config.xclk_freq_hz = CAMERA_XCLK_FREQ;
        config.pixel_format = PIXFORMAT_RGB565;
        config.frame_size = FRAMESIZE_240X240;
        config.jpeg_quality = 12;
        config.fb_count = 1;
        config.fb_location = CAMERA_FB_IN_PSRAM;
        config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

        camera_ = new (std::nothrow) Esp32Camera(config);
        if (camera_ != nullptr && camera_type_ == OTTO_CAMERA_GC2145) {
            // The GC2145 module is mounted 180 degrees relative to the OV sensors.
            camera_->SetHMirror(false);
            camera_->SetVFlip(false);
            ESP_LOGI(TAG, "GC2145 orientation corrected (hmirror=0, vflip=0)");
        }
        return camera_ != nullptr;
    }

public:
    OttoRobot()
        : boot_button_(BOOT_BUTTON_GPIO),
          audio_codec_(nullptr),
          i2c_bus_(nullptr),
          camera_(nullptr),
          is_camera_board_(false),
          has_camera_(false),
          camera_type_(OTTO_CAMERA_NONE),
          alarm_timer_(nullptr),
          alarm_round_(0),
          alarm_active_(false),
          screen_off_(false) {
        // 显式指定 CAMERA / NO_CAMERA 时编译期直接定死（不产生任何 GPIO 操作）；
        // AUTO 时按官方办法探测 GPIO15/16 电平。
        is_camera_board_ = DetectHardwareVersion();
        ESP_LOGI(TAG, "硬件版本: %s（OTTO_HARDWARE_VERSION=%d）",
                 is_camera_board_ ? "摄像头版" : "无摄像头版",
                 (int)OTTO_HARDWARE_VERSION);
#if OTTO_HARDWARE_VERSION != OTTO_VERSION_CAMERA && \
    OTTO_HARDWARE_VERSION != OTTO_VERSION_NO_CAMERA && \
    OTTO_HARDWARE_VERSION != OTTO_VERSION_AUTO
#error \
    "OTTO_HARDWARE_VERSION 设置无效，请使用 OTTO_VERSION_AUTO, OTTO_VERSION_CAMERA 或 OTTO_VERSION_NO_CAMERA"
#endif
#if OTTO_HARDWARE_VERSION == OTTO_VERSION_AUTO
        ESP_LOGI(TAG, "AUTO 模式：板型由探测结果决定，%s",
                 is_camera_board_ ? "已选中 CAMERA_VERSION_CONFIG"
                                  : "已选中 NON_CAMERA_VERSION_CONFIG");
#endif

        if (is_camera_board_) {
            hw_config_ = CAMERA_VERSION_CONFIG;
        } else {
            hw_config_ = NON_CAMERA_VERSION_CONFIG;
        }

        // ===== 构造函数只做「不阻塞的事」，做完立刻返回 =====
        // 【顺序是有讲究的，别随手调换】
        //   1) SPI → LCD：先把显示链路立起来
        //   2) PowerManager：必须在按钮之前，唤醒路径要用它
        //   3) AudioCodec：必须在本函数内建完，框架在构造函数返回后就会
        //      调 GetAudioCodec() 去装音频流水线，晚建等于没声音
        //   4) 背光亮：画面开始出
        //   5) ★ 按钮最后注册 ★，且 boot_ready_ 在它之后立刻置 true
        // 摄像头探测、舵机控制器、MCP 工具仍留在 BootFinishTask 里等首帧。
        InitializeSpi();
        InitializeLcdDisplay();
        InitializePowerManager();
        InitializeAudioCodec();
        ws_control_server_ = nullptr;

        // 【开机先出画面】只亮背光 + 设一个中性表情，不写任何 "system" 文字。
        // 【修复】原来这里写 SetChatMessage("system", "启动中...")，而框架的
        // 配网 / 激活提示（连 WiFi 引导、激活码、二维码）用的正是 system 通道。
        // 板级一写就把激活信息冲掉，表现就是"连 WiFi 激活没有跳转页面"。
        // 首次配网时尤其不能碰：让框架自己把激活页面完整画出来。
        // 顺带消掉 'SetChatMessage called before SetupUI()' 那条警告
        // （没有文字调用，自然不会在 UI 建好前排队）。
        GetBacklight()->RestoreBrightness();   // ← 背光亮，用户立刻看到画面
        if (display_ != nullptr) {
            SafeEmotion("neutral");            // 表情控件独立，不会覆盖文字
        }
        ESP_LOGI(TAG, "开机：背光已亮，system 文字留给框架（配网/激活提示不被覆盖）");

        // 到这里所有成员都已构造完毕，才允许按钮回调生效
        boot_ready_ = true;
        InitializeButtons();

        // 开机尾巴任务：等首帧上屏 → 补摄像头/舵机控制器 → 画面稳了才让舵机归位
        xTaskCreate(BootFinishTask, "otto_boot", 4096, this, 3, nullptr);
        // 语音唤醒板级反馈：黑屏态强制亮屏、断网态给本地提示音
        xTaskCreate(WakeWordFeedbackTask, "otto_wake_fb", 2048, this, 2, nullptr);
    }

    // ★ 表情安全封装 ★
    // 角色提示词若让做一个当前表情包里没有的名字（例如 robot_2），
    // EmojiCollection 会打 "Emoji not found" 并画出空白帧。这里先做一次
    // 白名单收敛，未知名字一律回退 neutral：既消掉警告，也不留白屏。
    void SafeEmotion(const char* name) {
        if (display_ == nullptr || name == nullptr) return;
        static const char* const kKnown[] = {
            "neutral", "happy", "sad", "angry", "surprised", "thinking"
        };
        bool ok = false;
        for (const char* k : kKnown) {
            if (::strcmp(name, k) == 0) { ok = true; break; }
        }
        display_->SetEmotion(ok ? name : "neutral");
    }

    virtual AudioCodec* GetAudioCodec() override { return audio_codec_; }
    virtual Display* GetDisplay() override { return display_; }

    virtual Backlight* GetBacklight() override {
        static PwmBacklight* backlight = nullptr;
        if (backlight == nullptr) {
            backlight =
                new PwmBacklight(hw_config_.display_backlight_pin, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
        }
        return backlight;
    }

    bool GetBatteryLevel(int& level, bool& charging, bool& discharging) override {
        level = 100;
        charging = false;
        discharging = true;  // 保持放电状态即可，100% 不会触发低电量拦截
        return true;
    }

    virtual Camera* GetCamera() override { return has_camera_ ? camera_ : nullptr; }
};

DECLARE_BOARD(OttoRobot);
