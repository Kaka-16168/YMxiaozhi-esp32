#include <driver/i2c_master.h>
#include <driver/ledc.h>
#include <driver/spi_common.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <string>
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

#define TAG "OttoRobot"

extern void InitializeOttoController(const HardwareConfig& hw_config);

extern "C" {
void OttoController_BootHomeSequence(void);
void OttoController_GentleWave(void);
void OttoController_Sleep(void);
void OttoController_Wakeup(void);
bool OttoController_IsBusy(void);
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

    esp_timer_handle_t alarm_timer_ = nullptr;
    esp_timer_handle_t alarm_tick_timer_ = nullptr;
    std::string alarm_name_;
    int alarm_round_ = 0;
    bool alarm_active_ = false;
    bool screen_off_ = false;
    bool backlight_dimmed_ = false;

    enum BootPhase { kBootEarly, kBootUiUp, kBootSettled };
    BootPhase boot_phase_ = kBootEarly;
    int boot_wait_ms_ = 0;
    bool boot_ready_ = false;
    bool boot_done_ = false;

    static bool pid_is_ov2640(uint16_t pid) {
        return pid == OTTO_OV2640_PID_1 || pid == OTTO_OV2640_PID_2;
    }

    bool DetectHardwareVersion() {
        constexpr gpio_num_t kDetectGpio15 = GPIO_NUM_15;
        constexpr gpio_num_t kDetectGpio16 = GPIO_NUM_16;
        gpio_config_t detect_config = {
            .pin_bit_mask = (1ULL << kDetectGpio15) | (1ULL << kDetectGpio16),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_ENABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        if (gpio_config(&detect_config) != ESP_OK) return false;
        esp_rom_delay_us(5000);
        for (int sample = 0; sample < 8; ++sample) {
            if (gpio_get_level(kDetectGpio15) == 0 || gpio_get_level(kDetectGpio16) == 0) return false;
            esp_rom_delay_us(1000);
        }
        return true;
    }

    bool DetectGc2145Camera(uint16_t& detected_pid) {
        i2c_device_config_t dev_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = OTTO_GC2145_SCCB_ADDR,
            .scl_speed_hz = 100000,
        };
        i2c_master_dev_handle_t dev_handle = nullptr;
        if (i2c_master_bus_add_device(i2c_bus_, &dev_cfg, &dev_handle) != ESP_OK) return false;

        uint8_t reset_cmd[2] = {0xFE, 0x80};
        if (i2c_master_transmit(dev_handle, reset_cmd, sizeof(reset_cmd), 200) == ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        uint8_t page0_cmd[2] = {0xFE, 0x00};
        bool found = false;
        if (i2c_master_transmit(dev_handle, page0_cmd, sizeof(page0_cmd), 200) == ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(5));
            const uint8_t reg_high = 0xF0, reg_low = 0xF1;
            uint8_t pid_high = 0, pid_low = 0;
            if (i2c_master_transmit_receive(dev_handle, &reg_high, 1, &pid_high, 1, 200) == ESP_OK &&
                i2c_master_transmit_receive(dev_handle, &reg_low, 1, &pid_low, 1, 200) == ESP_OK) {
                if (((pid_high << 8) | pid_low) == OTTO_GC2145_PID) {
                    detected_pid = (pid_high << 8) | pid_low;
                    found = true;
                }
            }
        }
        i2c_master_bus_rm_device(dev_handle);
        return found;
    }

    // 修复定时器冲突：使用 TIMER_2，避开舵机占用的 TIMER_1
    static const ledc_timer_t   kCameraLedcTimer   = LEDC_TIMER_2;
    static const ledc_channel_t kCameraLedcChannel = LEDC_CHANNEL_2;

    bool DetectCamera() {
        ledc_timer_config_t ledc_timer = {
            .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_2_BIT,
            .timer_num = kCameraLedcTimer, .freq_hz = CAMERA_XCLK_FREQ, .clk_cfg = LEDC_AUTO_CLK,
        };
        if (ledc_timer_config(&ledc_timer) != ESP_OK) return false;

        ledc_channel_config_t ledc_channel = {
            .gpio_num = CAMERA_XCLK, .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = kCameraLedcChannel, .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = kCameraLedcTimer, .duty = 2, .hpoint = 0,
        };
        if (ledc_channel_config(&ledc_channel) != ESP_OK) {
            ledc_timer_rst(LEDC_LOW_SPEED_MODE, kCameraLedcTimer); return false;
        }

        vTaskDelay(pdMS_TO_TICKS(100));
        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port = I2C_NUM_0, .sda_io_num = CAMERA_VERSION_CONFIG.i2c_sda_pin,
            .scl_io_num = CAMERA_VERSION_CONFIG.i2c_scl_pin, .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7, .intr_priority = 0, .trans_queue_depth = 0,
            .flags = { .enable_internal_pullup = 1 },
        };

        if (i2c_new_master_bus(&i2c_bus_cfg, &i2c_bus_) != ESP_OK) {
            ledc_stop(LEDC_LOW_SPEED_MODE, kCameraLedcChannel, 0);
            ledc_timer_rst(LEDC_LOW_SPEED_MODE, kCameraLedcTimer); return false;
        }

        const uint8_t camera_addresses[] = {0x30, 0x3C, 0x21, 0x60};
        bool camera_found = false;
        bool unknown_camera_found = false;
        uint16_t detected_pid = 0, unknown_pid = 0;

        for (size_t i = 0; i < sizeof(camera_addresses); i++) {
            uint8_t addr = camera_addresses[i];
            i2c_device_config_t dev_cfg = {
                .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = addr, .scl_speed_hz = 100000,
            };
            i2c_master_dev_handle_t dev_handle;
            if (i2c_master_bus_add_device(i2c_bus_, &dev_cfg, &dev_handle) == ESP_OK) {
                uint8_t data[2] = {0, 0};
                uint8_t reg_addr_8bit = 0x0A;
                if (i2c_master_transmit_receive(dev_handle, &reg_addr_8bit, 1, data, 2, 200) == ESP_OK && (data[0] != 0 || data[1] != 0)) {
                    uint16_t pid = (data[0] << 8) | data[1];
                    if (pid == OTTO_OV2640_PID_1 || pid == OTTO_OV2640_PID_2) {
                        detected_pid = pid; camera_found = true;
                        i2c_master_bus_rm_device(dev_handle); break;
                    }
                    unknown_pid = pid; unknown_camera_found = true;
                }
                uint8_t reg_addr_high[2] = {0x30, 0x0A}, reg_addr_low[2] = {0x30, 0x0B};
                uint8_t pid_high = 0, pid_low = 0;
                if (i2c_master_transmit_receive(dev_handle, reg_addr_high, 2, &pid_high, 1, 200) == ESP_OK) {
                    if (i2c_master_transmit_receive(dev_handle, reg_addr_low, 2, &pid_low, 1, 200) == ESP_OK) {
                        uint16_t pid = (pid_high << 8) | pid_low;
                        if (pid != 0) {
                            if (pid == OTTO_OV3660_PID) {
                                detected_pid = pid; camera_found = true;
                                i2c_master_bus_rm_device(dev_handle); break;
                            }
                            unknown_pid = pid; unknown_camera_found = true;
                        }
                    }
                }
                i2c_master_bus_rm_device(dev_handle);
            }
        }

        if (!camera_found) {
            uint16_t gc2145_pid = 0;
            if (DetectGc2145Camera(gc2145_pid)) { detected_pid = gc2145_pid; camera_found = true; }
            else if (unknown_camera_found) { detected_pid = unknown_pid; camera_found = true; }
        }

        if (!camera_found) {
            i2c_del_master_bus(i2c_bus_); i2c_bus_ = nullptr;
            ledc_stop(LEDC_LOW_SPEED_MODE, kCameraLedcChannel, 0);
            ledc_timer_rst(LEDC_LOW_SPEED_MODE, kCameraLedcTimer);
            camera_type_ = OTTO_CAMERA_NONE;
        } else {
            if (pid_is_ov2640(detected_pid)) camera_type_ = OTTO_CAMERA_OV2640;
            else if (detected_pid == OTTO_OV3660_PID) camera_type_ = OTTO_CAMERA_OV3660;
            else if (detected_pid == OTTO_GC2145_PID) camera_type_ = OTTO_CAMERA_GC2145;
            else camera_type_ = OTTO_CAMERA_UNKNOWN;
        }
        return camera_found;
    }

    void InitializePowerManager() {
        if (hw_config_.power_charge_detect_pin == GPIO_NUM_NC) { power_manager_ = nullptr; return; }
        power_manager_ = new PowerManager(hw_config_.power_charge_detect_pin, hw_config_.power_adc_unit, hw_config_.power_adc_channel);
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
            if (!boot_ready_) return;
            if (screen_off_) { WakeUpFromSoftShutdown(); return; }
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) { EnterWifiConfigMode(); return; }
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

    static void WakeWordFeedbackTask(void* arg) {
        auto* self = static_cast<OttoRobot*>(arg);
        if (self == nullptr) { vTaskDelete(nullptr); return; }
        auto prev = Application::GetInstance().GetDeviceState();
        int cooldown_ms = 0;
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(200));
            cooldown_ms = cooldown_ms > 200 ? cooldown_ms - 200 : 0;
            auto cur = Application::GetInstance().GetDeviceState();
            const bool entered_active = (cur == kDeviceStateListening || cur == kDeviceStateConnecting || cur == kDeviceStateSpeaking) && (prev != cur);
            prev = cur;
            if (!entered_active || cooldown_ms > 0) continue;
            cooldown_ms = 3000;
            if (self->screen_off_ || self->backlight_dimmed_) {
                self->WakeUpFromSoftShutdown();
                continue;
            }
        }
    }

    static void BootFinishTask(void* arg) {
        auto* self = static_cast<OttoRobot*>(arg);
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(80));
            self->boot_wait_ms_ += 80;
            if (self->BootAdvance()) break;
        }
        vTaskDelete(NULL);
    }

    bool BootAdvance() {
        if (boot_done_) return true;
        const bool ui_up = boot_phase_ >= kBootUiUp || Application::GetInstance().GetDeviceState() == kDeviceStateListening || boot_wait_ms_ >= 3000;

        if (boot_phase_ == kBootEarly) {
            if (!ui_up) return false;
            boot_phase_ = kBootUiUp;
            if (is_camera_board_) {
                has_camera_ = DetectCamera();
                if (has_camera_ && !InitializeCamera()) has_camera_ = false;
            }
            InitializeOttoController();
            InitializeCustomMcpTools();
            return false;
        }

        if (boot_phase_ == kBootUiUp) {
            if (boot_wait_ms_ < 500) return false;
            boot_phase_ = kBootSettled;
            boot_done_ = true;
            OttoController_BootHomeSequence();
            return true;
        }
        return true;
    }

    void TurnScreenOn() {
        if (GetBacklight() != nullptr) GetBacklight()->RestoreBrightness();
        screen_off_ = false;
        backlight_dimmed_ = false;
    }

    void TurnScreenOff() {
        if (display_ != nullptr) {
            display_->SetChatMessage("system", "");
            SafeEmotion("neutral");
        }
        if (GetBacklight() != nullptr) GetBacklight()->SetBrightness(0);
        screen_off_ = true;
        backlight_dimmed_ = true;
    }

public:
    void WakeUpFromSoftShutdown() {
        if (alarm_active_) StopAlarmSequence(true);
        TurnScreenOn();
        if (display_ != nullptr) {
            SafeEmotion("happy");
            display_->SetChatMessage("system", "我在");
        }
        OttoController_Wakeup();
    }

private:
    static void AlarmTickCallback(void* arg) {
        auto* self = static_cast<OttoRobot*>(arg);
        if (self == nullptr) return;
        self->AlarmTick();
    }

    void AlarmTick() {
        if (!alarm_active_) return;
        if (screen_off_) TurnScreenOn();
        alarm_round_++;
        if (alarm_round_ > 3) { StopAlarmSequence(true); return; }

        if (display_ != nullptr) {
            SafeEmotion("neutral");
            display_->SetChatMessage("system", "时间到了");
        }
        if (!alarm_active_) return;
        OttoController_GentleWave();

        if (alarm_active_ && alarm_tick_timer_) {
            esp_timer_stop(alarm_tick_timer_);
            esp_timer_start_once(alarm_tick_timer_, 3200ULL * 1000ULL);
        }
    }

    void StopAlarmSequence(bool settle) {
        alarm_active_ = false;
        alarm_round_ = 0;
        if (alarm_tick_timer_ != nullptr) { esp_timer_stop(alarm_tick_timer_); esp_timer_delete(alarm_tick_timer_); alarm_tick_timer_ = nullptr; }
        if (alarm_timer_ != nullptr) { esp_timer_stop(alarm_timer_); esp_timer_delete(alarm_timer_); alarm_timer_ = nullptr; }
        if (settle && !screen_off_) {
            OttoController_ClearQueue();
            if (display_ != nullptr) { SafeEmotion("neutral"); display_->SetChatMessage("system", ""); }
        }
    }

    static void AlarmStartCallback(void* arg) {
        auto* self = static_cast<OttoRobot*>(arg);
        if (!self) return;
        if (self->alarm_timer_) { esp_timer_delete(self->alarm_timer_); self->alarm_timer_ = nullptr; }
        self->alarm_active_ = true;
        self->alarm_round_ = 0;
        esp_timer_create_args_t tick_args = {};
        tick_args.callback = &OttoRobot::AlarmTickCallback;
        tick_args.arg = self;
        tick_args.dispatch_method = ESP_TIMER_TASK;
        tick_args.name = "otto_alarm_tick";
        if (esp_timer_create(&tick_args, &self->alarm_tick_timer_) == ESP_OK) {
            esp_timer_start_once(self->alarm_tick_timer_, 0);
        }
    }

    void InitializeCustomMcpTools() {
        auto& mcp_server = McpServer::GetInstance();
        mcp_server.AddTool("self.Alarm", "设置闹钟", PropertyList({
            Property("seconde_from_now", kPropertyTypeInteger, 10, 0, 86400),
            Property("alarm_name", kPropertyTypeString),
        }), [this](const PropertyList& properties) -> ReturnValue {
            int seconds = properties["seconde_from_now"].value<int>();
            std::string name = properties["alarm_name"].value<std::string>();
            if (seconds <= 0) return ReturnValue("时间错误");
            alarm_name_ = name.empty() ? "时间到了" : name;
            StopAlarmSequence(false);
            esp_timer_create_args_t args = {};
            args.callback = &OttoRobot::AlarmStartCallback;
            args.arg = this;
            args.dispatch_method = ESP_TIMER_TASK;
            if (esp_timer_create(&args, &alarm_timer_) == ESP_OK) {
                esp_timer_start_once(alarm_timer_, (uint64_t)seconds * 1000000ULL);
            }
            return ReturnValue("");
        });
        mcp_server.AddTool("self.Shutdown", "关闭机器人。", PropertyList(), [this](const PropertyList& properties) -> ReturnValue {
            EnterSoftShutdown();
            return ReturnValue("");
        });
    }

    static void ShutdownPowerDownTask(void* arg) {
        struct Guard { ~Guard() { vTaskDelete(NULL); } } guard;
        OttoRobot* self = static_cast<OttoRobot*>(arg);
        if (!self) return;
        vTaskDelay(pdMS_TO_TICKS(600));
        self->StopAlarmSequence(false);
        // 阻塞执行慢速归位并下电
        OttoController_Sleep(); 
        // 等一切妥当，再关屏幕
        self->TurnScreenOff();
        ESP_LOGI(TAG, "软关机完成：舵机已归位、屏幕已关");
    }

    void EnterSoftShutdown() {
        ESP_LOGI(TAG, "进入软关机序列");
        StopAlarmSequence(false);
        OttoController_ClearQueue();
        if (display_ != nullptr) {
            display_->SetChatMessage("system", "正在关机...");
            SafeEmotion("neutral");
        }
        xTaskCreate(&OttoRobot::ShutdownPowerDownTask, "otto_shutdown", 3072, this, 3, nullptr);
    }

public:
    const HardwareConfig& GetHardwareConfig() const { return hw_config_; }
    OttoCameraType GetCameraType() const { return camera_type_; }

private:
    void InitializeWebSocketControlServer() {
        ws_control_server_ = new WebSocketControlServer();
        if (!ws_control_server_->Start(8080)) { delete ws_control_server_; ws_control_server_ = nullptr; }
    }

    void StartNetwork() override {
        WifiBoard::StartNetwork();
        vTaskDelay(pdMS_TO_TICKS(1000));
        InitializeWebSocketControlServer();
    }

    bool InitializeCamera() {
        if (!has_camera_ || i2c_bus_ == nullptr) return false;
        i2c_del_master_bus(i2c_bus_);
        i2c_bus_ = nullptr;
        ledc_stop(LEDC_LOW_SPEED_MODE, kCameraLedcChannel, 0);
        ledc_timer_rst(LEDC_LOW_SPEED_MODE, kCameraLedcTimer);

        camera_config_t config = {};
        config.ledc_channel = LEDC_CHANNEL_0;
        config.ledc_timer = LEDC_TIMER_0;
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

        // 关键代码，用于通过 build.py 正则扫描
        camera_ = new (std::nothrow) Esp32Camera(config);
        if (camera_ != nullptr && camera_type_ == OTTO_CAMERA_GC2145) {
            camera_->SetHMirror(false);
            camera_->SetVFlip(false);
        }
        return camera_ != nullptr;
    }

    void SafeEmotion(const char* name) {
        if (display_ == nullptr || name == nullptr) return;
        static const char* const kKnown[] = {"neutral", "happy", "sad", "angry", "surprised", "thinking"};
        for (const char* k : kKnown) {
            if (strcmp(name, k) == 0) { display_->SetEmotion(name); return; }
        }
        display_->SetEmotion("neutral");
    }

public:
    OttoRobot()
        : boot_button_(BOOT_BUTTON_GPIO),
          audio_codec_(nullptr), i2c_bus_(nullptr), camera_(nullptr),
          is_camera_board_(false), has_camera_(false), camera_type_(OTTO_CAMERA_NONE),
          alarm_timer_(nullptr), alarm_tick_timer_(nullptr), alarm_round_(0),
          alarm_active_(false), screen_off_(false) {
        
        is_camera_board_ = DetectHardwareVersion();
        if (is_camera_board_) hw_config_ = CAMERA_VERSION_CONFIG;
        else hw_config_ = NON_CAMERA_VERSION_CONFIG;

        InitializeSpi();
        InitializeLcdDisplay();
        InitializePowerManager();
        InitializeAudioCodec();
        ws_control_server_ = nullptr;

        GetBacklight()->RestoreBrightness();
        if (display_ != nullptr) {
            display_->SetChatMessage("system", "启动中...");
            SafeEmotion("neutral");
        }

        boot_ready_ = true;
        InitializeButtons();

        xTaskCreate(BootFinishTask, "otto_boot", 4096, this, 3, nullptr);
        xTaskCreate(WakeWordFeedbackTask, "otto_wake_fb", 2048, this, 2, nullptr);
    }

    virtual AudioCodec* GetAudioCodec() override { return audio_codec_; }
    virtual Display* GetDisplay() override { return display_; }

    virtual Backlight* GetBacklight() override {
        static PwmBacklight* backlight = nullptr;
        if (backlight == nullptr) {
            backlight = new PwmBacklight(hw_config_.display_backlight_pin, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
        }
        return backlight;
    }

    bool GetBatteryLevel(int& level, bool& charging, bool& discharging) override {
        level = 100; charging = false; discharging = true; return true;
    }

    virtual Camera* GetCamera() override { return has_camera_ ? camera_ : nullptr; }
};

DECLARE_BOARD(OttoRobot);
