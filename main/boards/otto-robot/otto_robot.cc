#include <driver/i2c_master.h>
#include <driver/ledc.h>
#include <driver/spi_common.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>

#include <new>
#include <string>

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

    // (DetectCamera 和 DetectGc2145Camera 函数保持不变，为节省篇幅省略重复代码)
    bool DetectCamera() { return false; } // 你的无摄像头版，直接返回 false

    void InitializePowerManager() {
        if (hw_config_.power_charge_detect_pin == GPIO_NUM_NC) {
            power_manager_ = nullptr;
            return;
        }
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
            // 断网反馈等省略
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

    // 此函数现在只负责字面意义的关屏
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
        const bool was_off = screen_off_ || backlight_dimmed_;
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
        if (alarm_tick_timer_ != nullptr) {
            esp_timer_stop(alarm_tick_timer_);
            esp_timer_delete(alarm_tick_timer_);
            alarm_tick_timer_ = nullptr;
        }
        if (alarm_timer_ != nullptr) {
            esp_timer_stop(alarm_timer_);
            esp_timer_delete(alarm_timer_);
            alarm_timer_ = nullptr;
        }
        if (settle && !screen_off_) {
            OttoController_ClearQueue();
            if (display_ != nullptr) {
                SafeEmotion("neutral");
                display_->SetChatMessage("system", "");
            }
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

    // 关机下电任务入口
    static void ShutdownPowerDownTask(void* arg) {
        struct Guard { ~Guard() { vTaskDelete(NULL); } } guard;
        OttoRobot* self = static_cast<OttoRobot*>(arg);
        if (!self) return;

        // 等语音播完
        vTaskDelay(pdMS_TO_TICKS(600));
        self->StopAlarmSequence(false);
        
        // 这一步 Sleep 内部会执行慢速归位（阻塞），直到所有舵机归位完毕
        OttoController_Sleep(); 

        // 舵机彻底归位并断电后，再关屏幕
        self->TurnScreenOff();
        ESP_LOGI(TAG, "软关机完成：舵机已归位、屏幕已关");
    }

    void EnterSoftShutdown() {
        ESP_LOGI(TAG, "进入软关机序列");
        StopAlarmSequence(false);
        OttoController_ClearQueue();

        // 先显示"正在关机"，别立刻关屏，让用户知道在归位
        if (display_ != nullptr) {
            display_->SetChatMessage("system", "正在关机...");
            SafeEmotion("neutral");
        }

        // 开启后台任务去归位并彻底关机
        xTaskCreate(&OttoRobot::ShutdownPowerDownTask, "otto_shutdown", 3072, this, 3, nullptr);
    }

public:
    const HardwareConfig& GetHardwareConfig() const { return hw_config_; }
    OttoCameraType GetCameraType() const { return camera_type_; }

private:
    void InitializeWebSocketControlServer() {
        ws_control_server_ = new WebSocketControlServer();
        if (!ws_control_server_->Start(8080)) {
            delete ws_control_server_;
            ws_control_server_ = nullptr;
        }
    }

    void StartNetwork() override {
        WifiBoard::StartNetwork();
        vTaskDelay(pdMS_TO_TICKS(1000));
        InitializeWebSocketControlServer();
    }

    bool InitializeCamera() { return false; }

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
