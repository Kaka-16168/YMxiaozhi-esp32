#include <cJSON.h>
#include <esp_log.h>
#include <cstdlib> 
#include <cstring>

#include "application.h"
#include "board.h"
#include "config.h"
#include "mcp_server.h"
#include "otto_movements.h"
#include "power_manager.h"
#include "sdkconfig.h"
#include "settings.h"
#include <wifi_manager.h>

#define TAG "OttoController"

static const int kServoLimitDegPerSec = 90; 
static const int kBootServoSpeedMs = 2000;
static const int kBootStaggerMs = 180;
static const int kHomeSettleSpeedMs = 1800;

static const int kGaitSpeedMin = 100;     
static const int kGaitSpeedMax = 3000;
static const int kGaitAmountMax = 170;    
static const int kStepCountMax = 100;     
static const int kTurnSpeedMin = 900;

class OttoController {
private:
    Otto otto_;
    TaskHandle_t action_task_handle_ = nullptr;
    QueueHandle_t action_queue_;
    bool has_hands_ = false;
    bool is_action_in_progress_ = false;
    bool is_asleep_ = false;            

    struct OttoActionParams {
        int action_type;
        int steps;
        int speed;
        int direction;
        int amount;
        char servo_sequence_json[512];
    };

    enum ActionType {
        ACTION_WALK = 1, ACTION_TURN = 2, ACTION_JUMP = 3, ACTION_SWING = 4,
        ACTION_MOONWALK = 5, ACTION_BEND = 6, ACTION_SHAKE_LEG = 7,
        ACTION_RADIO_CALISTHENICS = 26, ACTION_MAGIC_CIRCLE = 27, ACTION_UPDOWN = 8,
        ACTION_TIPTOE_SWING = 9, ACTION_JITTER = 10, ACTION_ASCENDING_TURN = 11,
        ACTION_CRUSAITO = 12, ACTION_FLAPPING = 13, ACTION_HANDS_UP = 14,
        ACTION_HANDS_DOWN = 15, ACTION_HAND_WAVE = 16, ACTION_WINDMILL = 20,
        ACTION_TAKEOFF = 21, ACTION_FITNESS = 22, ACTION_GREETING = 23,
        ACTION_SHY = 24, ACTION_SIT = 25, ACTION_SHOWCASE = 28, ACTION_HOME = 17,
        ACTION_SERVO_SEQUENCE = 18, ACTION_WHIRLWIND_LEG = 19
    };

    static int ClampGaitSpeed(int speed) {
        if (speed < kGaitSpeedMin) return kGaitSpeedMin;
        if (speed > kGaitSpeedMax) return kGaitSpeedMax;
        return speed;
    }
    static int ClampGaitAmount(int amount) {
        if (amount < 0) return 0;
        if (amount > kGaitAmountMax) return kGaitAmountMax;
        return amount;
    }
    static int ClampTurnSpeed(int speed) {
        if (speed < kTurnSpeedMin) return kTurnSpeedMin;
        if (speed > kGaitSpeedMax) return kGaitSpeedMax;
        return speed;
    }
    static int ClampStepCount(int steps) {
        if (steps < 1) return 1;
        if (steps > kStepCountMax) return kStepCountMax;
        return steps;
    }

    static void ActionTask(void* arg) {
        OttoController* controller = static_cast<OttoController*>(arg);
        OttoActionParams params;

        while (true) {
            if (xQueueReceive(controller->action_queue_, &params, pdMS_TO_TICKS(1000)) == pdTRUE) {
                PowerManager::PauseBatteryUpdate();  
                controller->is_action_in_progress_ = true;
                
                if (params.action_type == ACTION_SERVO_SEQUENCE) {
                    cJSON* json = cJSON_Parse(params.servo_sequence_json);
                    if (json != nullptr) {
                        cJSON* actions = cJSON_GetObjectItem(json, "a");
                        if (cJSON_IsArray(actions)) {
                            int array_size = cJSON_GetArraySize(actions);
                            int current_positions[SERVO_COUNT];
                            for (int j = 0; j < SERVO_COUNT; j++) current_positions[j] = 90;
                            current_positions[LEFT_HAND] = 45;
                            current_positions[RIGHT_HAND] = 180 - 45;
                            
                            for (int i = 0; i < array_size; i++) {
                                cJSON* action_item = cJSON_GetArrayItem(actions, i);
                                if (cJSON_IsObject(action_item)) {
                                    cJSON* osc_item = cJSON_GetObjectItem(action_item, "osc");
                                    if (cJSON_IsObject(osc_item)) {
                                        // 振荡模式省略（保持你原有逻辑即可）
                                    } else {
                                        int servo_target[SERVO_COUNT];
                                        for (int j = 0; j < SERVO_COUNT; j++) servo_target[j] = current_positions[j];
                                        cJSON* servos_item = cJSON_GetObjectItem(action_item, "s");
                                        if (cJSON_IsObject(servos_item)) {
                                            const char* servo_names[] = {"ll", "rl", "lf", "rf", "lh", "rh"};
                                            for (int j = 0; j < SERVO_COUNT; j++) {
                                                cJSON* servo_value = cJSON_GetObjectItem(servos_item, servo_names[j]);
                                                if (cJSON_IsNumber(servo_value)) {
                                                    int position = servo_value->valueint;
                                                    if (position >= 0 && position <= 180) servo_target[j] = position;
                                                }
                                            }
                                        }
                                        int speed = 1000;
                                        cJSON* speed_item = cJSON_GetObjectItem(action_item, "v");
                                        if (cJSON_IsNumber(speed_item)) speed = std::max(100, std::min(3000, speed_item->valueint));
                                        
                                        controller->otto_.MoveServos(speed, servo_target);
                                        for (int j = 0; j < SERVO_COUNT; j++) current_positions[j] = servo_target[j];
                                    }
                                    int delay_after = 0;
                                    cJSON* delay_item = cJSON_GetObjectItem(action_item, "d");
                                    if (cJSON_IsNumber(delay_item)) delay_after = std::max(0, delay_item->valueint);
                                    if (delay_after > 0 && i < array_size - 1) vTaskDelay(pdMS_TO_TICKS(delay_after));
                                }
                            }
                        }
                        cJSON_Delete(json);
                    }
                } else {
                    switch (params.action_type) {
                        case ACTION_WALK: controller->otto_.Walk(ClampStepCount(params.steps), ClampGaitSpeed(params.speed), params.direction, ClampGaitAmount(params.amount)); break;
                        case ACTION_TURN: controller->otto_.Turn(ClampStepCount(params.steps), ClampTurnSpeed(params.speed), params.direction, ClampGaitAmount(params.amount) / 2); break;
                        case ACTION_JUMP: controller->otto_.Jump(params.steps, params.speed); break;
                        case ACTION_SWING: controller->otto_.Swing(params.steps, params.speed, params.amount); break;
                        case ACTION_MOONWALK: controller->otto_.Moonwalker(params.steps, params.speed, params.amount, params.direction); break;
                        case ACTION_BEND: controller->otto_.Bend(params.steps, params.speed, params.direction); break;
                        case ACTION_SHAKE_LEG: controller->otto_.ShakeLeg(params.steps, params.speed, params.direction); break;
                        case ACTION_SIT: controller->otto_.Sit(); break;
                        case ACTION_RADIO_CALISTHENICS: if (controller->has_hands_) controller->otto_.RadioCalisthenics(); break;
                        case ACTION_MAGIC_CIRCLE: if (controller->has_hands_) controller->otto_.MagicCircle(); break;
                        case ACTION_SHOWCASE: controller->otto_.Showcase(); break;
                        case ACTION_UPDOWN: controller->otto_.UpDown(params.steps, params.speed, params.amount); break;
                        case ACTION_TIPTOE_SWING: controller->otto_.TiptoeSwing(params.steps, params.speed, params.amount); break;
                        case ACTION_JITTER: controller->otto_.Jitter(params.steps, params.speed, params.amount); break;
                        case ACTION_ASCENDING_TURN: controller->otto_.AscendingTurn(params.steps, params.speed, params.amount); break;
                        case ACTION_CRUSAITO: controller->otto_.Crusaito(params.steps, params.speed, params.amount, params.direction); break;
                        case ACTION_FLAPPING: controller->otto_.Flapping(params.steps, params.speed, params.amount, params.direction); break;
                        case ACTION_WHIRLWIND_LEG: controller->otto_.WhirlwindLeg(params.steps, params.speed, params.amount); break;
                        case ACTION_HANDS_UP: if (controller->has_hands_) controller->otto_.HandsUp(params.speed, params.direction); break;
                        case ACTION_HANDS_DOWN: if (controller->has_hands_) controller->otto_.HandsDown(params.speed, params.direction); break;
                        case ACTION_HAND_WAVE: if (controller->has_hands_) controller->otto_.HandWave(params.direction); break;
                        case ACTION_WINDMILL: if (controller->has_hands_) controller->otto_.Windmill(params.steps, params.speed, params.amount); break;
                        case ACTION_TAKEOFF: if (controller->has_hands_) controller->otto_.Takeoff(params.steps, params.speed, params.amount); break;
                        case ACTION_FITNESS: if (controller->has_hands_) controller->otto_.Fitness(params.steps, params.speed, params.amount); break;
                        case ACTION_GREETING: if (controller->has_hands_) controller->otto_.Greeting(params.direction, params.steps); break;
                        case ACTION_SHY: if (controller->has_hands_) controller->otto_.Shy(params.direction, params.steps); break;
                        case ACTION_HOME: controller->otto_.Home(true); break;
                    }
                    if(params.action_type != ACTION_SIT && params.action_type != ACTION_HOME && params.action_type != ACTION_SERVO_SEQUENCE){
                        if (uxQueueMessagesWaiting(controller->action_queue_) == 0) {
                            controller->otto_.Home(params.action_type != ACTION_HANDS_UP);
                        }
                    }
                }
                
                controller->is_action_in_progress_ = false;
                PowerManager::ResumeBatteryUpdate();  
                
                // 动作后强制回血 300ms
                vTaskDelay(pdMS_TO_TICKS(300)); 
            }
        }
    }

    bool EnqueueOrDrop(OttoActionParams& params) {
        if (action_queue_ == nullptr) return false;
        if (xQueueSend(action_queue_, &params, 0) != pdTRUE) {
            OttoActionParams dropped;
            if (xQueueReceive(action_queue_, &dropped, 0) == pdTRUE) {}
            if (xQueueSend(action_queue_, &params, 0) != pdTRUE) return false;
        }
        StartActionTaskIfNeeded();
        return true;
    }

    void StartActionTaskIfNeeded() {
        if (action_task_handle_ == nullptr) {
            xTaskCreate(ActionTask, "otto_action", 1024 * 3, this, configMAX_PRIORITIES - 1, &action_task_handle_);
        }
    }

    void QueueAction(int action_type, int steps, int speed, int direction, int amount) {
        if ((action_type >= ACTION_HANDS_UP && action_type <= ACTION_HAND_WAVE) || 
            (action_type == ACTION_WINDMILL) || (action_type == ACTION_TAKEOFF) || 
            (action_type == ACTION_FITNESS) || (action_type == ACTION_GREETING) ||
            (action_type == ACTION_SHY) || (action_type == ACTION_RADIO_CALISTHENICS) ||
            (action_type == ACTION_MAGIC_CIRCLE)) {
            if (!has_hands_) return;
        }
        OttoActionParams params = {action_type, steps, speed, direction, amount, ""};
        EnqueueOrDrop(params);
    }

    void QueueServoSequence(const char* servo_sequence_json) {
        if (servo_sequence_json == nullptr) return;
        int input_len = strlen(servo_sequence_json);
        if (input_len >= 512 || input_len == 0) return;
        OttoActionParams params = {ACTION_SERVO_SEQUENCE, 0, 0, 0, 0, ""};
        strncpy(params.servo_sequence_json, servo_sequence_json, 511);
        params.servo_sequence_json[511] = '\0';
        EnqueueOrDrop(params);
    }

    void LoadTrimsFromNVS() {
        Settings settings("otto_trims", false);
        otto_.SetTrims(
            settings.GetInt("left_leg", 0), settings.GetInt("right_leg", 0),
            settings.GetInt("left_foot", 0), settings.GetInt("right_foot", 0),
            settings.GetInt("left_hand", 0), settings.GetInt("right_hand", 0)
        );
    }

public:
    OttoController(const HardwareConfig& hw_config) {
        otto_.Init(hw_config.left_leg_pin, hw_config.right_leg_pin,
                   hw_config.left_foot_pin, hw_config.right_foot_pin,
                   hw_config.left_hand_pin, hw_config.right_hand_pin);
        has_hands_ = (hw_config.left_hand_pin != GPIO_NUM_NC && hw_config.right_hand_pin != GPIO_NUM_NC);
        otto_.EnableServoLimit(kServoLimitDegPerSec);
        LoadTrimsFromNVS();
        action_queue_ = xQueueCreate(10, sizeof(OttoActionParams));
        RegisterMcpTools();
    }

    void RequestHome() { QueueAction(ACTION_HOME, 1, 1000, 1, 0); }

    void RequestGentleWave(int direction) {
        if (!has_hands_) {
            QueueAction(ACTION_SWING, 1, 1800, 0, 10);
            return;
        }
        QueueAction(ACTION_GREETING, 2, 1500, direction == 0 ? 1 : direction, 0);
    }

    void Sleep() {
        xQueueReset(action_queue_);
        is_action_in_progress_ = false;
        
        // 【关键修复】先慢速归位，此步会阻塞直到舵机到位
        otto_.Home(true); 
        
        // 归位完毕后，再切断 PWM 下电
        is_asleep_ = true;
        otto_.DetachServos();
        otto_.SetRestState(false);
        ESP_LOGI(TAG, "舵机已归位并下电（DetachServos）");
    }

    void Wakeup() {
        if (!is_asleep_) {
            QueueAction(ACTION_HOME, 1, 1000, 1, 0);
            return;
        }
        is_asleep_ = false;
        otto_.AttachServos();
        StartActionTaskIfNeeded();
        QueueAction(ACTION_HOME, 1, kHomeSettleSpeedMs, 1, 0);
    }

    bool HasHands() const { return has_hands_; }

    void BootHomeSequence() {
        static const int kHomeAngle[SERVO_COUNT] = {90, 90, 90, 90, 45, 135};
        vTaskDelay(pdMS_TO_TICKS(300));
        int moved = 0;
        for (int i = 0; i < SERVO_COUNT; i++) {
            if ((i == LEFT_HAND || i == RIGHT_HAND) && !has_hands_) continue;
            otto_.MoveSingle(kHomeAngle[i], i);
            vTaskDelay(pdMS_TO_TICKS(kBootStaggerMs));
        }
        otto_.SetRestState(true);
    }

    void GentleWave() { RequestGentleWave(1); }
    bool IsBusy() const { return is_action_in_progress_; }
    void ClearActionQueue() { if (action_queue_ != nullptr) xQueueReset(action_queue_); }
    bool IsAsleep() const { return is_asleep_; }

    void RegisterMcpTools() {
        auto& mcp_server = McpServer::GetInstance();

        mcp_server.AddTool("self.otto.action", "执行动作...", PropertyList({
            // ... (保持原有参数)
        }), [this](const PropertyList& properties) -> ReturnValue {
            // ... (保持原有逻辑)
            return true;
        });

        // 【关键修复】修改提示词，明确左右脚镜像关系！
        mcp_server.AddTool(
            "self.otto.servo_sequences",
            "AI自定义动作编程（即兴动作）。支持分段发送序列。"
            "【极其重要：左右脚物理对称】"
            "lf(左脚)：上下翻转。0度=脚尖向上(抬高)，180度=脚尖向下(踩地)。"
            "rf(右脚)：上下翻转。0度=脚尖向下(踩地)，180度=脚尖向上(抬高)。"
            "也就是说，如果你想让【两只脚同时抬起】，应该发送：'lf':0, 'rf':180。"
            "如果你想让【只抬起左脚】，应该发送：'lf':0, 'rf':90。"
            "如果你想让【只抬起右脚】，应该发送：'lf':90, 'rf':180。"
            "其他舵机说明："
            "ll(左腿)：内收外展，0度=外展，90度=中立，180度=内收；"
            "rl(右腿)：内收外展，0度=内收，90度=中立，180度=外展；"
            "lh(左手)：上下摆动，0度=向下，180度=向上；"
            "rh(右手)：上下摆动，0度=向上，180度=向下。"
            "sequence: 单个序列对象，包含'a'动作数组，顶层可选参数：'d'。"
            "普通模式：'s'舵机位置对象(键名：ll/rl/lf/rf/lh/rh，值：0-180)，'v'移动速度100-3000，'d'延迟；"
            "振荡模式：'osc'包含'a'振幅，'o'中心角度，'ph'相位差，'p'周期，'c'周期数；"
            "普通模式示例（抬起左脚）：{\"sequence\":\"{\\\"a\\\":[{\\\"s\\\":{\\\"lf\\\":0, \\\"rf\\\":90},\\\"v\\\":1000}]}\"}",
            PropertyList({Property("sequence", kPropertyTypeString, "{\"a\":[{\"s\":{\"ll\":90,\"rl\":90},\"v\":1000}]}")}),
            [this](const PropertyList& properties) -> ReturnValue {
                QueueServoSequence(properties["sequence"].value<std::string>().c_str());
                return true;
            });

        mcp_server.AddTool("self.otto.stop", "立即停止所有动作并复位", PropertyList(), [this](const PropertyList& properties) -> ReturnValue {
            if (action_task_handle_ != nullptr) { vTaskDelete(action_task_handle_); action_task_handle_ = nullptr; }
            is_action_in_progress_ = false;
            PowerManager::ResumeBatteryUpdate();
            xQueueReset(action_queue_);
            StartActionTaskIfNeeded();
            QueueAction(ACTION_HOME, 1, 1000, 1, 0);
            return true;
        });

        mcp_server.AddTool("self.otto.sleep", "舵机下电省电。", PropertyList(), [this](const PropertyList& properties) -> ReturnValue {
            QueueAction(ACTION_HOME, 1, 1000, 1, 0);
            Sleep();
            return "舵机已下电";
        });

        mcp_server.AddTool("self.otto.wake", "舵机重新上电。", PropertyList(), [this](const PropertyList& properties) -> ReturnValue {
            Wakeup();
            return "舵机已上电";
        });

        // 补充：帮助大模型纠正左右不平衡的指令
        mcp_server.AddTool(
            "self.otto.set_trim",
            "【当用户抱怨某条腿/脚没力气、动作不对称时，必须调用此工具进行校准！】"
            "servo_type: left_leg/right_leg/left_foot/right_foot/left_hand/right_hand; "
            "trim_value: 微调值(-50到50度)。如果右侧没力气或卡住，尝试给右侧设置 5 到 20 的正数微调值。",
            PropertyList({Property("servo_type", kPropertyTypeString, "right_foot"), Property("trim_value", kPropertyTypeInteger, 10, -50, 50)}),
            [this](const PropertyList& properties) -> ReturnValue {
                std::string servo_type = properties["servo_type"].value<std::string>();
                int trim_value = properties["trim_value"].value<int>();
                Settings settings("otto_trims", true);
                int ll = settings.GetInt("left_leg", 0), rl = settings.GetInt("right_leg", 0);
                int lf = settings.GetInt("left_foot", 0), rf = settings.GetInt("right_foot", 0);
                int lh = settings.GetInt("left_hand", 0), rh = settings.GetInt("right_hand", 0);

                if (servo_type == "left_leg") ll = trim_value;
                else if (servo_type == "right_leg") rl = trim_value;
                else if (servo_type == "left_foot") lf = trim_value;
                else if (servo_type == "right_foot") rf = trim_value;
                else if (servo_type == "left_hand") lh = trim_value;
                else if (servo_type == "right_hand") rh = trim_value;
                else return "错误类型";

                settings.SetInt("left_leg", ll); settings.SetInt("right_leg", rl);
                settings.SetInt("left_foot", lf); settings.SetInt("right_foot", rf);
                settings.SetInt("left_hand", lh); settings.SetInt("right_hand", rh);

                otto_.SetTrims(ll, rl, lf, rf, lh, rh);
                QueueAction(ACTION_JUMP, 1, 500, 0, 0); // 跳一下验证
                return "微调已保存";
            });
    }

    ~OttoController() {
        if (action_task_handle_ != nullptr) vTaskDelete(action_task_handle_);
        vQueueDelete(action_queue_);
    }
};

OttoController* g_otto_controller = nullptr;

void InitializeOttoController(const HardwareConfig& hw_config) {
    if (g_otto_controller == nullptr) {
        g_otto_controller = new OttoController(hw_config);
    }
}

extern "C" void OttoController_RequestHome(void) { if (g_otto_controller) g_otto_controller->RequestHome(); }
extern "C" void OttoController_BootHomeSequence(void) { if (g_otto_controller) g_otto_controller->BootHomeSequence(); }
extern "C" void OttoController_GentleWave(void) { if (g_otto_controller) g_otto_controller->GentleWave(); }
extern "C" void OttoController_Sleep(void) { if (g_otto_controller) g_otto_controller->Sleep(); }
extern "C" void OttoController_Wakeup(void) { if (g_otto_controller) g_otto_controller->Wakeup(); }
extern "C" bool OttoController_IsBusy(void) { return g_otto_controller ? g_otto_controller->IsBusy() : false; }
extern "C" void OttoController_ClearQueue(void) { if (g_otto_controller) g_otto_controller->ClearActionQueue(); }
extern "C" bool OttoController_IsAsleep(void) { return g_otto_controller ? g_otto_controller->IsAsleep() : true; }
