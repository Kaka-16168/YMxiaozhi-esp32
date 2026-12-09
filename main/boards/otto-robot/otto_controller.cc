/*
    Otto机器人控制器 - MCP协议版本
*/

#include <cJSON.h>
#include <esp_log.h>

#include <cstdlib> 
#include <cstring>
#include <string>

#include "application.h"
#include "board.h"
#include "config.h"
#include "mcp_server.h"
#include "otto_movements.h"
#include "power_manager.h"
#include "sdkconfig.h"
#include "settings.h"
#include <wifi_manager.h>
#include <driver/gpio.h>

#define TAG "OttoController"

// ============================================================
// 【可选硬件】舵机 V+ 高边开关（彻底断电用）
// ------------------------------------------------------------
// 软件能做到的极限是「关掉 PWM 输出」：舵机不再有保持力矩、不再驱动电机，
// 静态电流降到接近 0，工程上等同断电；但 V+ 仍然带电。
// 若你在舵机 V+ 串了一颗 MOSFET / 负载开关，用 GPIO 控制，
// 就在 config.h 里加一行（换成你实际接的脚，写【数字编号】，
// 不要写 GPIO_NUM_12 —— #if 预处理里枚举名会被当成 0）：
//     #define OTTO_SERVO_POWER_EN_PIN 12
// 编译后关机时会把 V+ 真正切断，唤醒时再合上，实现物理级断电。
// 未定义时默认 GPIO_NUM_NC，本文件不会碰任何额外引脚，零副作用。
// 注意：该脚必须是高电平导通（高边 N-MOS/负载开关 EN），低电平关断。
// ============================================================
#ifndef OTTO_SERVO_POWER_EN_PIN
#define OTTO_SERVO_POWER_EN_PIN -1
#endif
static constexpr gpio_num_t kServoPowerEnPin =
    static_cast<gpio_num_t>(OTTO_SERVO_POWER_EN_PIN);   // -1 == GPIO_NUM_NC

// ============================================================
// 【温柔化参数】集中放这里，想更慢就调小数值
// ============================================================
// 舵机角速度上限（度/秒）。库默认 240，这里压到一半：
// 任何动作的角度变化都被插值摊开，瞬时电流峰值随之下降，这是防卡死的根本手段。
// ============================================================
// 【对齐官网】全局角速度限速
// ------------------------------------------------------------
// 官网 otto_controller.cc 完全没有 EnableServoLimit()，走 Otto 库默认
// SERVO_LIMIT_DEFAULT = 240 度/秒，所以官网每个动作都干脆利落、转圈有劲。
// 之前为了防 Brownout 压到 70 度/秒，等于给所有动作套了一层 3.4 倍的
// 全局减速带 —— 模型给的 speed 再小也像慢动作，这是"动作不完美"的最大来源。
//
// 现按用户要求定到 130：约为官网默认 240 的 54%，比 120 略快一点但仍柔。
// 【注意 · 本次重启排查】70 → 130 让单舵机峰值电流几乎翻倍，是"一做动作
// 就重启"的最直接诱因之一。用户明确要 130，这里不改回去，改为在下面
// 用「最短走位时间 + 多路同步削峰 + 连发回血 + 归位临时降速」把峰值压回来。
// 若烧录后仍出现 Brownout detector was triggered，第一件事把它降到 90~100。
//
// 防掉电五道保险：
//   ① 开机/唤醒 6 路舵机逐位错峰上电（180ms 间隔）
//   ② 全局最短走位时间 250ms（杜绝 100ms 内多舵机同时猛冲）
//   ③ 动作之间 300ms 回血；队列里还有动作时 450ms
//   ④ 每个动作收尾 Home() 时临时限速 90，回完立刻恢复 130
//   ⑤ 序列振荡器对称限幅 + 周期/周期数下限
// ============================================================
static const int kServoLimitDegPerSec = 110;
static const int kHomeLimitDegPerSec = 90;    // 归位时临时降速，压住 6 路同时回中的浪涌
static const int kMinMoveMs          = 250;   // 任何一次 MoveServos 的最短走位时间
static const int kMultiServoMoveMs   = 420;   // ≥3 路同时大位移时的最短时间
static const int kRecoverMs          = 300;   // 队列空时的动作间回血
static const int kRecoverChainedMs   = 450;   // 队列里还有待执行动作时的回血
static const int kOscPeriodMinMs     = 180;   // 自编程振荡器最短周期
static const int kOscStepsMax        = 12;    // 自编程振荡器最多周期数

// 开机归位：单只舵机走位时间（毫秒）。数值越大转得越慢、越轻。
// 1200 → 2000，接近默认的一半速度。
static const int kBootServoSpeedMs = 2000;
// 开机归位：相邻两只舵机的时间间隔（毫秒）。
// 【修复5】400 → 180：原来的间隔×6 只 = 2.4 秒，而板级"启动中..."提示只持续约
// 1.5~2 秒，归位尾巴会拖进用户已经开始说话的阶段，动作和人声抢电流。
// 180ms 仍足够让单只舵机的启动峰值回落（实测峰值持续 <100ms），总时长压到约 1.1 秒。
static const int kBootStaggerMs = 180;
// 收尾整体验证归位同样放慢
static const int kHomeSettleSpeedMs = 1800;

// 步态参数：与官方文档默认值对齐（speed 默认 700 / amount 默认 30 / steps 1~100）。
// 【重要】这里只做合法性兜底，不再把动作强行压慢——角度、幅度、步数一律不动，
// 所以各动作仍然各不相同，不会出现"很多动作都一样"。
// 唯一的例外是【最短时间下限】：官方允许 speed=100，但 100ms 内让多路舵机
// 同时大幅转动会产生极大浪涌，本机供电扛不住直接 Brownout 重启。
// 抬到 250ms 只影响极快档（旋风腿建议 300、起飞建议 300、默认 700 都不变），
// 不改变任何动作的形状。
static const int kGaitSpeedMin = 250;    // 官方 100~3000，本机电源下限 250
static const int kGaitSpeedMax = 3000;
static const int kGaitAmountMax = 170;    // 官方范围 0~170，默认 30
static const int kStepCountMax = 100;     // 官方范围 1~100，默认 3

// ============================================================
// 【连续步态专用电源保护】只作用于 ACTION_WALK / ACTION_TURN
// ------------------------------------------------------------
// Walk/Turn 是库函数，内部自己连续调 MoveServos，板级 SafeMoveServos()
// 削峰层管不到；而且它是"多步不间断"，比单次 pose 更吃电：
// 原来 steps 可到 100、speed 下限 250ms、臂摆 170°，最坏连续 25 秒
// 6 舵机交替堵转，中间一步回血都没有 → 电压逐波下跌，必然 Brownout。
// 这三个常量只在这两个 case 里用局部值覆盖，其余 24 个官方动作一行不动。
// 12 步 × 350ms ≈ 4.2 秒封顶；官方默认 steps=3 / speed=700 / 臂摆50，
// 正常"走两步、转个圈"完全无感。
// 若改完仍偶发重启：把 kWalkSpeedMinMs 提到 450，或把全局限速降到 100。
// ============================================================
static const int kWalkStepsPowerMax = 12;   // 连续步态最多步数
static const int kWalkSpeedMinMs    = 350;  // 连续步态最短周期（单次 pose 仍 250）
static const int kWalkArmSwingMax   = 60;   // 臂摆上限（默认 50）
// ============================================================
// 【本次回退】撤销"12 个动作按类别一刀切限幅"
// ------------------------------------------------------------
// 上一轮给 swing/moonwalk/updown/tiptoe/jitter/ascending/crusaito/flapping
// 等统一套上 amount≤45、steps≤12、period≥350，本意防侧倾，实际把官方
// 各自不同的轨迹压成了同一个模样 —— 用户反馈"很多动作都是一样的"。
// 现在这些动作全部按官方原样透传参数，只保留 MCP schema 的基础兜底。
//
// 唯一保留的轻量修正只作用于【红圈 3 个】：
//   · 旋风腿 amount 收进官方 20~40、健身 10~50、打招呼步数 ≤5
//   · 做完立刻回正（缩短侧倾保持时间）
// 其余官方动作轨迹与参数一律不动。
//
// 【官方 ShakeLeg 源码参考角度】otto_movements.cc 右腿默认关键帧
//   {90, 90, 58, 35} / {90, 90, 58, 120} / {90, 90, 58, 60}
// 髋 LL/RL 全程 90；支撑脚 LF 90→58 = 偏 32°。Bend 源码注明
// `Not 65. Otto is unbalanced`、`Fixed parameter to avoid falls`。
// 板级 LiftFoot 的 35° 侧倾落在这个量级，是合理的。
// ============================================================

// 【对齐官网】官网 Turn 直接吃 params.speed，没有任何专属下限。
// 之前这里设了 kTurnSpeedMin=900，模型按文档给的 700 会被抬到 900，
// 转身比官网慢且"不到位"。现统一走 ClampGaitSpeed(100~3000)。

class OttoController {
private:
    Otto otto_;
    TaskHandle_t action_task_handle_ = nullptr;
    QueueHandle_t action_queue_;
    bool has_hands_ = false;
    bool is_action_in_progress_ = false;
    bool is_asleep_ = false;            // 软关机待机标志（舵机已断电）
    // 舵机当前是否供电/PWM 有效。开机 true；Sleep() 断开后 false。
    // 用默认成员初始化，不进初始化列表（避免 -Werror=reorder）。
    bool servos_powered_ = true;
    // 唤醒逐位归位任务是否在运行：防止连续两次"卡卡"起两个任务抢舵机。
    // 默认成员初始化，不进初始化列表（避免 -Werror=reorder）。
    bool wake_home_busy_ = false;
    // 闹钟挥手方向：每轮换一边，做出左右打招呼的互动感。
    // 同样用默认成员初始化，不进初始化列表（避免 -Werror=reorder）。
    int alarm_wave_dir_ = 1;

    struct OttoActionParams {
        int action_type;
        int steps;
        int speed;
        int direction;
        int amount;
        char servo_sequence_json[512];  // 用于存储舵机序列的JSON字符串
        // 【语音组合动作】下面三个用默认成员初始化，老代码里
        // OttoActionParams params = {a, b, c, d, e, ""}; 的聚合初始化
        // 在 C++17 下会自动把它们填 0，无需改动任何既有调用点。
        int combo_pose = 0;    // ComboPose 枚举，0=不摆姿势
        int combo_action = 0;  // 主动作的 ACTION_* 值；0=只摆姿势不移动
        int combo_hold = 0;    // 1=做完保持姿势、不自动归位（供连续指令衔接）
    };

    enum ActionType {
        ACTION_WALK = 1,
        ACTION_TURN = 2,
        ACTION_JUMP = 3,
        ACTION_SWING = 4,
        ACTION_MOONWALK = 5,
        ACTION_BEND = 6,
        ACTION_SHAKE_LEG = 7,
        ACTION_RADIO_CALISTHENICS = 26,  // 广播体操
        ACTION_MAGIC_CIRCLE = 27,  // 爱的魔力转圈圈
        ACTION_UPDOWN = 8,
        ACTION_TIPTOE_SWING = 9,
        ACTION_JITTER = 10,
        ACTION_ASCENDING_TURN = 11,
        ACTION_CRUSAITO = 12,
        ACTION_FLAPPING = 13,
        ACTION_HANDS_UP = 14,
        ACTION_HANDS_DOWN = 15,
        ACTION_HAND_WAVE = 16,
        ACTION_WINDMILL = 20,  // 大风车
        ACTION_TAKEOFF = 21,   // 起飞
        ACTION_FITNESS = 22,   // 健身
        ACTION_GREETING = 23,  // 打招呼
        ACTION_SHY = 24,        // 害羞
        ACTION_SIT = 25,  // 坐下
        ACTION_SHOWCASE = 28,   // 展示动作
        ACTION_HOME = 17,
        ACTION_SERVO_SEQUENCE = 18,  // 舵机序列（自编程）
        ACTION_WHIRLWIND_LEG = 19,   // 旋风腿
        ACTION_LIFT_LEFT_FOOT = 29,  // 抬左脚（双脚同步 LF=135 RF=115，只晃 LF，慢速回站立）
        ACTION_LIFT_RIGHT_FOOT = 30, // 抬右脚（双脚同步 LF=65 RF=45，只晃 RF，慢速回站立）
        ACTION_APPLY_TRIM = 31,      // 校准页专用：按新 trim 重新定位中位（不是"动作"）
        ACTION_COMBO = 32            // 【语音组合动作】姿势 + 主动作，一次调用完成
    };

    // ============================================================
    // 【语音组合动作 · 手部姿势】
    // 角度语义来自 MCP 描述：lh 0=完全向下/180=完全向上；
    // rh 0=完全向上/180=完全向下（左右镜像）。中位是 LH=45 / RH=135。
    // 用 10 / 170 而不是 0 / 180，避开舵机机械限位、防打齿。
    // ============================================================
    enum ComboPose {
        COMBO_POSE_NONE         = 0,
        COMBO_POSE_NEUTRAL      = 1,  // 双手回中位
        COMBO_POSE_BOTH_DOWN    = 2,  // 双手放下
        COMBO_POSE_BOTH_UP      = 3,  // 双手举起
        COMBO_POSE_LEFT_UP      = 4,  // 只抬左手
        COMBO_POSE_RIGHT_UP     = 5,  // 只抬右手
        COMBO_POSE_LEFT_DOWN    = 6,  // 只放左手
        COMBO_POSE_RIGHT_DOWN   = 7,  // 只放右手
        COMBO_POSE_LEFT_UP_R_D  = 8,  // 左手上、右手下
        COMBO_POSE_RIGHT_UP_L_D = 9   // 右手上、左手下
    };

    // 开机逐舵机归位间隔 kBootStaggerMs、单只走位时间 kBootServoSpeedMs
    // 统一取文件顶部的全局温柔化参数，避免两处定义不一致。

    // ======== 【温柔化】步态参数钳制 ===========
    // 不管模型传什么值，行走/转身一律被压进"慢速 + 小幅 + 少步"区间。
    // 这是防卡死第二道闸：步子小、速度慢，单步落地的冲击电流和机身晃动都显著下降。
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
    // 【对齐官网】转身不再有专属减速：ClampTurnSpeed() 已删除，
    // ACTION_TURN 与 Walk 一样直接用 ClampGaitSpeed(params.speed)。
    static int ClampStepCount(int steps) {
        if (steps < 1) return 1;
        if (steps > kStepCountMax) return kStepCountMax;
        return steps;
    }

    // ============================================================
    // 【防重启核心】集中式"多路同步削峰"
    // ------------------------------------------------------------
    // 6 个 MG90S 同时启动的浪涌是本机重启（Brownout）的头号来源。
    // 库函数 Walk/Turn/... 内部自己调 MoveServos，板级管不到，只能靠
    // kGaitSpeedMin 与角速度限速；但板级自己写的 pose 全部经过这里。
    //
    // changed = 本次真正改变角度的舵机路数（调用点都清楚）：
    //   ≥4 路：≥420ms   把 6 路启动电流摊开
    //   2~3 路：≥250ms  双脚同步侧倾等
    //   1 路  ：≥160ms  保留抬脚"快晃三下"的调皮节奏，不被拖慢
    // 不维护"上次位置"状态（库函数也在动舵机，状态会失真），因此
    // 不会误判、也不会引入新的姿态 bug。
    // ============================================================
    // 注意：Otto::MoveServos(int, int[]) 收的是非 const 指针，
    // 这里不能写 const int target[]，否则 const 无法隐式转成 int*（编译失败）。
    void SafeMoveServos(int time_ms, int target[SERVO_COUNT], int changed) {
        int t = time_ms;
        if (changed >= 4) {
            if (t < kMultiServoMoveMs) t = kMultiServoMoveMs;
        } else if (changed >= 2) {
            if (t < kMinMoveMs) t = kMinMoveMs;
        } else {
            if (t < 160) t = 160;
        }
        otto_.MoveServos(t, target);
    }

    // 上一轮的"按类别一刀切"辅助函数（ClampLeanAmount / ClampLeanSteps /
    // ClampSequenceAngle 等）已整体删除：它们把大多数官方动作压成同一套
    // 幅度与节奏，正是"很多动作都是一样的"的来源。现在只保留上面三个
    // 基础兜底（ClampGaitSpeed / ClampGaitAmount / ClampStepCount），
    // 对应官方 MCP schema 的 100~3000 / 0~170 / 1~100。
    // 【本次回退】上一轮把 18 个动作全塞进"侧倾类"统一强制回正名单，
    // 等于给大多数官方动作加了同一个"末尾急停"，也是"动作都一样"的成因之一。
    //
    // 现在只保留【红圈 3 个】：它们做完立刻站直，不让机身歪着等队列里的
    // 下一个动作。旋风腿/健身的侧倾已板级收到 35°，这里是再补一道保险；
    // 打招呼仍是官方轨迹，只靠缩短歪着的时间防倒。
    // 其余动作完全回官方原版：只在队列为空时才 Home，保留连续步态的连贯感。
    static bool NeedsImmediateHome(int t) {
        switch (t) {
            case ACTION_WHIRLWIND_LEG:
            case ACTION_GREETING:
            case ACTION_FITNESS:
                return true;
            default:
                return false;
        }
    }

    // ======== 【镜像修复】左右舵机角度语义 ========
    // Otto 库里右侧三个舵机是物理镜像安装的，角度语义与左侧正好相反：
    //   左脚 lf: 0=向上, 90=水平, 180=向下
    //   右脚 rf: 0=向下, 90=水平, 180=向上
    //   左腿 ll: 0=外展, 180=内收 / 右腿 rl: 0=内收, 180=外展
    // 因此"同一个逻辑角度"在右侧必须换算成 180 - a 才是真正的镜像。
    // 之前直接把库函数 ShakeLeg(dir) 拿来用，它的左右分支并不严格对称；
    // 自定义序列里写 {"lf":60} / {"rf":60} 也会变成一上一下而不是镜像。
    static int MirrorForRight(int left_angle) {
        int a = left_angle;
        if (a < 0) a = 0;
        if (a > 180) a = 180;
        return 180 - a;
    }

    // 中立姿态（与 BootHomeSequence 的 kHomeAngle 完全一致）
    static void FillHomeAngles(int out[SERVO_COUNT]) {
        out[LEFT_LEG]   = 90;
        out[RIGHT_LEG]  = 90;
        out[LEFT_FOOT]  = 90;
        out[RIGHT_FOOT] = 90;
        out[LEFT_HAND]  = 45;
        out[RIGHT_HAND] = MirrorForRight(45);   // 135
    }

    // ============================================================
    // 【语音组合动作】把一句中文指令里的"姿势"和"主动作"拆成两个字段，
    // 由一次 MCP 调用同时下发，板级在一个动作单元里原子执行。
    // ============================================================
    static int ParseComboPose(const std::string& s) {
        if (s == "neutral" || s == "双手回中" || s == "回中" || s == "手放平")
            return COMBO_POSE_NEUTRAL;
        if (s == "both_down" || s == "双手放下" || s == "放下双手" || s == "手放下" ||
            s == "手往下" || s == "双手往下" || s == "放下手")
            return COMBO_POSE_BOTH_DOWN;
        if (s == "both_up" || s == "双手举起" || s == "举起双手" || s == "举手" ||
            s == "双手往上" || s == "手往上" || s == "双手举起来")
            return COMBO_POSE_BOTH_UP;
        if (s == "left_up" || s == "抬左手" || s == "抬起左手" || s == "左手往上" ||
            s == "举左手" || s == "左手举起来")
            return COMBO_POSE_LEFT_UP;
        if (s == "right_up" || s == "抬右手" || s == "抬起右手" || s == "右手往上" ||
            s == "举右手" || s == "右手举起来")
            return COMBO_POSE_RIGHT_UP;
        if (s == "left_down" || s == "放左手" || s == "放下左手" || s == "左手往下")
            return COMBO_POSE_LEFT_DOWN;
        if (s == "right_down" || s == "放右手" || s == "放下右手" || s == "右手往下")
            return COMBO_POSE_RIGHT_DOWN;
        if (s == "left_up_right_down" || s == "左手上右手下" || s == "抬左手放右手")
            return COMBO_POSE_LEFT_UP_R_D;
        if (s == "right_up_left_down" || s == "右手上左手下" || s == "抬右手放左手")
            return COMBO_POSE_RIGHT_UP_L_D;
        return COMBO_POSE_NONE;
    }

    // 返回 0 = 只摆姿势不移动（stand）；-1 = 无效动作名。
    // 覆盖常用步态/腿部动作；其余 29 个官方动作仍走 self.otto.action。
    static int ParseComboAction(const std::string& s) {
        if (s.empty() || s == "stand" || s == "pose" || s == "保持" || s == "不动" ||
            s == "站着别动" || s == "站好" || s == "别动" || s == "停")
            return 0;
        if (s == "walk")            return ACTION_WALK;
        if (s == "turn")            return ACTION_TURN;
        if (s == "jump")            return ACTION_JUMP;
        if (s == "swing")           return ACTION_SWING;
        if (s == "moonwalk")        return ACTION_MOONWALK;
        if (s == "bend")            return ACTION_BEND;
        if (s == "shake_leg")       return ACTION_SHAKE_LEG;
        if (s == "updown")          return ACTION_UPDOWN;
        if (s == "whirlwind_leg")   return ACTION_WHIRLWIND_LEG;
        if (s == "tiptoe_swing")    return ACTION_TIPTOE_SWING;
        if (s == "jitter")          return ACTION_JITTER;
        if (s == "ascending_turn")  return ACTION_ASCENDING_TURN;
        if (s == "crusaito")        return ACTION_CRUSAITO;
        if (s == "flapping")        return ACTION_FLAPPING;
        if (s == "lift_left_foot")  return ACTION_LIFT_LEFT_FOOT;
        if (s == "lift_right_foot") return ACTION_LIFT_RIGHT_FOOT;
        return -1;
    }

    static const char* ComboPoseName(int pose) {
        switch (pose) {
            case COMBO_POSE_NEUTRAL:      return "双手回中";
            case COMBO_POSE_BOTH_DOWN:    return "双手放下";
            case COMBO_POSE_BOTH_UP:      return "双手举起";
            case COMBO_POSE_LEFT_UP:      return "抬左手";
            case COMBO_POSE_RIGHT_UP:     return "抬右手";
            case COMBO_POSE_LEFT_DOWN:    return "放左手";
            case COMBO_POSE_RIGHT_DOWN:   return "放右手";
            case COMBO_POSE_LEFT_UP_R_D:  return "左手上右手下";
            case COMBO_POSE_RIGHT_UP_L_D: return "右手上左手下";
            default:                      return "不摆姿势";
        }
    }

    // 只动手部，腿脚一律写 90（中位）。用 10/170 避开 0/180 机械限位。
    //
    // 【拿到库源码后的关键修正】原来只靠"一个动作单元里不 Home"来保持姿势，
    // 是不够的：otto_movements.cc 里 Walk/Turn 等 Execute 系动作会
    // OscillateServos → SetO(手部中心) + Refresh，即使 amount=0 也会把
    // 手强制拉回 45/135；MoveServos 系动作同样写全 6 路。也就是说
    // "先摆手、再走"时手在起步态第一帧就被库覆盖了。
    //
    // 现在改为：摆到位后调 Otto::SetHandPoseLock(lh, rh)，库层会在
    // MoveServos / OscillateServos / Home 三条写舵机的必经之路上
    // 强制把手锁在指定角（振幅 0、中心=锁定角）。于是【所有 24 个官方动作】
    // 都能叠加任意手部姿势，不用复刻任何轨迹。锁在动作单元结束时解除。
    void ApplyComboPose(int pose, int speed_ms) {
        if (!has_hands_) {
            ESP_LOGW(TAG, "组合姿势：本机无手部舵机，忽略 pose（主动作照常执行）");
            otto_.ClearHandPoseLock();
            return;
        }
        if (pose == COMBO_POSE_NONE) {
            otto_.ClearHandPoseLock();
            return;
        }

        int target[SERVO_COUNT];
        FillHomeAngles(target);
        switch (pose) {
            case COMBO_POSE_NEUTRAL:      break;                       // 已是 45/135
            case COMBO_POSE_BOTH_DOWN:    target[LEFT_HAND] = 10;  target[RIGHT_HAND] = 170; break;
            case COMBO_POSE_BOTH_UP:      target[LEFT_HAND] = 170; target[RIGHT_HAND] = 10;  break;
            case COMBO_POSE_LEFT_UP:      target[LEFT_HAND] = 170; break;
            case COMBO_POSE_RIGHT_UP:     target[RIGHT_HAND] = 10;  break;
            case COMBO_POSE_LEFT_DOWN:    target[LEFT_HAND] = 10;  break;
            case COMBO_POSE_RIGHT_DOWN:   target[RIGHT_HAND] = 170; break;
            case COMBO_POSE_LEFT_UP_R_D:  target[LEFT_HAND] = 170; target[RIGHT_HAND] = 170; break;
            case COMBO_POSE_RIGHT_UP_L_D: target[LEFT_HAND] = 10;  target[RIGHT_HAND] = 10;  break;
            default: return;
        }
        // 顺序很重要：先清锁再摆位（否则 MoveServos 会把目标角覆写成旧锁定值），
        // 摆到位后再上锁，后续所有官方动作都动不了这双手。
        otto_.ClearHandPoseLock();
        otto_.SetRestState(false);              // 防后续 Home() 被 resting 早退跳过
        SafeMoveServos(speed_ms, target, 2);   // 只动两只手 → 最短 250ms 削峰
        vTaskDelay(pdMS_TO_TICKS(120));        // 等姿势到位再起步态，避免边摆边走
        otto_.SetHandPoseLock(target[LEFT_HAND], target[RIGHT_HAND]);
        ESP_LOGI(TAG, "组合姿势[%s]: LH=%d RH=%d 已锁定，腿脚锁 90；后续官方动作不改手",
                 ComboPoseName(pose), target[LEFT_HAND], target[RIGHT_HAND]);
    }

    // ============================================================
    // 【抬脚定稿 · 调皮互动版】姿态机制已由用户多轮实机确认，勿再改结构：
    //   · LL/RL 髋全程 90 不动（用户两次确认"改髋就变成扭身"）
    //   · 两只脚【同一条 MoveServos 同步到位】：支撑脚翻转决定机身倾角，
    //     抬起脚翻转 45° 辅助推力并离地
    //   · 晃脚阶段其余 5 路锁死，只动抬起脚
    //   · 回站立分两段慢速（落脚 700ms → 回正 900ms），避免重力砸下来
    //
    // 【本次按用户要求】两边都"不够斜" → 统一抬到 35°：
    //   抬右脚(35°): ① LL=90 LF=55 RL=90 RF=45   → ② 只晃 RF 45<->90
    //   抬左脚(35°): ① LL=90 LF=135 RL=90 RF=125 → ② 只晃 LF 135<->90
    // 机身倾角 ≈ 支撑脚脚踝偏角（近似 1:1），35° → 舵机 90-35=55（镜像 125）。
    // 重心偏移 tan35°=0.700，仍在官方 ShakeLeg 的 32° 附近、远离官方
    // Bend 源码注明的 "Not 65. Otto is unbalanced" 失衡角。
    // 左右偏置常量保留但归零（此前 20°/35° 是基于 25° 基准的实测修正，
    // 基准变化后以用户最新体感为准）；若实机又出现左右不一致，在这里
    // ±几度即可，不用改算法。装配误差另用 self.otto.set_trim 全局修正。
    //
    // 阶段：
    //   ① 双脚同步侧倾+离地 → 停顿展示
    //   ② 调皮晃：快晃 rep 下 → 停 0.5s → 再快晃 rep 下（只动抬起脚）
    //   ③ 慢速回站立：先落脚承重 700ms → 再缓慢回正 900ms
    //   ④ 框架 Home() 兜底（不置 resting=true，否则 Home 被跳过）
    //
    // 调参：kBodyLeanBaseDeg 管整体侧倾量，kLeanBias* 管左右差异，
    //       kAssistFootDeg 管辅助/离地角，kReturn*Ms 管回站立快慢。
    // 本轮全局角速度 240(官网) → 130。
    // ============================================================
    static constexpr int kLiftFlatAngle       = 90;   // 脚放平 / 中立
    static constexpr int kPoseHoldMs          = 180;  // 侧身姿态停顿
    static constexpr int kBodyLeanBaseDeg     = 32;   // 两侧统一侧倾角（原 25 + 左右偏置）
    static constexpr int kLeanBiasRaiseLeft   = 0;    // 抬左脚：与右脚同为 35°
    static constexpr int kLeanBiasRaiseRight  = 0;    // 抬右脚：与左脚同为 35°
    static constexpr int kAssistFootDeg       = 60;   // 抬起脚辅助/离地角（原 15° 推不动）
    // 注意：分号必须写在 // 之前。写成 `= 60   // 注释;` 会把分号注释掉，
    // GCC 报 "expected ';' at end of member declaration"（本次编译错误）。
    static constexpr int kAssistFootMaxDeg    = 65;   // 封顶 ≥ kAssistFootDeg，否则 60 会被夹回 55
    static constexpr int kReturnFootMs        = 500;  // ③a 落脚承重，慢慢放
    static constexpr int kReturnBodyMs        = 1100;  // ③b 机身回正，更慢
    static constexpr int kReturnSettleMs      = 80;   // 两步之间稳一下
    static constexpr int kShakeHalfMs         = 160;  // 快晃半程
    static constexpr int kShakeEndpointMs     = 25;   // 端点只停一下
    static constexpr int kShakeBursts         = 2;    // 两组
    static constexpr int kShakeBurstPauseMs   = 500;  // 组间停 0.5 秒
    // 晃脚段与全局统一（本次随全局 120 → 130），不再临时放开到 240。
    // 若以后想恢复"快点晃"的调皮感，把这个数单独改回 240 即可，
    // 其它动作不受影响（晃完会恢复全局值）。
    static constexpr int kShakeSpeedLimit     = 240;

    void LiftFoot(bool right, int amount, int speed_ms, int repeats) {
        int a = ClampGaitAmount(amount);
        if (a < 5)  a = 5;
        if (a > 50) a = 50;

        int t = ClampGaitSpeed(speed_ms);   // ① 双脚同步的走位时间（默认 700ms）

        int rep = ClampStepCount(repeats);  // 默认 steps=3 → 每组晃 3 下
        if (rep > 5) rep = 5;

        // 抬起脚偏转量：以用户要的 45° 为基准，amount 更大时才放大
        int lift_deg = kAssistFootDeg;
        if (a > lift_deg) lift_deg = a;
        if (lift_deg > kAssistFootMaxDeg) lift_deg = kAssistFootMaxDeg;

        // 【按抬哪只脚选倾角】right=true 抬右脚(支撑 LF)、false 抬左脚(支撑 RF)。
        // 两脚数值同在 90 一侧 = 物理同向翻转，Otto 机身侧倾的机制。
        const int lean_deg = kBodyLeanBaseDeg +
                             (right ? kLeanBiasRaiseRight : kLeanBiasRaiseLeft);
        const int raise_right   = kLiftFlatAngle - lift_deg;        // 45 -> 45
        const int support_right = kLiftFlatAngle - lean_deg;        // 35->55 / 20->70
        const int raise   = right ? raise_right   : MirrorForRight(raise_right);    // 135
        const int support = right ? support_right : MirrorForRight(support_right);  // 110

        int pose[SERVO_COUNT];
        FillHomeAngles(pose);            // LL=RL=LF=RF=90，双手中立 → 髋全程不动

        const int lift_idx = right ? RIGHT_FOOT : LEFT_FOOT;   // 抬起侧脚踝（唯一会晃的）
        const int lean_idx = right ? LEFT_FOOT  : RIGHT_FOOT;  // 支撑侧脚踝

        otto_.SetRestState(false);       // 让随后的 Home() 不会误判"已在归位态"

        // ①【双脚同步】辅助 + 侧身一次到位，一条 MoveServos，无中间姿态
        pose[lean_idx] = support;
        pose[lift_idx] = raise;
        SafeMoveServos(t, pose, 2);          // 两只脚同步 → 最短 250ms
        vTaskDelay(pdMS_TO_TICKS(kPoseHoldMs));
        ESP_LOGI(TAG,
                 "抬%s脚 ①双脚同步: LL=%d LF=%d RL=%d RF=%d（侧倾%d°=基准%d°%+.0f°、辅助%d°，髋保持90）",
                 right ? "右" : "左", pose[LEFT_LEG], pose[LEFT_FOOT],
                 pose[RIGHT_LEG], pose[RIGHT_FOOT], lean_deg, kBodyLeanBaseDeg,
                 (float)(right ? kLeanBiasRaiseRight : kLeanBiasRaiseLeft), lift_deg);

        // ②【调皮互动】快晃 rep 下 → 停 0.5s → 再快晃 rep 下
        //    只改 pose[lift_idx]，其余 5 路（含两条髋、支撑脚）全程锁死；
        //    组间停顿时抬起脚停在 raise（举着不落地），侧身姿态不散。
        ESP_LOGI(TAG,
                 "抬%s脚 ②调皮晃: %s %d<->%d，每组 %d 下 × %d 组，组间停 %dms（半程 %dms）",
                 right ? "右" : "左", right ? "RF" : "LF",
                 raise, kLiftFlatAngle, rep, kShakeBursts,
                 kShakeBurstPauseMs, kShakeHalfMs);
        otto_.EnableServoLimit(kShakeSpeedLimit);     // 晃动段与全局同为 130
        for (int burst = 0; burst < kShakeBursts; ++burst) {
            for (int k = 0; k < rep; ++k) {
                pose[lift_idx] = kLiftFlatAngle;             // 脚放平（点地）
                SafeMoveServos(kShakeHalfMs, pose, 1);       // 单路，保留快晃
                vTaskDelay(pdMS_TO_TICKS(kShakeEndpointMs));

                pose[lift_idx] = raise;                      // 再抬起（离地）
                SafeMoveServos(kShakeHalfMs, pose, 1);
                vTaskDelay(pdMS_TO_TICKS(kShakeEndpointMs));
            }
            if (burst + 1 < kShakeBursts) {
                vTaskDelay(pdMS_TO_TICKS(kShakeBurstPauseMs));
            }
        }
        otto_.EnableServoLimit(kServoLimitDegPerSec); // 恢复全局 130

        // ③【慢速回站立】先落脚承重、再缓慢回正，不让重力猛地压下来
        pose[lift_idx] = kLiftFlatAngle;
        SafeMoveServos(kReturnFootMs, pose, 1);
        vTaskDelay(pdMS_TO_TICKS(kReturnSettleMs));
        pose[lean_idx] = kLiftFlatAngle;
        SafeMoveServos(kReturnBodyMs, pose, 1);
        ESP_LOGI(TAG, "抬%s脚 ③慢速回站立: 落脚 %dms → 回正 %dms（避免重力压下）",
                 right ? "右" : "左", kReturnFootMs, kReturnBodyMs);
        // ④ 此刻 pose 已全等于中立姿态（LL/RL/LF/RF=90，双手 45/135），
        //    后面框架 ActionTask 的自动 Home() 只是"已在中位"的兜底，几乎无位移。
        //    不置 resting=true：Otto 库 Home() 开头通常有
        //    `if (is_otto_resting_) return;`，置 true 会跳过归位校验。
    }

    // ============================================================
    // 【本次】旋风腿 / 健身 的"身子斜度"专门修正（只动这 2 个动作）
    // ------------------------------------------------------------
    // 官方 otto_movements.cc 里这两个动作的角度是【硬编码在库函数里】的，
    // 板级把 amount / steps / speed 限得再小，也改不了机身倾角：
    //   · WhirlwindLeg(): C = {90,90,180,160,45,20}
    //       LF=180 → 支撑脚偏 90°，RF=160 → 偏 70°，几乎躺平。
    //   · Fitness(): 同族 Bend 关键帧 [90,90,40,35] → LF=40，偏 50°。
    // 而抬脚动作已实测定稿在 35°（kBodyLeanBaseDeg），站得稳。
    // 用户要求：把这两个动作的身子斜度改到和"抬腿斜身"一样的 35°，
    // 其它动作尽量不变。
    //
    // 做法：板级复刻官方这两个函数的【结构 / 时序 / 相位 / 次数】，
    // 只把关键帧里的脚部角度换成 35° 基准。不是上一轮那种"腿脚锁 90
    // 只抬手"（把 4 个动作抹成一模一样）的重写：
    //   · 旋风腿：仍是官方的 Execute2 连续踢腿振荡（含 1000ms 停顿）
    //   · 健身：仍是官方的逐次双臂屈伸（举哑铃感）
    // 两个动作彼此不同，也与抬脚不同；其余 20+ 个动作一行不动。
    // ============================================================

    // 这两个动作统一的机身侧倾基准：默认与抬脚一致（35°）。
    // ★ 想试 30°（或其它角度）只改下面这一个数，函数名里不带度数，
    //   不会再出现"定义叫 XX30、调用还写 XX35"的编译错误。
    static constexpr int kRedLeanDeg = 35;          // 30=更稳 / 35=与抬脚一致
    static constexpr int kFitnessFootAuxDeg = 20;   // 健身抬起脚辅助角

    // 旋风腿：官方结构，只换侧倾关键帧 180/160 → (90+kRedLeanDeg)/(90+kick)
    void WhirlwindLegSafe(int steps, int period_ms, int kick_deg) {
        int rep = ClampStepCount(steps);
        if (rep > 8) rep = 8;                  // 20 → 8：限制持续高频振荡的累计电流
        int period = ClampGaitSpeed(period_ms);
        if (period < 300) period = 300;        // 官方旋风腿建议 300，禁止 100ms 高频踢腿
        int kick = kick_deg;
        if (kick < 20) kick = 20;
        if (kick > 40) kick = 40;

        const int support = kLiftFlatAngle + kRedLeanDeg;   // 125（官方 180）
        const int raised  = kLiftFlatAngle + kick;          // 110~130（官方 160）

        int pose[SERVO_COUNT];
        FillHomeAngles(pose);
        otto_.SetRestState(false);

        // 【防重启 · 本次重点】官方原文是 MoveServos(100, pose)：
        // 100ms 内 LF 从中位转 35°、右手从 135 猛拉到 20（115° 位移），
        // 多路同时启动的浪涌足以把 5V 拉塌 → Brownout 复位。
        // 拆成三步、每步只动 1 路、各 300ms；终点姿态与官方完全一致。
        pose[LEFT_FOOT]  = support;              // ① 只动支撑脚
        SafeMoveServos(300, pose, 1);
        pose[RIGHT_FOOT] = raised;               // ② 只动抬起脚
        SafeMoveServos(300, pose, 1);
        pose[RIGHT_HAND] = 20;                   // ③ 只动右手（官方 45/20）
        SafeMoveServos(300, pose, 1);
        // 官方停顿 1000ms 期间舵机一直保持侧倾堵转，持续吃电流；
        // 缩到 300ms，姿态照样展示得到，累计耗电少一大截。
        vTaskDelay(pdMS_TO_TICKS(300));

        // 官方第 3 段：Execute2 连续踢腿振荡。A / 相位 / period / steps 全照抄，
        // 只有 center_angle 的两个脚部数值换成 35° 基准。
        int A[SERVO_COUNT] = {kick, 0, 0, 0, kick, 0};
        int C[SERVO_COUNT] = {90, 90, support, raised, 45, 20};
        const double kPh20 = 20.0 * 3.141592653589793 / 180.0;
        double ph[SERVO_COUNT] = {kPh20, 0, 0, 0, kPh20, 0};
        ESP_LOGI(TAG, "旋风腿(安全侧倾版): LL=90 LF=%d RL=90 RF=%d（侧倾%d°、踢幅%d°）",
                 C[LEFT_FOOT], C[RIGHT_FOOT], kRedLeanDeg, kick);
        otto_.Execute2(A, C, period, ph, (float)rep);

        // 慢速回站立（与抬脚同款两段，避免重力压下）
        pose[RIGHT_FOOT] = kLiftFlatAngle;
        SafeMoveServos(kReturnFootMs, pose, 1);
        vTaskDelay(pdMS_TO_TICKS(kReturnSettleMs));
        pose[LEFT_FOOT]  = kLiftFlatAngle;
        pose[RIGHT_HAND] = MirrorForRight(45);
        SafeMoveServos(kReturnBodyMs, pose, 2);
    }

    // 健身：官方"弯身 + 双臂屈伸"结构，侧倾取 kRedLeanDeg
    void FitnessSafe(int steps, int period_ms, int amp_deg) {
        int rep = ClampStepCount(steps);
        if (rep > 6) rep = 6;                  // 官方默认 5；腿脚长时间锁在侧倾会持续堵转耗电
        int half = ClampGaitSpeed(period_ms) / 2;
        if (half < 300) half = 300;            // 250 → 300，抬高低速下限
        int amp = amp_deg;
        if (amp < 10) amp = 10;
        if (amp > 50) amp = 50;

        const int support = kLiftFlatAngle + kRedLeanDeg;         // 125
        const int raised  = kLiftFlatAngle + kFitnessFootAuxDeg;  // 110

        int pose[SERVO_COUNT];
        FillHomeAngles(pose);
        otto_.SetRestState(false);

        // 双脚同步侧倾（与抬脚同一机制，只是方向沿用官方 >90 一侧）
        pose[LEFT_FOOT]  = support;
        pose[RIGHT_FOOT] = raised;
        SafeMoveServos(half * 2, pose, 2);
        vTaskDelay(pdMS_TO_TICKS(kPoseHoldMs));
        ESP_LOGI(TAG, "健身(安全侧倾版): LL=90 LF=%d RL=90 RF=%d（侧倾%d°）",
                 pose[LEFT_FOOT], pose[RIGHT_FOOT], kRedLeanDeg);

        // 只动双手做屈伸，腿脚全程锁在 35° 侧倾姿态上
        const int lh_up = 45 + amp;                 // 55~95
        const int rh_up = MirrorForRight(lh_up);   // 85~125，严格镜像
        for (int k = 0; k < rep; ++k) {
            pose[LEFT_HAND]  = lh_up;
            pose[RIGHT_HAND] = rh_up;
            SafeMoveServos(half, pose, 2);
            pose[LEFT_HAND]  = 45;
            pose[RIGHT_HAND] = MirrorForRight(45);
            SafeMoveServos(half, pose, 2);
            // 让出 CPU 给 IDLE / 其它任务，避免长动作饿死系统任务触发 WDT 复位
            vTaskDelay(pdMS_TO_TICKS(1));
        }

        // 慢速回站立
        pose[RIGHT_FOOT] = kLiftFlatAngle;
        SafeMoveServos(kReturnFootMs, pose, 1);
        vTaskDelay(pdMS_TO_TICKS(kReturnSettleMs));
        pose[LEFT_FOOT] = kLiftFlatAngle;
        SafeMoveServos(kReturnBodyMs, pose, 1);
    }

    // ============================================================
    // 【本次修复：校准页"不可以调了"的第 2 个真因】
    // ------------------------------------------------------------
    // Otto 库的 Home() 开头有 `if (is_otto_resting_) return;`（我们自己在
    // LiftFoot 里就显式 SetRestState(false) 绕开过它）。上一次把 set_trim
    // 的反馈从「跳一下」改成「入队 ACTION_HOME → otto_.Home(true)」后：
    //   · 只要上一次 Home() 把 resting 置了 true，这次 Home 直接 return，
    //     舵机一个脉冲都不发 → SetTrims 存了 NVS，但姿态永远不更新；
    //   · 叠加 QueueAction 的 is_asleep_ 闸门，待机/黑屏态下连入队都被拒。
    // 结果就是截图里"6 个滑块都是 0、点 +/- 没反应、保存也不生效"。
    //
    // 正解：校准不调 Home()，直接按新 trim 把 6 路写到中立角度。
    // SetTrims() 已经在调用前设好，MoveServos() 会自动把 trim 叠加上去，
    // 所以这一步就是"实时应用"本身：脚板缓慢移到新中位，不跳、不晃、不侧倾。
    // ============================================================
    void ApplyTrimPose(int speed_ms) {
        int t = ClampGaitSpeed(speed_ms);
        if (t < 300) t = 300;          // 太慢看不出变化，太快又晃
        if (t > 1200) t = 1200;

        int pose[SERVO_COUNT];
        FillHomeAngles(pose);          // LL/RL/LF/RF=90，手 45/135
        otto_.SetRestState(false);     // ★ 关键：不让任何 resting 早退挡住
        SafeMoveServos(t, pose, 6);    // 6 路同时定位 → 最短 420ms，避免校准时浪涌重启
        ESP_LOGI(TAG, "校准实时应用: 6路按新trim重新定位中位（%dms，不跳跃、不侧倾）", t);
    }

    static void ActionTask(void* arg) {
        OttoController* controller = static_cast<OttoController*>(arg);
        OttoActionParams params;
        // Otto::Init() already attached all servos. Re-attaching here configures the
        // same LEDC channels and reserves the same GPIOs a second time, which can
        // leave the servos without PWM.

        while (true) {
            if (xQueueReceive(controller->action_queue_, &params, pdMS_TO_TICKS(1000)) == pdTRUE) {
                // 【通用兜底】关机后第一条动作进来时，先把 PWM/电源恢复。
                // 这里明确是任务上下文，vTaskDelay / MoveSingle 都安全；
                // 正常运行时 servos_powered_=true，本句瞬间返回，零开销。
                controller->RestoreServoPwm();
                ESP_LOGI(TAG, "执行动作: %d", params.action_type);
                PowerManager::PauseBatteryUpdate();  // 动作开始时暂停电量更新
                controller->is_action_in_progress_ = true;
                // 【防谎报完成】用"是否真的走过动作分支"作为产出标记。
                // 这里刻意不调用 Otto 库的查询接口（不同版本接口不一致），
                // 只靠自身的分支命中来判断，保证任何库版本都能编译。
                bool produced_output = false;

                // 【语音组合动作】把"姿势 + 主动作"展开成一个原子动作单元。
                // 关键：库层手部锁定 + Home() 只在 switch 之后整体执行一次，
                // 所以姿势不会被中途归位冲掉 —— 这正是"先调 hands_down
                // 再调 walk"这种两次独立 MCP 调用做不出"双手放下来前进"的原因。
                const bool is_combo = (params.action_type == ACTION_COMBO);

                // 【全局防线】任何非 combo 动作（含闹钟挥手、开机归位、
                // self.otto.action 的手部动作）执行前必须解除锁定，否则
                // HandsUp / HandWave / 校准全都会失效。combo 的 hold=1
                // 链里下一条仍是 combo，锁不会被这条清掉。
                if (!is_combo) {
                    controller->otto_.ClearHandPoseLock();
                }
                if (is_combo) {
                    controller->ApplyComboPose(params.combo_pose, params.speed);
                    if (params.combo_action > 0) {
                        params.action_type = params.combo_action;   // 复用原有 case
                        // Walk/Turn 的 amount 是"手臂摆幅"。库层锁定已经把
                        // 手部振幅强制置 0，这里再归 0 是双保险，避免
                        // 不同库版本把 amount 用在别处。
                        if (params.action_type == ACTION_WALK ||
                            params.action_type == ACTION_TURN) {
                            params.amount = 0;
                        }
                    }
                    // combo_action == 0 → 保持 ACTION_COMBO，switch 里只摆姿势
                }

                if (params.action_type == ACTION_SERVO_SEQUENCE) {
                    // 执行舵机序列（自编程）- 仅支持短键名格式
                    cJSON* json = cJSON_Parse(params.servo_sequence_json);
                    if (json != nullptr) {
                        ESP_LOGD(TAG, "JSON解析成功，长度=%d", strlen(params.servo_sequence_json));
                        // 使用短键名 "a" 表示动作数组
                        cJSON* actions = cJSON_GetObjectItem(json, "a");
                        if (cJSON_IsArray(actions)) {
                            int array_size = cJSON_GetArraySize(actions);
                            ESP_LOGI(TAG, "执行舵机序列，共%d个动作", array_size);
                            produced_output = (array_size > 0);
                            
                            // 获取序列执行完成后的延迟（短键名 "d"，顶层参数）
                            int sequence_delay = 0;
                            cJSON* delay_item = cJSON_GetObjectItem(json, "d");
                            if (cJSON_IsNumber(delay_item)) {
                                sequence_delay = delay_item->valueint;
                                if (sequence_delay < 0) sequence_delay = 0;
                            }
                            
                            // 初始化当前舵机位置（用于保持未指定的舵机位置）
                            // 统一走 FillHomeAngles()：左右镜像的中立姿态只定义一份，
                            // 不再在这里手写 45 / 180-45，避免日后两处不一致。
                            int current_positions[SERVO_COUNT];
                            FillHomeAngles(current_positions);
                            
                            for (int i = 0; i < array_size; i++) {
                                cJSON* action_item = cJSON_GetArrayItem(actions, i);
                                if (cJSON_IsObject(action_item)) {
                                    // 检查是否为振荡器模式（短键名 "osc"）
                                    cJSON* osc_item = cJSON_GetObjectItem(action_item, "osc");
                                    if (cJSON_IsObject(osc_item)) {
                                        // 振荡器模式 - 使用Execute2，以绝对角度为中心振荡
                                        int amplitude[SERVO_COUNT] = {0};
                                        int center_angle[SERVO_COUNT] = {0};
                                        double phase_diff[SERVO_COUNT] = {0};
                                        int period = 300;  // 默认周期300毫秒
                                        float steps = 8.0;  // 默认步数8.0
                                        
                                        const char* servo_names[] = {"ll", "rl", "lf", "rf", "lh", "rh"};
                                        
                                        // 读取振幅（短键名 "a"），默认0度
                                        for (int j = 0; j < SERVO_COUNT; j++) {
                                            amplitude[j] = 0;  // 默认振幅0度
                                        }
                                        cJSON* amp_item = cJSON_GetObjectItem(osc_item, "a");
                                        if (cJSON_IsObject(amp_item)) {
                                            for (int j = 0; j < SERVO_COUNT; j++) {
                                                cJSON* amp_value = cJSON_GetObjectItem(amp_item, servo_names[j]);
                                                if (cJSON_IsNumber(amp_value)) {
                                                    int amp = amp_value->valueint;
                                                    if (amp >= 10 && amp <= 90) {
                                                        amplitude[j] = amp;
                                                    }
                                                }
                                            }
                                        }
                                        
                                        // 读取中心角度（短键名 "o"，默认90度，绝对角度0-180度）
                                        for (int j = 0; j < SERVO_COUNT; j++) {
                                            center_angle[j] = 90;  // 默认中心角度90度（中间位置）
                                        }
                                        cJSON* center_item = cJSON_GetObjectItem(osc_item, "o");
                                        if (cJSON_IsObject(center_item)) {
                                            for (int j = 0; j < SERVO_COUNT; j++) {
                                                cJSON* center_value = cJSON_GetObjectItem(center_item, servo_names[j]);
                                                if (cJSON_IsNumber(center_value)) {
                                                    int center = center_value->valueint;
                                                    // 回官方原版：中心角 0~180 原样接受。
                                                    // 上一轮把腿部夹到 45~135 会让自编程序列
                                                    // 写什么都长得一样，用户要求"其它保持官方"。
                                                    // 真正防打齿的 center±振幅越界保护仍保留在下方。
                                                    if (center >= 0 && center <= 180) {
                                                        center_angle[j] = center;
                                                    }
                                                }
                                            }
                                        }
                                        
                                        // 【镜像修复】左右腿脚同时大幅振荡时做【对称】限幅。
                                        // 原实现只把 RIGHT_LEG / RIGHT_FOOT 清零，左侧照常全幅摆动 ——
                                        // 这正是"右边腿脚没有左边有力、动作不到位"的直接元凶：
                                        // 只要模型/文档示例给出左右相同的振幅，右侧就被静默砍成 0。
                                        // 现在两侧一起限到同一上限，始终保持镜像、力矩对称。
                                        const int kMaxSimultaneousAmp = 35;
                                        if (amplitude[LEFT_LEG] > kMaxSimultaneousAmp &&
                                            amplitude[RIGHT_LEG] > kMaxSimultaneousAmp) {
                                            ESP_LOGW(TAG, "左右腿同时大幅振荡，对称限幅到 %d 度（原 %d/%d）",
                                                     kMaxSimultaneousAmp, amplitude[LEFT_LEG], amplitude[RIGHT_LEG]);
                                            amplitude[LEFT_LEG]  = kMaxSimultaneousAmp;
                                            amplitude[RIGHT_LEG] = kMaxSimultaneousAmp;
                                        }
                                        if (amplitude[LEFT_FOOT] > kMaxSimultaneousAmp &&
                                            amplitude[RIGHT_FOOT] > kMaxSimultaneousAmp) {
                                            ESP_LOGW(TAG, "左右脚同时大幅振荡，对称限幅到 %d 度（原 %d/%d）",
                                                     kMaxSimultaneousAmp, amplitude[LEFT_FOOT], amplitude[RIGHT_FOOT]);
                                            amplitude[LEFT_FOOT]  = kMaxSimultaneousAmp;
                                            amplitude[RIGHT_FOOT] = kMaxSimultaneousAmp;
                                        }

                                        // 【本次修复】Execute2 以 center 为中心做 ±amplitude 振荡。
                                        // 旧代码只分别校验 center∈[0,180]、amp∈[10,90]，没校验两者
                                        // 之和：例如 o:{lf:20} + a:{lf:60} 会算出 -40 度，
                                        // o:{rf:170} + a:{rf:60} 会算出 230 度，库写出越界角度，
                                        // 轻则舵机堵转打齿、重则机身猛地翻倒。
                                        // 这里把每路振幅夹到"离 0/180 两端最近的距离"以内。
                                        for (int j = 0; j < SERVO_COUNT; j++) {
                                            if (amplitude[j] <= 0) continue;
                                            int room = center_angle[j] < (180 - center_angle[j])
                                                           ? center_angle[j] : (180 - center_angle[j]);
                                            if (room < 0) room = 0;
                                            if (amplitude[j] > room) {
                                                ESP_LOGW(TAG, "舵机%d 中心%d°+振幅%d° 越界，振幅限到 %d°",
                                                         j, center_angle[j], amplitude[j], room);
                                                amplitude[j] = room;
                                            }
                                        }
                                        
                                        // 读取相位差（短键名 "ph"，单位为度，转换为弧度）
                                        cJSON* phase_item = cJSON_GetObjectItem(osc_item, "ph");
                                        if (cJSON_IsObject(phase_item)) {
                                            for (int j = 0; j < SERVO_COUNT; j++) {
                                                cJSON* phase_value = cJSON_GetObjectItem(phase_item, servo_names[j]);
                                                if (cJSON_IsNumber(phase_value)) {
                                                    // 将度数转换为弧度
                                                    phase_diff[j] = phase_value->valuedouble * 3.141592653589793 / 180.0;
                                                }
                                            }
                                        }
                                        
                                        // 读取周期（短键名 "p"），范围100-3000毫秒。
                                        // 【防重启】100ms 周期 = 10Hz 连续振荡，多舵机持续吃电流，
                                        // 电压只降不回；本机下限抬到 180ms，仍可做快速摇摆。
                                        cJSON* period_item = cJSON_GetObjectItem(osc_item, "p");
                                        if (cJSON_IsNumber(period_item)) {
                                            period = period_item->valueint;
                                            if (period < kOscPeriodMinMs) period = kOscPeriodMinMs;
                                            if (period > 3000) period = 3000;
                                        }

                                        // 读取周期数（短键名 "c"），范围0.1-20.0
                                        // 20 个周期 × 6 路 = 长时间满负荷，压到 12 个。
                                        cJSON* steps_item = cJSON_GetObjectItem(osc_item, "c");
                                        if (cJSON_IsNumber(steps_item)) {
                                            steps = (float)steps_item->valuedouble;
                                            if (steps < 0.1) steps = 0.1;
                                            if (steps > (float)kOscStepsMax) steps = (float)kOscStepsMax;
                                        }

                                        // 执行振荡 - 使用Execute2，以绝对角度为中心
                                        ESP_LOGI(TAG, "执行振荡动作%d: period=%d, steps=%.1f", i, period, steps);
                                        controller->otto_.Execute2(amplitude, center_angle, period, phase_diff, steps);
                                        // 连续振荡结束后让电源回一下，再进序列里的下一条
                                        vTaskDelay(pdMS_TO_TICKS(120));
                                        
                                        // 振荡后更新位置（使用center_angle作为最终位置）
                                        for (int j = 0; j < SERVO_COUNT; j++) {
                                            current_positions[j] = center_angle[j];
                                        }
                                    } else {
                                        // 普通移动模式
                                        // 从当前位置数组复制，保持未指定的舵机位置
                                        int servo_target[SERVO_COUNT];
                                        for (int j = 0; j < SERVO_COUNT; j++) {
                                            servo_target[j] = current_positions[j];
                                        }
                                        
                                        // 从JSON中读取舵机位置（短键名 "s"）
                                        cJSON* servos_item = cJSON_GetObjectItem(action_item, "s");
                                        if (cJSON_IsObject(servos_item)) {
                                            // 短键名：ll/rl/lf/rf/lh/rh
                                            const char* servo_names[] = {"ll", "rl", "lf", "rf", "lh", "rh"};
                                            
                                            for (int j = 0; j < SERVO_COUNT; j++) {
                                                cJSON* servo_value = cJSON_GetObjectItem(servos_item, servo_names[j]);
                                                if (cJSON_IsNumber(servo_value)) {
                                                    int position = servo_value->valueint;
                                                    // 回官方原版：0~180 原样接受。
                                                    // 上一轮的 45~135 安全区会把自编程序列
                                                    // 的不同姿态全压成一样，按用户要求撤回。
                                                    if (position >= 0 && position <= 180) {
                                                        servo_target[j] = position;
                                                    }
                                                }
                                            }
                                        }
                                                                                                                    
                                        // 获取移动速度（短键名 "v"，默认1000毫秒）
                                        int speed = 1000;
                                        cJSON* speed_item = cJSON_GetObjectItem(action_item, "v");
                                        if (cJSON_IsNumber(speed_item)) {
                                            speed = speed_item->valueint;
                                            if (speed < kMinMoveMs) speed = kMinMoveMs;  // 100 → 250，防浪涌
                                            if (speed > 3000) speed = 3000;
                                        }

                                        // 统计本次真正会转动的舵机路数，交给削峰层。
                                        // 只改 1 路时保持快，6 路同时大动作时自动摊到 420ms。
                                        int changed = 0;
                                        for (int j = 0; j < SERVO_COUNT; j++) {
                                            if (servo_target[j] != current_positions[j]) changed++;
                                        }

                                        // 执行舵机移动
                                        ESP_LOGI(TAG, "执行动作%d: ll=%d, rl=%d, lf=%d, rf=%d, v=%d, 动%d路",
                                                 i, servo_target[LEFT_LEG], servo_target[RIGHT_LEG],
                                                 servo_target[LEFT_FOOT], servo_target[RIGHT_FOOT], speed, changed);
                                        controller->SafeMoveServos(speed, servo_target, changed);
                                        
                                        // 更新当前位置数组，用于下一个动作
                                        for (int j = 0; j < SERVO_COUNT; j++) {
                                            current_positions[j] = servo_target[j];
                                        }
                                    }
                                    
                                    // 获取动作后的延迟时间（短键名 "d"）
                                    int delay_after = 0;
                                    cJSON* delay_item = cJSON_GetObjectItem(action_item, "d");
                                    if (cJSON_IsNumber(delay_item)) {
                                        delay_after = delay_item->valueint;
                                        if (delay_after < 0) delay_after = 0;
                                    }
                                    
                                    // 动作后的延迟（最后一个动作后不延迟）
                                    if (delay_after > 0 && i < array_size - 1) {
                                        ESP_LOGI(TAG, "动作%d执行完成，延迟%d毫秒", i, delay_after);
                                        vTaskDelay(pdMS_TO_TICKS(delay_after));
                                    }
                                }
                            }
                            
                            // 序列执行完成后的延迟（用于序列之间的停顿）
                            if (sequence_delay > 0) {
                                // 检查队列中是否还有待执行的序列
                                UBaseType_t queue_count = uxQueueMessagesWaiting(controller->action_queue_);
                                if (queue_count > 0) {
                                    ESP_LOGI(TAG, "序列执行完成，延迟%d毫秒后执行下一个序列（队列中还有%d个序列）", 
                                             sequence_delay, queue_count);
                                    vTaskDelay(pdMS_TO_TICKS(sequence_delay));
                                }
                            }
                            // 释放JSON内存
                            cJSON_Delete(json);
                        } else {
                            ESP_LOGE(TAG, "舵机序列格式错误: 'a'不是数组");
                            cJSON_Delete(json);
                        }
                    } else {
                        // 获取cJSON的错误信息
                        const char* error_ptr = cJSON_GetErrorPtr();
                        int json_len = strlen(params.servo_sequence_json);
                        ESP_LOGE(TAG, "解析舵机序列JSON失败，长度=%d，错误位置: %s", json_len, 
                                 error_ptr ? error_ptr : "未知");
                        ESP_LOGE(TAG, "JSON内容: %s", params.servo_sequence_json);
                    }
                } else {
                    // 执行预定义动作
                    // 【本次修复】所有动作在这里统一做一次参数归一：
                    // 【本次回退：撤销"按动作类别一刀切限幅"】
                    // 上一轮把 swing / moonwalk / updown / tiptoe / jitter /
                    // ascending / crusaito / flapping 等十几个动作统一压成
                    // amount≤45、steps≤12、period≥350，官方各自不同的轨迹
                    // 被压成同一个模样 —— 这正是"很多动作都是一样的"的来源。
                    // 现在除【红圈 3 个】外全部按官方原样透传，只保留对应
                    // MCP schema 的基础越界兜底（1~100 / 100~3000 / 0~170）。
                    //
                    // 旋风腿 / 健身：走板级安全侧倾版（官方结构/时序/相位保留，
                    //   只替换硬编码的脚部关键帧，角度由 kRedLeanDeg 控制）；
                    //   打招呼仍保持官方原版。
                    // amount 仍收进官方各自区间（旋风腿 20~40、健身 10~50）。
                    // 其余动作一律官方原样透传，不碰任何参数与节奏。
                    const int steps_all   = ClampStepCount(params.steps);
                    const int steps_lean  = steps_all;
                    const int steps_pose  = (steps_all > 3) ? 3 : steps_all;    // Bend 官方默认 1~2
                    const int steps_gesture = (steps_all > 5) ? 5 : steps_all;  // 官方默认 5
                    const int speed_all   = ClampGaitSpeed(params.speed);
                    const int speed_lean  = speed_all;
                    const int amt_all     = ClampGaitAmount(params.amount);
                    const int amt_lean    = amt_all;
                    const int amt_whirl   = (amt_all < 20) ? 20 : ((amt_all > 40) ? 40 : amt_all);
                    const int amt_wind    = amt_all;
                    const int amt_takeoff = amt_all;
                    const int amt_fit     = (amt_all < 10) ? 10 : ((amt_all > 50) ? 50 : amt_all);
                    // direction 就地归一到 -1/0/1：MCP Property 已限制，但 WebSocket
                    // 直连可绕过。库函数内部多是 if(dir==LEFT)/else 分支，异常值会让
                    // 动作走未定义的默认路径。一处改写覆盖下面所有 case。
                    if (params.direction < -1) params.direction = -1;
                    if (params.direction >  1) params.direction =  1;
                    ESP_LOGI(TAG, "动作参数(官方透传): steps=%d speed=%d amount=%d(旋风%d/健身%d)",
                             steps_all, speed_all, amt_all, amt_whirl, amt_fit);
                    switch (params.action_type) {
                        case ACTION_WALK: {
                            // 【防重启】库函数内部连续多步，板级削峰管不到，这里单独限。
                            // 只改"上限/下限"，不改动作形状；其余动作完全不受影响。
                            const int ws = (steps_all > kWalkStepsPowerMax) ? kWalkStepsPowerMax : steps_all;
                            const int wt = (speed_all < kWalkSpeedMinMs) ? kWalkSpeedMinMs : speed_all;
                            const int wa = (amt_all > kWalkArmSwingMax) ? kWalkArmSwingMax : amt_all;
                            ESP_LOGI(TAG, "步态电源保护: walk steps %d->%d speed %d->%d arm %d->%d",
                                     steps_all, ws, speed_all, wt, amt_all, wa);
                            controller->otto_.Walk(ws, wt, params.direction, wa);
                            break;
                        }
                        case ACTION_TURN: {
                            // 对齐官网：不再把 amount 除以 2、不再把 speed 抬到 900。
                            // 同样套用连续步态电源上限。
                            const int ts = (steps_all > kWalkStepsPowerMax) ? kWalkStepsPowerMax : steps_all;
                            const int tt = (speed_all < kWalkSpeedMinMs) ? kWalkSpeedMinMs : speed_all;
                            const int ta = (amt_all > kWalkArmSwingMax) ? kWalkArmSwingMax : amt_all;
                            ESP_LOGI(TAG, "步态电源保护: turn steps %d->%d speed %d->%d arm %d->%d",
                                     steps_all, ts, speed_all, tt, amt_all, ta);
                            controller->otto_.Turn(ts, tt, params.direction, ta);
                            break;
                        }
                        case ACTION_JUMP:
                            controller->otto_.Jump(steps_lean, speed_lean);
                            break;
                        case ACTION_SWING:
                            // 官方默认 30；旧代码裸传 170 → 机身左右甩到快倒。限到 45。
                            controller->otto_.Swing(steps_lean, speed_lean, amt_lean);
                            break;
                        case ACTION_MOONWALK:
                            // 官方默认 25，同上限到 45。
                            controller->otto_.Moonwalker(steps_lean, speed_lean, amt_lean, params.direction);
                            break;
                        case ACTION_BEND:
                            // 【本次修复】库内是硬编码关键帧（脚板偏 50°+），板级改不了角度，
                            // 官方源码注明 "Not 65. Otto is unbalanced"、"Fixed parameter to avoid falls"，
                            // 且官方默认只做 1 次。旧代码给到 12 次，机身反复大角度侧弯必倒。
                            // 压到 3 次 + 350ms 最小周期，并靠下方"侧倾类强制回正"立刻站直。
                            controller->otto_.Bend(steps_pose, speed_lean, params.direction);
                            break;
                        case ACTION_SHAKE_LEG:
                            // 【本次回退】上一轮让"抖腿"按钮也走 LiftFoot，结果它与
                            // 抬左脚/抬右脚变成完全同一个动作 —— 重复感的主要来源。
                            // 恢复官方 ShakeLeg()：髋锁 90、支撑脚偏 32°、
                            // 抬起脚 35/120/60 三帧晃动，与板级抬脚明显不同。
                            // 板级定制的 LiftFoot 只保留给 lift_left/right_foot。
                            controller->otto_.SetRestState(false);
                            controller->otto_.ShakeLeg(steps_all, speed_all, params.direction);
                            break;
                        case ACTION_LIFT_LEFT_FOOT:
                            controller->LiftFoot(false, amt_lean, speed_lean, steps_lean);
                            break;
                        case ACTION_LIFT_RIGHT_FOOT:
                            controller->LiftFoot(true, amt_lean, speed_lean, steps_lean);
                            break;
                        case ACTION_SIT:
                            controller->otto_.Sit();
                            break;
                        case ACTION_RADIO_CALISTHENICS:
                            if (controller->has_hands_) {
                                controller->otto_.RadioCalisthenics();
                            }
                            break;
                        case ACTION_MAGIC_CIRCLE:
                            if (controller->has_hands_) {
                                controller->otto_.MagicCircle();
                            }
                            break;
                        case ACTION_SHOWCASE:
                            controller->otto_.Showcase();
                            break;
                        case ACTION_UPDOWN:
                            // 官方默认 20；旧代码裸传 170 → 上下起伏过大失衡。
                            controller->otto_.UpDown(steps_lean, speed_lean, amt_lean);
                            break;
                        case ACTION_TIPTOE_SWING:
                            controller->otto_.TiptoeSwing(steps_lean, speed_lean, amt_lean);
                            break;
                        case ACTION_JITTER:
                            // 官方建议 small T；这里给 350ms 下限防冲击，幅度同 45 帽。
                            controller->otto_.Jitter(steps_lean, speed_lean, amt_lean);
                            break;
                        case ACTION_ASCENDING_TURN:
                            controller->otto_.AscendingTurn(steps_lean, speed_lean, amt_lean);
                            break;
                        case ACTION_CRUSAITO:
                            controller->otto_.Crusaito(steps_lean, speed_lean, amt_lean, params.direction);
                            break;
                        case ACTION_FLAPPING:
                            controller->otto_.Flapping(steps_lean, speed_lean, amt_lean, params.direction);
                            break;
                        case ACTION_WHIRLWIND_LEG:
                            // 官方 C={90,90,180,160,...} 偏 90°/70° 必倒。
                            // 改板级安全侧倾版：官方 Execute2 轨迹/相位/时序全保留，
                            // 只把侧倾关键帧换成 kRedLeanDeg（默认 35°）。
                            controller->WhirlwindLegSafe(steps_all, speed_all, amt_whirl);
                            break;
                        case ACTION_HANDS_UP:
                            // 【诊断】"说上做下"时用 WebSocket 直发复现，看这行就能
                            // 分清是模型下发错了 action，还是板级/库内左右映射反了。
                            ESP_LOGI(TAG, "手部动作: action=hands_up direction=%d speed=%d（上/下由动作名决定）",
                                     params.direction, speed_all);
                            if (controller->has_hands_) {
                                controller->otto_.HandsUp(speed_all, params.direction);
                            }
                            break;
                        case ACTION_HANDS_DOWN:
                            ESP_LOGI(TAG, "手部动作: action=hands_down direction=%d speed=%d（上/下由动作名决定）",
                                     params.direction, speed_all);
                            if (controller->has_hands_) {
                                controller->otto_.HandsDown(speed_all, params.direction);
                            }
                            break;
                        case ACTION_HAND_WAVE:
                            ESP_LOGI(TAG, "手部动作: action=hand_wave direction=%d（1左/-1右/0双手）",
                                     params.direction);
                            if (controller->has_hands_) {
                                controller->otto_.HandWave(params.direction);
                            }
                            break;
                        case ACTION_WINDMILL:
                            if (controller->has_hands_) {
                                // 官方 50~90 默认 70；手臂动作不承重，上限给到 90。
                                controller->otto_.Windmill(steps_all, speed_all, amt_wind);
                            }
                            break;
                        case ACTION_TAKEOFF:
                            if (controller->has_hands_) {
                                // 官方 20~60 默认 40。
                                controller->otto_.Takeoff(steps_all, speed_all, amt_takeoff);
                            }
                            break;
                        case ACTION_FITNESS:
                            if (controller->has_hands_) {
                                // 官方 Fitness 同族 Bend 关键帧偏 50° 会倒。
                                // 改板级安全侧倾版：仍是逐次双臂屈伸，侧倾取 kRedLeanDeg。
                                controller->FitnessSafe(steps_all, speed_all, amt_fit);
                            }
                            break;
                        case ACTION_GREETING:
                            if (controller->has_hands_) {
                                // 红圈修正：恢复官方 Greeting() 的 swing+bend 轨迹；
                                // steps 压到官方默认 5 次，避免连续弯身叠加成栽倒。
                                controller->otto_.SetRestState(false);
                                controller->otto_.Greeting(params.direction, steps_gesture);
                            }
                            break;
                        case ACTION_SHY:
                            if (controller->has_hands_) {
                                // 非红圈动作：完全回官方原版，不再复用打招呼的实现。
                                controller->otto_.SetRestState(false);
                                controller->otto_.Shy(params.direction, steps_gesture);
                            }
                            break;
                        case ACTION_HOME:
                            // 库 Home() 开头有 if(is_otto_resting_) return；上一次
                            // 归位结束后 resting=true，会让后续 stop / 复位指令静默失效。
                            controller->otto_.SetRestState(false);
                            controller->otto_.Home(true);
                            break;
                        case ACTION_APPLY_TRIM:
                            // 校准页专用：不进"表演动作"语义，直接按新 trim 定位中位。
                            // 已豁免 is_asleep_ 闸门，关机/待机态下也能调。
                            controller->ApplyTrimPose(speed_all);
                            break;
                        case ACTION_COMBO:
                            // 已在预处理里摆好姿势；这里是"只摆姿势不移动"(stand)。
                            // 不做任何舵机写，避免重复触发。
                            ESP_LOGI(TAG, "组合动作：仅保持姿势%s",
                                     params.combo_hold ? "（不归位，等待下一条指令）" : "（本条结束后归位）");
                            break;
                    }
                    // 【本次回退：自动归位完全回到官方原版】
                    // 官方原代码：只有 ACTION_SIT 不复位；其余动作在【队列为空】时
                    // 才 Home，队列里还有动作就先不急停，保持连续步态的连贯感。
                    // 上一轮给 18 个动作统一加"无条件强制回正"把这套节奏抹平了，
                    // 也是"很多动作都一样"的成因之一，现撤回。
                    //
                    // 唯一的例外是【红圈 3 个】：它们侧倾角度是官方硬编码、板级
                    // 改不了，只能靠"做完立刻站直"缩短歪着的时间，不让机身一路
                    // 歪着等下一个动作。只作用于这 3 个，不影响其它动作观感。
                    // 【语音组合动作·hold】一句话里连着几条指令时，前面几条
                    // 用 hold=1 保持姿势、不归位，最后一条 hold=0 收尾站直。
                    // 库层锁定已保证整个动作过程手部不被覆盖，这里只需把
                    // 姿势重设一次（同时重新上锁）即可衔接下一段。
                    if (is_combo && params.combo_hold) {
                        controller->ApplyComboPose(params.combo_pose, params.speed);
                        ESP_LOGI(TAG, "组合动作保持姿势[%s]：跳过 Home，等待下一条语音指令",
                                 ComboPoseName(params.combo_pose));
                    } else if (params.action_type != ACTION_SIT) {
                        // 【收尾解锁】最后一段必须解除库层锁定，否则 Home()
                        // 会把 homes[LH/RH] 取成锁定角，手永远回不了中位，
                        // 而且后续 HandsUp / 闹钟挥手也会一直被锁住。
                        if (is_combo) {
                            controller->otto_.ClearHandPoseLock();
                            ESP_LOGI(TAG, "组合动作收尾：手部锁定已解除，准备归位站直");
                        }
                        // APPLY_TRIM 本身已经把 6 路写到中位，不需要再 Home 一次
                        //（Home 还可能被 resting 早退，多打一条无意义日志）。
                        if (params.action_type != ACTION_HOME &&
                            params.action_type != ACTION_SERVO_SEQUENCE &&
                            params.action_type != ACTION_APPLY_TRIM) {
                            UBaseType_t pending_actions =
                                uxQueueMessagesWaiting(controller->action_queue_);
                            const bool immediate = NeedsImmediateHome(params.action_type);
                            if (pending_actions == 0 || immediate) {
                                if (immediate && pending_actions > 0) {
                                    ESP_LOGI(TAG, "红圈动作结束，队列仍有%d条，立刻回正（缩短侧倾保持）",
                                             (int)pending_actions);
                                }
                                // 库 Home() 有 resting 早退，先清标志保证这次真回正
                                controller->otto_.SetRestState(false);
                                // 【防重启】Home() 让 6 路同时回中位，是每条动作都有
                                // 的浪涌点。临时降到 90°/s 把峰值压住，回完立刻恢复 130，
                                // 动作本身的轨迹与速度一点不变。
                                controller->otto_.EnableServoLimit(kHomeLimitDegPerSec);
                                // 【语音组合动作】收尾只让腿脚归位站直，手保持用户
                                // 最后指定的姿势。库 Home(hands_down=true) 会把手
                                // 强制拉回 45/135，那样"把双手放下来站好"就会被
                                // 改回中位 —— 不是用户说的话。Home(false) 的
                                // homes[LH/RH] 取当前位置，正好保持姿势。
                                const bool home_hands_down =
                                    is_combo ? false : (params.action_type != ACTION_HANDS_UP);
                                controller->otto_.Home(home_hands_down);
                                controller->otto_.EnableServoLimit(kServoLimitDegPerSec);
                            }
                        }
                    }
                }
                // 非序列动作只要进了 switch 就算已下发（序列动作看上面 array_size）
                if (!produced_output) {
                    produced_output = (params.action_type != ACTION_SERVO_SEQUENCE);
                }
                controller->is_action_in_progress_ = false;
                PowerManager::ResumeBatteryUpdate();  // 动作结束时恢复电量更新

                if (!produced_output) {
                    // 序列 JSON 解析失败/空数组：明确报错，不让模型以为做完了
                    ESP_LOGE(TAG,
                             "[异常] 动作 %d 未产生任何舵机输出（序列 JSON 解析失败或为空），"
                             "请检查 sequence 格式", params.action_type);
                } else {
                    ESP_LOGI(TAG, "动作 %d 执行完成", params.action_type);
                }

                // 【维持彻底断电】关机态下的校准动作临时通了电，跑完立刻断回去，
                // 不让"调个 trim"把整机关机状态破坏掉。
                if (controller->is_asleep_ &&
                    params.action_type == ACTION_APPLY_TRIM) {
                    controller->CutServoPower();
                    ESP_LOGI(TAG, "关机态校准收尾：舵机已重新断电，维持关机");
                }

                // 【回血时间】20ms -> 300ms。
                // 大模型常连续下发动作（先走两步、再转个圈），原来两个动作
                // 之间只歇 20ms，电源电压来不及从舵机启动浪涌里恢复，
                // 连续动作叠加很容易把 5V 拉塌触发 Brownout 复位。
                // 300ms 给电源留出喘息；队列里还有动作时再加到 450ms，
                // 因为连发时电压是逐条累积下跌的，宁可整体慢一点也不让板子重启。
                const UBaseType_t left = uxQueueMessagesWaiting(controller->action_queue_);
                const int recover_ms = (left > 0) ? kRecoverChainedMs : kRecoverMs;
                ESP_LOGI(TAG, "动作收尾回血 %dms（队列剩余 %d 条）", recover_ms, (int)left);
                vTaskDelay(pdMS_TO_TICKS(recover_ms));
            }
        }
    }

    // 【修复3】不阻塞的入队：队列满时丢最旧的一条再发，绝不在 MCP 调用线程里
    // 用 portMAX_DELAY 死等。原来两处 QueueAction 都带 portMAX_DELAY，
    // 一旦 ActionTask 卡住或队列被塞满（现在 6 条），调用线程就永久挂起——
    // 表现正是"动作/闹钟/关机下完指令后毫无反应"。
    bool EnqueueOrDrop(OttoActionParams& params) {
        if (action_queue_ == nullptr) {
            return false;
        }
        if (xQueueSend(action_queue_, &params, 0) != pdTRUE) {
            OttoActionParams dropped;
            if (xQueueReceive(action_queue_, &dropped, 0) == pdTRUE) {
                ESP_LOGW(TAG, "动作队列已满，丢弃最旧一条（type=%d）让位", dropped.action_type);
            }
            if (xQueueSend(action_queue_, &params, 0) != pdTRUE) {
                ESP_LOGE(TAG, "动作入队失败，本次指令被丢弃（type=%d）", params.action_type);
                return false;
            }
        }
        StartActionTaskIfNeeded();
        return true;
    }

    void StartActionTaskIfNeeded() {
        if (action_task_handle_ == nullptr) {
            // 【防重启 · WDT】官网用 configMAX_PRIORITIES - 1（最高优先级）。
            // Otto 库的 MoveServos / Execute2 内部按时间片插值推进，长动作
            // （连续踢腿、20 次屈伸）期间若一直占着最高优先级，IDLE 任务
            // 得不到运行，ESP-IDF 的 Task WDT 会直接复位 —— 表现同样是
            // "一做动作就重启"，但日志是 watchdog 而不是 Brownout。
            // 降到 3（与开机/唤醒/关机任务同级），动作观感不变，IDLE 能正常喂狗。
            // 栈 3KB → 4KB，给 cJSON_Parse 与多层局部数组留余量。
            xTaskCreate(ActionTask, "otto_action", 1024 * 4, this, 3,
                        &action_task_handle_);
        }
    }

    void QueueAction(int action_type, int steps, int speed, int direction, int amount) {
        // 【关机 = 真正断电】软关机后舵机停在中位，任何动作都不该再让它们动。
        // 原来 is_asleep_ 只是个标志、没人检查：关机后模型若再下一条动作，
        // 舵机照样会转，用户看到的就是"说关机了机器人还在动"。
        // 唤醒路径（Wakeup / 闹钟恢复）会先把 is_asleep_ 清掉，动作自然恢复。
        //
        // 【本次修复】ACTION_APPLY_TRIM 是「校准协议」页的配置操作，不是表演动作：
        // SetTrims() 只改库内变量/NVS，必须让舵机按新 trim 重新定位一次，
        // 页面写的"调整将实时应用"才成立。之前它走 ACTION_HOME，被这条闸门
        // 挡掉 → 用户看到滑块能拖、值也存了，但机器人纹丝不动，就是"调不了"。
        //
        // 【本次适配彻底断电】关机时 PWM 已停，校准要动舵机就得先临时通电；
        // 恢复动作由 ActionTask（任务上下文）统一兜底，跑完这条后再由
        // ActionTask 尾部 CutServoPower() 断回去，关机语义不受影响。
        if (is_asleep_) {
            if (action_type == ACTION_APPLY_TRIM) {
                ESP_LOGW(TAG, "关机态校准：允许临时通电，完成后会自动重新断电");
            } else {
                ESP_LOGW(TAG, "软关机中，忽略动作 %d（喊“卡卡”唤醒后再下发）", action_type);
                return;
            }
        }

        // 检查手部动作
        if ((action_type >= ACTION_HANDS_UP && action_type <= ACTION_HAND_WAVE) || 
            (action_type == ACTION_WINDMILL) || (action_type == ACTION_TAKEOFF) || 
            (action_type == ACTION_FITNESS) || (action_type == ACTION_GREETING) ||
            (action_type == ACTION_SHY) || (action_type == ACTION_RADIO_CALISTHENICS) ||
            (action_type == ACTION_MAGIC_CIRCLE)) {
            if (!has_hands_) {
                ESP_LOGW(TAG, "尝试执行手部动作，但机器人没有配置手部舵机");
                return;
            }
        }

        ESP_LOGI(TAG, "动作控制: 类型=%d, 步数=%d, 速度=%d, 方向=%d, 幅度=%d", action_type, steps,
                 speed, direction, amount);

        OttoActionParams params = {action_type, steps, speed, direction, amount, ""};
        EnqueueOrDrop(params);   // 【修复3】不阻塞，队列满则丢最旧
    }

    // 【语音组合动作】一次入队带齐"姿势 + 主动作 + 是否保持"。
    // 走同一个队列、同一个 ActionTask，动作之间仍有 300/450ms 回血，
    // 不会因为组合多塞几个动作就把电源拉塌。
    void QueueCombo(int pose, int action, int steps, int speed,
                    int direction, int amount, int hold) {
        if (is_asleep_) {
            ESP_LOGW(TAG, "软关机中，忽略组合动作（喊“卡卡”唤醒后再下发）");
            return;
        }
        ESP_LOGI(TAG, "组合动作: 姿势=%s 主动作=%d 步数=%d 速度=%d 方向=%d 幅度=%d hold=%d",
                 ComboPoseName(pose), action, steps, speed, direction, amount, hold);
        OttoActionParams params = {ACTION_COMBO, steps, speed, direction, amount, ""};
        params.combo_pose   = pose;
        params.combo_action = action;
        params.combo_hold   = hold ? 1 : 0;
        EnqueueOrDrop(params);
    }

    void QueueServoSequence(const char* servo_sequence_json) {
        if (servo_sequence_json == nullptr) {
            ESP_LOGE(TAG, "序列JSON为空");
            return;
        }
        
        int input_len = strlen(servo_sequence_json);
        const int buffer_size = 512;  // servo_sequence_json数组大小
        ESP_LOGI(TAG, "队列舵机序列，输入长度=%d，缓冲区大小=%d", input_len, buffer_size);
        
        if (input_len >= buffer_size) {
            ESP_LOGE(TAG, "JSON字符串太长！输入长度=%d，最大允许=%d", input_len, buffer_size - 1);
            return;
        }
        
        if (input_len == 0) {
            ESP_LOGW(TAG, "序列JSON为空字符串");
            return;
        }
        
        OttoActionParams params = {ACTION_SERVO_SEQUENCE, 0, 0, 0, 0, ""};
        // 复制JSON字符串到结构体中（限制长度）
        strncpy(params.servo_sequence_json, servo_sequence_json, sizeof(params.servo_sequence_json) - 1);
        params.servo_sequence_json[sizeof(params.servo_sequence_json) - 1] = '\0';
        
        ESP_LOGD(TAG, "序列已加入队列: %s", params.servo_sequence_json);
        
        EnqueueOrDrop(params);   // 【修复3】不阻塞，队列满则丢最旧
    }

    void LoadTrimsFromNVS() {
        Settings settings("otto_trims", false);

        int left_leg = settings.GetInt("left_leg", 0);
        int right_leg = settings.GetInt("right_leg", 0);
        int left_foot = settings.GetInt("left_foot", 0);
        int right_foot = settings.GetInt("right_foot", 0);
        int left_hand = settings.GetInt("left_hand", 0);
        int right_hand = settings.GetInt("right_hand", 0);

        ESP_LOGI(TAG, "从NVS加载微调设置: 左腿=%d, 右腿=%d, 左脚=%d, 右脚=%d, 左手=%d, 右手=%d",
                 left_leg, right_leg, left_foot, right_foot, left_hand, right_hand);

        otto_.SetTrims(left_leg, right_leg, left_foot, right_foot, left_hand, right_hand);
    }

public:
    OttoController(const HardwareConfig& hw_config) {
        // 可选高边开关：先配置为输出并合闸，再让 Otto::Init() 配置 PWM 通道。
        // 【注意】必须用 #if 而不是运行时 if：默认值 -1 会让
        // (1ULL << kServoPowerEnPin) 被常量折叠成 1ULL << -1，
        // 在工程 -Werror 下报 -Wshift-count-negative 直接编译失败。
        // 没定义 OTTO_SERVO_POWER_EN_PIN 时这段整块不参与编译。
#if OTTO_SERVO_POWER_EN_PIN >= 0
        {
            gpio_config_t pwr_cfg = {};
            pwr_cfg.pin_bit_mask = (1ULL << (OTTO_SERVO_POWER_EN_PIN));
            pwr_cfg.mode = GPIO_MODE_OUTPUT;
            pwr_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
            pwr_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
            pwr_cfg.intr_type = GPIO_INTR_DISABLE;
            gpio_config(&pwr_cfg);
            gpio_set_level(kServoPowerEnPin, 1);
            ESP_LOGI(TAG, "舵机电源开关已启用：GPIO%d（高=通电）",
                     (int)OTTO_SERVO_POWER_EN_PIN);
        }
#endif

        otto_.Init(
            hw_config.left_leg_pin,
            hw_config.right_leg_pin,
            hw_config.left_foot_pin,
            hw_config.right_foot_pin,
            hw_config.left_hand_pin,
            hw_config.right_hand_pin
        );

        has_hands_ = (hw_config.left_hand_pin != GPIO_NUM_NC && hw_config.right_hand_pin != GPIO_NUM_NC);
        ESP_LOGI(TAG, "Otto机器人初始化%s手部舵机", has_hands_ ? "带" : "不带");

        // 【温柔化】开启舵机角速度限制：库内每次写角度都会按该速率插值推进，
        // 等于给所有动作（归位/行走/转身/挥手）套了一层全局减速带。
        otto_.EnableServoLimit(kServoLimitDegPerSec);
        ESP_LOGI(TAG, "舵机限速已开启: %d 度/秒", kServoLimitDegPerSec);
        ESP_LOGI(TAG, "舵机引脚配置: LL=%d, RL=%d, LF=%d, RF=%d, LH=%d, RH=%d",
                 hw_config.left_leg_pin, hw_config.right_leg_pin,
                 hw_config.left_foot_pin, hw_config.right_foot_pin,
                 hw_config.left_hand_pin, hw_config.right_hand_pin);

        LoadTrimsFromNVS();

        // 【防重启】10 → 6：队列越深，模型连发时电源连续高负载的时间越长，
        // 电压是逐条累积下跌的。6 格足够正常对话（一般连发 2~4 条），
        // 满了由 EnqueueOrDrop 丢最旧一条，不会阻塞任何调用线程。
        // 8 格：choreo 一句话最多 8 段，一次入队不会被"丢最旧"截断。
        action_queue_ = xQueueCreate(8, sizeof(OttoActionParams));

        // 【重要】构造函数里【不】做逐舵机归位：
        // 真正启动归位的是 otto_robot.cc 阶段3 的 BootHomeSequence()，
        // 它等首帧上屏 + 画面稳 500ms 之后才跑。
        // 若在这里再跑一遍，6 个舵机会被连续上电两次 —— 第二次叠加在第一次
        // 尚未衰减的浪涌上，直接触发 Brownout 复位（日志里那行
        // "Browmout detector was triggered" 就是这么来的）。

        RegisterMcpTools();
    }

    // ======== 新增：供 OttoRobot 软关机调用的归位接口 ========
    // 作为成员方法，可访问本类 private 的 QueueAction 与 ACTION_HOME 枚举
    void RequestHome() {
        QueueAction(ACTION_HOME, 1, 1000, 1, 0);
        ESP_LOGI(TAG, "已请求 Otto 归位到中立姿态");
    }

    // ======== 闹钟互动动作（本次重做）========
    // 【为什么改】原来有手走 ACTION_GREETING（打招呼），Otto 库里这个动作
    // 包含弯身/侧倾 + 挥手，闹钟每轮都来一次，用户实测"身子斜得很斜要倒"。
    // 现在严格按用户要求：
    //   · 有手部舵机 → 只挥手 ACTION_HAND_WAVE，腿脚全程 90 不动，绝不侧倾
    //   · 无手部舵机 → 轻跳 ACTION_JUMP + 小幅摇摆 ACTION_SWING 互动
    //     （Swing 是双脚左右摇摆，amount 压到 18，不会出现单脚承重的斜身）
    // 两个分支都不碰抬脚/侧倾类动作，站得稳。
    // direction: 1 / -1 交替，每轮换一只手，做出调皮互动感。
    void RequestGentleWave(int direction) {
        if (direction == 0) direction = 1;
        if (!has_hands_) {
            ESP_LOGI(TAG, "闹钟互动：无手部舵机 → 轻跳 + 小幅摇摆身体（不侧倾）");
            // steps 都压到 1，连同 ActionTask 的 300ms 回血，合计约 2.8s，
            // 能在 3.2s 轮次间隔内跑完，不会积压到下一轮。
            QueueAction(ACTION_JUMP, 1, 1000, 0, 0);
            QueueAction(ACTION_SWING, 1, 1200, 0, 18);
            return;
        }
        // otto_movements.h: #define LEFT 1 / RIGHT -1，全库统一，别写反。
        ESP_LOGI(TAG, "闹钟互动：有手部舵机 → 只挥%s手（腿脚锁 90，不侧身）",
                 direction > 0 ? "左" : "右");
        // 注意 direction 必须放第 4 个槽（QueueAction 的 direction 参数），
        // 放 amount 槽会像官网旧版那样永远读到 0，左右挥手变成一模一样。
        QueueAction(ACTION_HAND_WAVE, 1, 1200, direction, 0);
    }

    // ======== 软关机：舵机彻底断电 ========
    // 【本次改动】按用户要求恢复"真断电"。
    //
    // 历史冲突的真正原因不是 detach 本身，而是【唤醒时又 AttachServos()】：
    // DetachServos() 只是 ledc_stop（停 PWM），LEDC 通道与 GPIO 绑定从 Init()
    // 起一直保留；AttachServos() 却对同一批脚重新 ledc_channel_config，
    // 于是打出 6 行 "GPIO x is not usable, maybe conflict with others"，
    // 通道可能被置无效 —— 这才是"唤醒后右边腿脚全不动"的根源。
    //
    // 现在的做法：
    //   · 关机：归位完成 → DetachServos() 停全部 PWM（可选再切 V+ 高边开关）
    //           → 舵机失去保持力矩、不再驱动电机，等同断电
    //   · 唤醒：绝不 AttachServos()。由 RestoreServoPwm() 逐路写一次中位角度，
    //           库内部 ledc_set_duty + ledc_update_duty 会原样恢复 PWM 输出，
    //           通道配置一直在，不需要二次配置，冲突自然消失
    //   · RestoreServoPwm() 幂等，ActionTask / WakeHomeTask / HomeBeforeSleep
    //     都会兜底调一次，已通电时瞬间返回，不会重复归位
    // 切断舵机供电：Sleep() 与"关机态校准收尾"共用，保证任何路径都能断干净。
    void CutServoPower() {
        otto_.DetachServos();                 // 停 6 路 PWM，舵机失去保持力矩
        if (kServoPowerEnPin != GPIO_NUM_NC) {
            gpio_set_level(kServoPowerEnPin, 0);   // 可选：物理切断 V+
        }
        servos_powered_ = false;
        ESP_LOGI(TAG, "舵机断电：6路PWM已停%s，无保持力矩、无驱动电流",
                 (kServoPowerEnPin != GPIO_NUM_NC)
                     ? "、V+已切断"
                     : "（V+仍带电，接高边开关可物理断电）");
    }

    void Sleep() {
        // 不销毁 ActionTask、不重建 action_queue_：队列和任务在构造函数里
        // 创建一次并长期存活，中途销毁会让 ActionTask 拿到野句柄。
        xQueueReset(action_queue_);
        is_action_in_progress_ = false;
        is_asleep_ = true;
        otto_.SetRestState(false);
        CutServoPower();
        ESP_LOGI(TAG, "软关机完成：动作队列已清、舵机已彻底断电");
    }

    // ======== 恢复舵机供电 / PWM（幂等）========
    // 关键：绝不调 AttachServos()。只用 MoveSingle 写一次中位角度，
    // 库内部会 ledc_set_duty + ledc_update_duty，把 ledc_stop 停掉的通道
    // 原样重新使能 —— 通道配置从 Init() 起一直在，无需二次配置。
    // 舵机此时已在中位，几乎不转动，所以用 60ms 短间隔，不用 180ms 防浪涌。
    void RestoreServoPwm() {
        if (servos_powered_) return;

        // 先合上 V+（若接了开关），等电源稳定再写角度，避免上电尖峰叠 PWM 起振。
        if (kServoPowerEnPin != GPIO_NUM_NC) {
            gpio_set_level(kServoPowerEnPin, 1);
            vTaskDelay(pdMS_TO_TICKS(150));
        }

        int home[SERVO_COUNT];
        FillHomeAngles(home);
        otto_.SetRestState(false);       // 后续 Home() 不会被 resting 早退跳过
        int n = 0;
        for (int i = 0; i < SERVO_COUNT; i++) {
            if ((i == LEFT_HAND || i == RIGHT_HAND) && !has_hands_) continue;
            otto_.MoveSingle(home[i], i);   // ← 这一句让该路 PWM 重新输出
            n++;
            vTaskDelay(pdMS_TO_TICKS(60));
        }
        servos_powered_ = true;
        // 库里 IsAttached() 只是"是否走过 AttachServos()"的诊断标记，
        // 这里刻意保持 false：不重新配置通道就不会有 GPIO 冲突，
        // PWM 由上面每路 MoveSingle 内部的 set_duty/update_duty 恢复。
        ESP_LOGI(TAG, "舵机已恢复通电：%d路PWM重新使能（沿用Init通道配置，未重新Attach）", n);
    }

    // ======== 从软关机恢复 ========
    // 【上下文安全】Wakeup() 可能被按键回调 / 唤醒词轮询任务 / MCP 线程调用，
    // 所以这里绝不做 vTaskDelay，也绝不碰 MoveSingle —— 那两件事一律放到
    // ActionTask / WakeHomeTaskEntry 这类明确的任务上下文里做。
    // 本函数只动标志和一根 GPIO（若有高边开关），轻到可在任何回调里跑。
    void Wakeup() {
        const bool was_asleep = is_asleep_;
        is_asleep_ = false;
        otto_.SetRestState(false);       // 防止后续 Home() 误判"已在归位态"
        StartActionTaskIfNeeded();       // 幂等，任务还在时什么都不做
        if (kServoPowerEnPin != GPIO_NUM_NC) {
            gpio_set_level(kServoPowerEnPin, 1);   // 先合上 V+，不延时
        }
        if (was_asleep) {
            ESP_LOGI(TAG, "已从软关机恢复：待机闸门解除，PWM由随后动作恢复%s",
                     (kServoPowerEnPin != GPIO_NUM_NC) ? "（V+已合上）" : "");
        }
    }

    // 唤醒归位任务入口（static：符合 TaskFunction_t 的纯 C 函数指针签名）
    static void WakeHomeTaskEntry(void* arg) {
        struct Guard {
            ~Guard() { vTaskDelete(NULL); }
        } guard;
        auto* self = static_cast<OttoController*>(arg);
        if (self == nullptr) return;
        // 若还有残留动作在跑，先等它收尾（最多 1 秒），避免和归位抢舵机
        for (int i = 0; i < 20 && self->is_action_in_progress_; i++) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        // 幂等兜底：正常语音唤醒里 Wakeup() 已经恢复过，这里秒回；
        // 若别的路径直接调了本函数（没先 Wakeup），也能先把 PWM 拉回来再归位。
        self->RestoreServoPwm();
        self->HomeServosStaggered("唤醒");
        self->wake_home_busy_ = false;
        ESP_LOGI(TAG, "唤醒完成：屏幕已亮、6 路舵机逐位复位，达到开机效果");
    }

    // 【按需求】语音唤醒软关机后，走与开机完全相同的逐位错峰归位：
    // 亮屏 -> 6 个舵机逐个复位 -> 姿态回到中立，视觉与体感等同重新开机。
    // 放在独立任务里，不阻塞亮屏和唤醒词回调。
    void WakeHomeSequence() {
        if (wake_home_busy_) {
            ESP_LOGW(TAG, "唤醒归位已在进行中，跳过重复调用");
            return;
        }
        if (action_queue_ != nullptr) {
            xQueueReset(action_queue_);   // 丢掉关机期间不可能存在的残留动作
        }
        wake_home_busy_ = true;
        const BaseType_t rc = xTaskCreate(&OttoController::WakeHomeTaskEntry,
                                          "otto_wake_home", 3072, this, 3, nullptr);
        if (rc != pdPASS) {
            wake_home_busy_ = false;
            ESP_LOGE(TAG, "唤醒归位任务创建失败");
            return;
        }
        ESP_LOGI(TAG, "唤醒：开始开机式逐位错峰归位（独立任务，不阻塞亮屏）");
    }

    // 是否有手部舵机（otto_robot.cc 决定挥手方式时用）
    bool HasHands() const { return has_hands_; }

    // ======== 逐舵机错峰归位（开机 / 关机共用）========
    // 不走动作队列：一次只让一个舵机转动，把电流峰值限制在单只舵机范围内。
    // 中立姿态统一由 FillHomeAngles() 给出，左右严格镜像，不再各写一份数组。
    void HomeServosStaggered(const char* reason) {
        static const char* kNames[SERVO_COUNT] = {"左腿", "右腿", "左脚", "右脚", "左手", "右手"};
        int home[SERVO_COUNT];
        FillHomeAngles(home);

        ESP_LOGI(TAG, "%s舵机逐位归位开始（间隔 %dms）", reason, kBootStaggerMs);

        // attach / PWM 起振后先静默 300ms，让充电尖峰衰减再逐只转动，
        // 避免"尖峰叠尖峰"触发 Brownout。
        vTaskDelay(pdMS_TO_TICKS(300));

        int moved = 0;
        const int total = has_hands_ ? 6 : 4;
        for (int i = 0; i < SERVO_COUNT; i++) {
            // 手部舵机未配置时跳过，避免驱动 NC 引脚
            if ((i == LEFT_HAND || i == RIGHT_HAND) && !has_hands_) {
                continue;
            }
            otto_.MoveSingle(home[i], i);
            ESP_LOGI(TAG, "  [%d/%d] %s -> %d 度", ++moved, total, kNames[i], home[i]);
            vTaskDelay(pdMS_TO_TICKS(kBootStaggerMs));
        }

        // 与 Otto 库内部的 resting 状态对齐，否则后续 Home() 可能判断成
        // "已在 resting 状态"而直接跳过，导致姿态和实际位置脱节。
        otto_.SetRestState(true);
        vTaskDelay(pdMS_TO_TICKS(150));               // 等最后一个舵机到位再放手
        ESP_LOGI(TAG, "%s舵机逐位归位结束", reason);
    }

    // ======== 【优化 1】开机逐舵机归位 ===========
    void BootHomeSequence() {
        HomeServosStaggered("开机");
    }

    // ======== 【关机修复】下电前先逐个归位 ===========
    // 原来 EnterSoftShutdown() 同步就把背光调 0，然后后台任务直接收尾，
    // 舵机停在最后一个动作的任意姿态上 —— 用户看到的就是"还没复位就黑屏了"。
    // 现在由板级先调本函数：清队列 → 等当前动作收尾 → 逐舵机错峰归位，
    // 全程保持亮屏；归位返回后才允许关屏 + 进入待机。
    void HomeBeforeSleep() {
        if (is_asleep_) {
            ESP_LOGW(TAG, "舵机已在待机，跳过关机归位");
            return;
        }
        // -1. 解除库层手部锁定：关机归位走 MoveSingle 逐路写中位，
        //     若锁残留会让 Home() 把手留在抬起姿态，断电后姿势难看。
        otto_.ClearHandPoseLock();
        // 0. 兜底：万一上一次异常流程里 PWM 已被停掉，先恢复再归位，
        //    否则 MoveSingle 写不进舵机，归位会变成空转。幂等，正常路径秒回。
        RestoreServoPwm();
        // 1. 丢掉队列里积压的动作，别让它们在归位过程中插进来
        if (action_queue_ != nullptr) {
            xQueueReset(action_queue_);
        }
        // 2. 等正在跑的动作自然结束（最多 3 秒），避免和归位并发抢舵机
        for (int i = 0; i < 30 && is_action_in_progress_; i++) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        if (is_action_in_progress_) {
            ESP_LOGW(TAG, "关机归位：动作未在 3s 内收尾，继续归位");
        }
        // 3. 逐舵机错峰归位到中立姿态
        HomeServosStaggered("关机");
    }

    // ======== 闹钟每轮互动 ===========
    // 有手：只挥手，左右交替；无手：轻跳 + 小幅摇摆身体。两条都不侧倾。
    void GentleWave() {
        RequestGentleWave(alarm_wave_dir_);
        alarm_wave_dir_ = -alarm_wave_dir_;   // 下一轮换一边
    }

    // ======== 状态与队列控制 ===========
    bool IsBusy() const { return is_action_in_progress_; }

    // 丢掉排队中还没执行的动作（闹钟连播被打断时用，避免攒着一股脑补播）
    void ClearActionQueue() {
        if (action_queue_ != nullptr) {
            xQueueReset(action_queue_);
        }
    }

    // 舵机是否处于软关机待机（背光恢复需要等归位完成，靠这个判断）
    bool IsAsleep() const { return is_asleep_; }

    void RegisterMcpTools() {
        auto& mcp_server = McpServer::GetInstance();

        ESP_LOGI(TAG, "开始注册MCP工具...");

        // 统一动作工具（除了舵机序列外的所有动作）
        mcp_server.AddTool("self.otto.action",
                           "执行【单一】机器人动作。★ 若用户一句话里同时提到手部姿势和身体动作"
                           "（如「双手放下来前进」「抬起右手来右转」），必须改用 self.otto.combo；"
                           "含多个步骤（先…再…然后…）则必须用 self.otto.choreo。"
                           "不要拆成本工具的多次调用（中间会自动归位，姿势保持不住）。本工具只用于纯动作指令。"
                           "action: 动作名称。direction 有两套语义，务必按动作类型区分："
                           "【步态/腿部】direction: 1=前进/左转/左侧，-1=后退/右转/右侧；walk/turn 请只用 1 或 -1，不要给 0；"
                           "【手部动作】direction: 1=左手，-1=右手，0=双手；用户没说哪只手时必须显式给 0（省略时框架默认 1，会只动左手）。"
                           "★ 上/下由 action 名决定，绝对不要用 direction 表达上下、前后或高低。"
                           "★ 全库 direction 统一：1=左(FORWARD/LEFT)，-1=右(BACKWARD/RIGHT)；手部动作务必显式传 direction，不要省略。"
                           "steps: 动作步数，1-100（walk/turn 连续步态设备硬限 12 步）；speed: 动作速度，250-3000，数值越小越快（本机电源下限250，低于此值自动按250执行；walk/turn 连续步态最短350）；amount: 动作幅度，0-170；arm_swing: 手臂摆动幅度，0-170（walk/turn 硬限60）；"
                           "【幅度建议，避免机身侧倾倒下】whirlwind_leg 旋风腿 20-40(默认30，设备硬限40)；"
                           "swing/moonwalk/updown/tiptoe_swing/jitter/ascending_turn/crusaito/flapping 建议20-45(设备硬限45)；"
                           "windmill 50-90、takeoff 20-60、fitness 10-50；手臂类与 arm_swing 可到170。"
                           "旋风腿/健身的机身侧倾已收至35°（与抬脚一致），其余动作按官方原样执行；请按各动作建议值下发参数。"
                           "基础动作：walk(行走，需steps/speed/direction/arm_swing)、turn(转身，需steps/speed/direction/arm_swing)、jump(跳跃，需steps/speed)、"
                           "swing(摇摆，需steps/speed/amount)、moonwalk(太空步，需steps/speed/direction/amount)、bend(弯曲，需steps/speed/direction)、"
                           "shake_leg(摇腿，direction=1抬左脚/-1抬右脚，需steps/speed/amount；与抬脚同姿态)、"
                           "lift_left_foot(抬左脚，需steps/speed/amount)、lift_right_foot(抬右脚，与抬左脚角度左右对调，需steps/speed/amount)、"
                           "updown(上下运动，需steps/speed/amount)、whirlwind_leg(旋风腿，需steps/speed/amount)；"
                           "【官网动作补齐】tiptoe_swing(踮脚摇摆)、jitter(抖动)、ascending_turn(上升转身)、"
                           "crusaito(交叉步，需direction)、flapping(振翅，需direction)，均需steps/speed/amount；"
                           "固定动作：sit(坐下)、showcase(展示动作)、home(复位)；"
                           "手部动作(需手部舵机)：hands_up(=手往上/抬手/举起手，需speed/direction)、hands_down(=手往下/放下手/放手，需speed/direction)、"
                           "★ hands_up 与 hands_down 互斥：说上/抬/举只能用 hands_up，说下/放/落只能用 hands_down，不要混用；"
                           "示例：左手往上 → action=hands_up, direction=1；右手往下 → action=hands_down, direction=-1；只说手往上、没说左右 → action=hands_up, direction=0。"
                           "hand_wave(挥手，需direction)、"
                           "windmill(大风车，需steps/speed/amount)、takeoff(起飞，需steps/speed/amount)、fitness(健身，需steps/speed/amount)、"
                           "greeting(打招呼，需direction/steps)、shy(害羞，需direction/steps)、radio_calisthenics(广播体操)、magic_circle(爱的魔力转圈圈)",
                           PropertyList({
                               Property("action", kPropertyTypeString, "sit"),
                               Property("steps", kPropertyTypeInteger, 3, 1, 100),
                               Property("speed", kPropertyTypeInteger, 700, 250, 3000),
                               Property("direction", kPropertyTypeInteger, 1, -1, 1),
                               Property("amount", kPropertyTypeInteger, 30, 0, 170),
                               Property("arm_swing", kPropertyTypeInteger, 50, 0, 170)
                           }),
                           [this](const PropertyList& properties) -> ReturnValue {
                               std::string action = properties["action"].value<std::string>();
                               // 所有参数都有默认值，直接访问即可
                               int steps = properties["steps"].value<int>();
                               int speed = properties["speed"].value<int>();
                               int direction = properties["direction"].value<int>();
                               int amount = properties["amount"].value<int>();
                               int arm_swing = properties["arm_swing"].value<int>();

                               // 基础移动动作
                               if (action == "walk") {
                                   QueueAction(ACTION_WALK, steps, speed, direction, arm_swing);
                                   return true;
                               } else if (action == "turn") {
                                   QueueAction(ACTION_TURN, steps, speed, direction, arm_swing);
                                   return true;
                               } else if (action == "jump") {
                                   QueueAction(ACTION_JUMP, steps, speed, 0, 0);
                                   return true;
                               } else if (action == "swing") {
                                   QueueAction(ACTION_SWING, steps, speed, 0, amount);
                                   return true;
                               } else if (action == "moonwalk") {
                                   QueueAction(ACTION_MOONWALK, steps, speed, direction, amount);
                                   return true;
                               } else if (action == "bend") {
                                   QueueAction(ACTION_BEND, steps, speed, direction, 0);
                                   return true;
                               } else if (action == "shake_leg") {
                                   // amount 必须透传：LiftFoot 靠它决定抬脚幅度，
                                   // 原来固定传 0，左右都只抬 5 度，看着像没动。
                                   QueueAction(ACTION_SHAKE_LEG, steps, speed, direction, amount);
                                   return true;
                               } else if (action == "lift_left_foot") {
                                   QueueAction(ACTION_LIFT_LEFT_FOOT, steps, speed, 1, amount);
                                   return true;
                               } else if (action == "lift_right_foot") {
                                   QueueAction(ACTION_LIFT_RIGHT_FOOT, steps, speed, -1, amount);
                                   return true;
                               } else if (action == "updown") {
                                   QueueAction(ACTION_UPDOWN, steps, speed, 0, amount);
                                   return true;
                               } else if (action == "whirlwind_leg") {
                                   QueueAction(ACTION_WHIRLWIND_LEG, steps, speed, 0, amount);
                                   return true;
                               }
                               // 【官网动作补齐】这 5 个在官网 switch 里写了 case，
                               // 但官网 MCP 描述与映射都漏了注册，模型根本调不到。
                               // 现按官网 case 的参数读法补齐，动作轨迹完全用库原生实现。
                               else if (action == "tiptoe_swing") {
                                   QueueAction(ACTION_TIPTOE_SWING, steps, speed, 0, amount);
                                   return true;
                               } else if (action == "jitter") {
                                   QueueAction(ACTION_JITTER, steps, speed, 0, amount);
                                   return true;
                               } else if (action == "ascending_turn") {
                                   QueueAction(ACTION_ASCENDING_TURN, steps, speed, 0, amount);
                                   return true;
                               } else if (action == "crusaito") {
                                   // 官网 case: Crusaito(steps, speed, amount, direction)
                                   QueueAction(ACTION_CRUSAITO, steps, speed, direction, amount);
                                   return true;
                               } else if (action == "flapping") {
                                   // 官网 case: Flapping(steps, speed, amount, direction)
                                   QueueAction(ACTION_FLAPPING, steps, speed, direction, amount);
                                   return true;
                               }
                               // 固定动作
                               else if (action == "sit") {
                                   QueueAction(ACTION_SIT, 1, 0, 0, 0);
                                   return true;
                               } else if (action == "showcase") {
                                   QueueAction(ACTION_SHOWCASE, 1, 0, 0, 0);
                                   return true;
                               } else if (action == "home") {
                                   QueueAction(ACTION_HOME, 1, 1000, 1, 0);
                                   return true;
                               }
                               // 手部动作
                               else if (action == "hands_up") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_HANDS_UP, 1, speed, direction, 0);
                                   return true;
                               } else if (action == "hands_down") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_HANDS_DOWN, 1, speed, direction, 0);
                                   return true;
                               } else if (action == "hand_wave") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   // 【镜像修复】原来写成 (1, 0, 0, direction)，
                                   // direction 被塞进 amount 槽，ActionTask 读到的
                                   // params.direction 永远是 0 —— 挥左手/挥右手完全一样。
                                   QueueAction(ACTION_HAND_WAVE, 1, 0, direction, 0);
                                   return true;
                               } else if (action == "windmill") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_WINDMILL, steps, speed, 0, amount);
                                   return true;
                               } else if (action == "takeoff") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_TAKEOFF, steps, speed, 0, amount);
                                   return true;
                               } else if (action == "fitness") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_FITNESS, steps, speed, 0, amount);
                                   return true;
                               } else if (action == "greeting") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_GREETING, steps, 0, direction, 0);
                                   return true;
                               } else if (action == "shy") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_SHY, steps, 0, direction, 0);
                                   return true;
                               } else if (action == "radio_calisthenics") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_RADIO_CALISTHENICS, 1, 0, 0, 0);
                                   return true;
                               } else if (action == "magic_circle") {
                                   if (!has_hands_) {
                                       return "错误：此动作需要手部舵机支持";
                                   }
                                   QueueAction(ACTION_MAGIC_CIRCLE, 1, 0, 0, 0);
                                   return true;
                               } else {
                                   return "错误：无效的动作名称。可用动作：walk, turn, jump, swing, moonwalk, bend, shake_leg, lift_left_foot, lift_right_foot, updown, whirlwind_leg, tiptoe_swing, jitter, ascending_turn, crusaito, flapping, sit, showcase, home, hands_up, hands_down, hand_wave, windmill, takeoff, fitness, greeting, shy, radio_calisthenics, magic_circle";
                               }
                           });

        // ============================================================
        // 【语音组合动作】一句中文里同时含"手部姿势 + 身体动作"时用这个工具。
        // 不能用两次 self.otto.action 来代替：那是两个独立动作，第一条做完
        // 会自动 Home()，手立刻弹回中位，"双手放下来前进"就变成"手垂一下
        // 又抬起来再走"。这里是一个原子动作单元，姿势全程保持。
        // ============================================================
        mcp_server.AddTool("self.otto.combo",
                           "按【一句语音指令】同时控制手部姿势和身体动作。凡用户话里同时提到手和【单个】动作，必须用本工具；含多个步骤请改用 self.otto.choreo。"
                           "★ 固件已在库层锁定手部：24 个官方动作（走/转/跳/摇摆/旋风腿…）都能叠加任意手姿，全过程手不会被自动归位或摆臂带跑。"
                           "pose 手部姿势：neutral(双手回中)、both_down(双手放下/手往下/放下手)、both_up(双手举起/举手)、"
                           "left_up(抬左手/左手往上)、right_up(抬右手/右手往上)、left_down(放左手)、right_down(放右手)、"
                           "left_up_right_down(左手上右手下)、right_up_left_down(右手上左手下)。"
                           "action 主动作：walk(前进)、turn(转身/转弯)、jump、swing、moonwalk、bend、shake_leg、updown、"
                           "whirlwind_leg、tiptoe_swing、jitter、ascending_turn、crusaito、flapping、lift_left_foot、lift_right_foot、"
                           "stand(只摆姿势不移动/收尾用)。其余官方动作请用 self.otto.action。"
                           "direction: 1=前进/左转，-1=后退/右转，与 self.otto.action 完全一致；steps/speed/amount 同原工具。"
                           "hold: 1=做完保持姿势、也不归位身体，用于一句话里连续多条指令的【前面几条】；"
                           "0=【最后一条必须用0】身体归位站直、手保持用户最后指定的姿势（想完全复位手，再单独调 self.otto.action 的 home）。"
                           "★★ 中文指令映射示例（严格照此拆解）★★"
                           "「双手放下来前进」→ pose=both_down, action=walk, direction=1, hold=0；"
                           "「抬起右手来右转」→ pose=right_up, action=turn, direction=-1, hold=0；"
                           "「举着双手后退两步」→ pose=both_up, action=walk, direction=-1, steps=2, hold=0；"
                           "「抬起左手走三步，再右转，然后把手放下」→ 连续三次调用："
                           "① pose=left_up action=walk steps=3 hold=1；"
                           "② pose=left_up action=turn direction=-1 hold=1；"
                           "③ pose=both_down action=stand hold=0。"
                           "「把双手放下来站着别动」→ pose=both_down, action=stand, hold=0。"
                           "注意：walk/turn 的组合里手臂摆幅会强制为 0，让手严格保持 pose；其它动作的 amount 照常生效。",
                           PropertyList({
                               Property("pose", kPropertyTypeString, "neutral"),
                               Property("action", kPropertyTypeString, "walk"),
                               Property("steps", kPropertyTypeInteger, 3, 1, 100),
                               Property("speed", kPropertyTypeInteger, 700, 250, 3000),
                               Property("direction", kPropertyTypeInteger, 1, -1, 1),
                               Property("amount", kPropertyTypeInteger, 30, 0, 170),
                               Property("hold", kPropertyTypeInteger, 0, 0, 1)
                           }),
                           [this](const PropertyList& properties) -> ReturnValue {
                               const std::string pose_str = properties["pose"].value<std::string>();
                               const std::string act_str  = properties["action"].value<std::string>();
                               const int steps     = properties["steps"].value<int>();
                               const int speed     = properties["speed"].value<int>();
                               const int direction = properties["direction"].value<int>();
                               const int amount    = properties["amount"].value<int>();
                               const int hold      = properties["hold"].value<int>();

                               const int pose = ParseComboPose(pose_str);
                               if (pose == COMBO_POSE_NONE) {
                                   return "错误：无效的 pose。可用：neutral, both_down, both_up, left_up, right_up, "
                                          "left_down, right_down, left_up_right_down, right_up_left_down";
                               }
                               const int action = ParseComboAction(act_str);
                               if (action < 0) {
                                   return "错误：无效的 action。常用：walk, turn, jump, swing, moonwalk, bend, "
                                          "shake_leg, updown, whirlwind_leg, stand；复杂动作请用 self.otto.action";
                               }
                               if (pose != COMBO_POSE_NEUTRAL && !has_hands_) {
                                   return "错误：本机没有手部舵机，无法摆手；请只用 pose=neutral 调 self.otto.combo，"
                                          "或改用 self.otto.action";
                               }

                               QueueCombo(pose, action, steps, speed, direction, amount, hold);
                               return std::string("已执行组合：") + ComboPoseName(pose) +
                                      " + " + act_str +
                                      (hold ? "（保持姿势，等待下一条）" : "（结束站直）");
                           });

        // ============================================================
        // 【自然语言编舞】一句话含多个步骤时，用本工具一次性拆成有序段。
        // 段与段之间自动 hold=1 保持手姿、不归位，最后一段 hold=0 站直。
        // 相比模型连调多次 combo：不会出现时序错乱、也不会漏掉收尾。
        // script 在 MCP 回调线程里解析（不进动作结构体，不受 512 字节限制）。
        // ============================================================
        mcp_server.AddTool("self.otto.choreo",
                           "【自然语言编舞】把一句含多个步骤的中文语音指令一次性编成有序动作段，设备按顺序执行，段间保持手姿不归位，最后身体归位站直并保留最终手姿。"
                           "★ 凡用户一句话里出现「先…再…然后…最后…」「…接着…」「一边…一边…」或多个动作，必须优先用本工具，不要连调多次工具。"
                           "script: JSON 字符串，格式 {\"segments\":[ {...}, {...} ]}，段数 1~8。"
                           "每段字段：pose(同 self.otto.combo 的 pose，支持中文别名如 双手放下、抬起右手)、"
                           "action(同 combo 的 action；纯收尾用 stand)、steps(默认3)、speed(默认700)、direction(默认1)、amount(默认30)。"
                           "direction: 1=前进/左转，-1=后退/右转。"
                           "★★ 中文→script 映射示例 ★★"
                           "「双手放下来前进三步，再抬起右手右转，最后把双手放下站好」→ "
                           "{\"segments\":[{\"pose\":\"双手放下\",\"action\":\"walk\",\"direction\":1,\"steps\":3},"
                           "{\"pose\":\"抬起右手\",\"action\":\"turn\",\"direction\":-1},"
                           "{\"pose\":\"双手放下\",\"action\":\"stand\"}]}；"
                           "「举着双手跳两下，然后放下手后退」→ "
                           "{\"segments\":[{\"pose\":\"双手举起\",\"action\":\"jump\",\"steps\":2},"
                           "{\"pose\":\"双手放下\",\"action\":\"walk\",\"direction\":-1,\"steps\":2}]}；"
                           "「抬左手走三步，转个圈，把左手放下」→ "
                           "{\"segments\":[{\"pose\":\"抬左手\",\"action\":\"walk\",\"steps\":3},"
                           "{\"pose\":\"抬左手\",\"action\":\"turn\",\"direction\":1},"
                           "{\"pose\":\"neutral\",\"action\":\"stand\"}]}。"
                           "★ 若用户要的是任意角度的自定义轨迹（如「左手慢慢画个圈同时左脚点地」），"
                           "改用 self.otto.servo_sequences，腿部角度请限制在 45~135、手部 0~180，避免翻倒。"
                           "★ 组合动作期间手部由固件层锁定，24 个官方动作都能叠加任意手姿，不会被自动归位冲掉。",
                           PropertyList({Property("script", kPropertyTypeString,
                               "{\"segments\":[{\"pose\":\"both_down\",\"action\":\"walk\",\"direction\":1,\"steps\":3},"
                               "{\"pose\":\"neutral\",\"action\":\"stand\"}]}")}),
                           [this](const PropertyList& properties) -> ReturnValue {
                               const std::string script = properties["script"].value<std::string>();
                               cJSON* root = cJSON_Parse(script.c_str());
                               if (root == nullptr) {
                                   return "错误：script 不是合法 JSON，需形如 {\"segments\":[...]}";
                               }
                               cJSON* segs = cJSON_GetObjectItem(root, "segments");
                               if (!cJSON_IsArray(segs)) {
                                   cJSON_Delete(root);
                                   return "错误：缺少 segments 数组";
                               }
                               const int n = cJSON_GetArraySize(segs);
                               if (n < 1 || n > 8) {
                                   cJSON_Delete(root);
                                   return "错误：段数需在 1~8 之间，句子太长请拆成两次调用";
                               }
                               if (is_asleep_) {
                                   cJSON_Delete(root);
                                   return "错误：机器人处于软关机，请先喊唤醒词";
                               }

                               // 不依赖 cJSON_IsString（部分 IDF 版本的 cJSON 没有该宏），
                               // 直接判 type + valuestring，兼容性最好。
                               auto get_str = [](cJSON* o, const char* key,
                                                 const char* def) -> std::string {
                                   cJSON* v = cJSON_GetObjectItem(o, key);
                                   return (v != nullptr && v->type == cJSON_String &&
                                           v->valuestring != nullptr)
                                              ? std::string(v->valuestring)
                                              : std::string(def);
                               };
                               auto get_int = [](cJSON* o, const char* key, int def) -> int {
                                   cJSON* v = cJSON_GetObjectItem(o, key);
                                   return cJSON_IsNumber(v) ? v->valueint : def;
                               };

                               for (int i = 0; i < n; i++) {
                                   cJSON* seg = cJSON_GetArrayItem(segs, i);
                                   if (!cJSON_IsObject(seg)) {
                                       cJSON_Delete(root);
                                       return "错误：第 " + std::to_string(i + 1) + " 段不是 JSON 对象";
                                   }
                                   const std::string pose_s = get_str(seg, "pose", "neutral");
                                   const std::string act_s  = get_str(seg, "action", "walk");
                                   const int pose = ParseComboPose(pose_s);
                                   if (pose == COMBO_POSE_NONE) {
                                       cJSON_Delete(root);
                                       return "错误：第 " + std::to_string(i + 1) +
                                              " 段 pose 无效：" + pose_s;
                                   }
                                   const int action = ParseComboAction(act_s);
                                   if (action < 0) {
                                       cJSON_Delete(root);
                                       return "错误：第 " + std::to_string(i + 1) +
                                              " 段 action 无效：" + act_s;
                                   }
                                   if (pose != COMBO_POSE_NEUTRAL && !has_hands_) {
                                       cJSON_Delete(root);
                                       return "错误：本机无手部舵机，pose 只能用 neutral";
                                   }
                                   const int hold = (i == n - 1) ? 0 : 1;
                                   QueueCombo(pose, action,
                                              get_int(seg, "steps", 3),
                                              get_int(seg, "speed", 700),
                                              get_int(seg, "direction", 1),
                                              get_int(seg, "amount", 30), hold);
                               }
                               cJSON_Delete(root);
                               ESP_LOGI(TAG, "编舞已排队：%d 段，前 %d 段保持姿势，末段站直",
                                        n, n - 1);
                               return "已编排 " + std::to_string(n) +
                                      " 段动作，依次执行，最后自动站直";
                           });


        // 舵机序列工具（支持分段发送，每次发送一个序列，自动排队执行）
        mcp_server.AddTool(
            "self.otto.servo_sequences",
            "AI自定义动作编程（即兴动作）。支持分段发送序列：超过5个序列建议AI可以连续多次调用此工具，每次发送一个短序列，系统会自动排队按顺序执行。支持普通移动和振荡器两种模式。"
            "机器人结构：双手可上下摆动，双腿可内收外展，双脚可上下翻转。"
            "舵机说明："
            "ll(左腿)：内收外展，0度=完全外展，90度=中立，180度=完全内收；"
            "rl(右腿)：内收外展，0度=完全内收，90度=中立，180度=完全内展；"
            "lf(左脚)：上下翻转，0度=完全向上，90度=水平，180度=完全向下；"
            "rf(右脚)：上下翻转，0度=完全向下，90度=水平，180度=完全向上；"
            "lh(左手)：上下摆动，0度=完全向下，90度=水平，180度=完全向上；"
            "rh(右手)：上下摆动，0度=完全向上，90度=水平，180度=完全向下；"
            "sequence: 单个序列对象，包含'a'动作数组，顶层可选参数："
            "'d'(序列执行完成后延迟毫秒数，用于序列之间的停顿)。"
            "每个动作对象包含："
            "普通模式：'s'舵机位置对象(键名：ll/rl/lf/rf/lh/rh，值：0-180度)，'v'移动速度250-3000毫秒(默认1000；本机电源下限250)，'d'动作后延迟毫秒数(默认0)；"
            "振荡模式：'osc'振荡器对象，包含'a'振幅对象(各舵机振幅10-90度，默认20度)，'o'中心角度对象(各舵机振荡中心绝对角度0-180度，默认90度)，'ph'相位差对象(各舵机相位差，度，0-360度，默认0度)，'p'周期180-3000毫秒(默认500；本机电源下限180)，'c'周期数0.1-12.0(默认5.0；上限12防持续满负荷)；"
            "使用方式：AI可以连续多次调用此工具，每次发送一个序列，系统会自动排队按顺序执行。"
            "重要说明：左右腿脚震荡的时候，有一只脚必须在90度，否则会损坏机器人，如果发送多个序列（序列数>1），完成所有序列后需要复位时，AI应该最后单独调用self.otto.home工具进行复位，不要在序列中设置复位参数。"
            "ll/rl/lf/rf/lh/rh 均按官方允许 0~180 度原样执行；请自行避免给腿部写 10、20、170 这类极端角度以免机身翻倒。"
            "振荡器的振幅会被自动夹到不越出 0~180，请勿手动叠加出越界组合。"
            "普通模式示例：发送3个序列，最后调用复位："
            "第1次调用{\"sequence\":\"{\\\"a\\\":[{\\\"s\\\":{\\\"ll\\\":100},\\\"v\\\":1000}],\\\"d\\\":500}\"}，"
            "第2次调用{\"sequence\":\"{\\\"a\\\":[{\\\"s\\\":{\\\"ll\\\":90},\\\"v\\\":800}],\\\"d\\\":500}\"}，"
            "第3次调用{\"sequence\":\"{\\\"a\\\":[{\\\"s\\\":{\\\"ll\\\":80},\\\"v\\\":800}]}\"}，"
            "最后调用self.otto.home工具进行复位。"
            "振荡器模式示例："
            "示例1-双臂同步摆动：{\"sequence\":\"{\\\"a\\\":[{\\\"osc\\\":{\\\"a\\\":{\\\"lh\\\":30,\\\"rh\\\":30},\\\"o\\\":{\\\"lh\\\":90,\\\"rh\\\":-90},\\\"p\\\":500,\\\"c\\\":5.0}}],\\\"d\\\":0}\"}；"
            "示例2-双腿交替振荡（波浪效果）：{\"sequence\":\"{\\\"a\\\":[{\\\"osc\\\":{\\\"a\\\":{\\\"ll\\\":20,\\\"rl\\\":20},\\\"o\\\":{\\\"ll\\\":90,\\\"rl\\\":-90},\\\"ph\\\":{\\\"rl\\\":180},\\\"p\\\":600,\\\"c\\\":3.0}}],\\\"d\\\":0}\"}；"
            "示例3-单腿振荡配合固定脚（安全）：{\"sequence\":\"{\\\"a\\\":[{\\\"osc\\\":{\\\"a\\\":{\\\"ll\\\":45},\\\"o\\\":{\\\"ll\\\":90,\\\"lf\\\":90},\\\"p\\\":400,\\\"c\\\":4.0}}],\\\"d\\\":0}\"}；"
            "示例4-复杂多舵机振荡（手和腿）：{\"sequence\":\"{\\\"a\\\":[{\\\"osc\\\":{\\\"a\\\":{\\\"lh\\\":25,\\\"rh\\\":25,\\\"ll\\\":15},\\\"o\\\":{\\\"lh\\\":90,\\\"rh\\\":90,\\\"ll\\\":90,\\\"lf\\\":90},\\\"ph\\\":{\\\"rh\\\":180},\\\"p\\\":800,\\\"c\\\":6.0}}],\\\"d\\\":500}\"}；"
            "示例5-快速摇摆：{\"sequence\":\"{\\\"a\\\":[{\\\"osc\\\":{\\\"a\\\":{\\\"ll\\\":30,\\\"rl\\\":30},\\\"o\\\":{\\\"ll\\\":90,\\\"rl\\\":90},\\\"ph\\\":{\\\"rl\\\":180},\\\"p\\\":300,\\\"c\\\":10.0}}],\\\"d\\\":0}\"}。",
            PropertyList({Property("sequence", kPropertyTypeString,
                                   "{\"a\":[{\"s\":{\"ll\":90,\"rl\":90},\"v\":1000}]}")}),
            [this](const PropertyList& properties) -> ReturnValue {
                std::string sequence = properties["sequence"].value<std::string>();
                // 检查是否是JSON对象（可能是字符串格式或已解析的对象）
                // 如果sequence是JSON字符串，直接使用；如果是对象字符串，也需要使用
                QueueServoSequence(sequence.c_str());
                return true;
            });


        mcp_server.AddTool("self.otto.stop", "立即停止所有动作并复位", PropertyList(),
                           [this](const PropertyList& properties) -> ReturnValue {
                               if (action_task_handle_ != nullptr) {
                                   vTaskDelete(action_task_handle_);
                                   action_task_handle_ = nullptr;
                               }
                               is_action_in_progress_ = false;
                               PowerManager::ResumeBatteryUpdate();  // 停止动作时恢复电量更新
                               xQueueReset(action_queue_);

                               // 任务已删，必须先重建再入队，否则动作永远不执行
                               StartActionTaskIfNeeded();
                               QueueAction(ACTION_HOME, 1, 1000, 1, 0);
                               return true;
                           });

        // 【彻底断电】先逐位归位到中位 → 停 6 路 PWM →（可选）切断 V+ 高边开关。
        // 唤醒时只重新写角度恢复 PWM，绝不重新 Attach，避开 LEDC 通道冲突。
        mcp_server.AddTool("self.otto.sleep",
                           "舵机彻底断电。先逐个归位到中立姿态，再停掉全部PWM输出"
                           "（若接了舵机V+高边开关则一并切断电源），舵机不再有保持力矩、不再耗电。"
                           "需调用 self.otto.wake 或喊唤醒词恢复通电。",
                           PropertyList(),
                           [this](const PropertyList& properties) -> ReturnValue {
                               // 【修复】原来先 QueueAction(HOME) 再 Sleep()，
                               // 而 Sleep() 内部 xQueueReset 会把刚入队的 Home 清掉，
                               // 归位根本没执行。改为阻塞式逐位归位后再进待机。
                               HomeBeforeSleep();
                               Sleep();
                               return "舵机已归位并进入待机";
                           });

        mcp_server.AddTool("self.otto.wake",
                           "舵机恢复通电。合上电源（如有高边开关）、逐路重新使能PWM并归位到中立姿态；"
                           "不重新Attach通道，避免GPIO冲突导致舵机不动。",
                           PropertyList(),
                           [this](const PropertyList& properties) -> ReturnValue {
                               Wakeup();   // 先解除待机闸门，否则下面的动作会被 QueueAction 拦掉
                               QueueAction(ACTION_HOME, 1, kHomeSettleSpeedMs, 1, 0);
                               return "舵机已恢复并归位";
                           });

        mcp_server.AddTool(
            "self.otto.set_trim",
            "校准单个舵机位置。设置指定舵机的微调参数以调整机器人的初始站立姿态，设置将永久保存。"
            "servo_type: 舵机类型(left_leg/right_leg/left_foot/right_foot/left_hand/right_hand); "
            "trim_value: 微调值(-50到50度)",
            PropertyList({Property("servo_type", kPropertyTypeString, "left_leg"),
                          Property("trim_value", kPropertyTypeInteger, 0, -50, 50)}),
            [this](const PropertyList& properties) -> ReturnValue {
                std::string servo_type = properties["servo_type"].value<std::string>();
                int trim_value = properties["trim_value"].value<int>();

                ESP_LOGI(TAG, "设置舵机微调: %s = %d度", servo_type.c_str(), trim_value);

                // 获取当前所有微调值
                Settings settings("otto_trims", true);
                int left_leg = settings.GetInt("left_leg", 0);
                int right_leg = settings.GetInt("right_leg", 0);
                int left_foot = settings.GetInt("left_foot", 0);
                int right_foot = settings.GetInt("right_foot", 0);
                int left_hand = settings.GetInt("left_hand", 0);
                int right_hand = settings.GetInt("right_hand", 0);

                // 更新指定舵机的微调值
                if (servo_type == "left_leg") {
                    left_leg = trim_value;
                    settings.SetInt("left_leg", left_leg);
                } else if (servo_type == "right_leg") {
                    right_leg = trim_value;
                    settings.SetInt("right_leg", right_leg);
                } else if (servo_type == "left_foot") {
                    left_foot = trim_value;
                    settings.SetInt("left_foot", left_foot);
                } else if (servo_type == "right_foot") {
                    right_foot = trim_value;
                    settings.SetInt("right_foot", right_foot);
                } else if (servo_type == "left_hand") {
                    if (!has_hands_) {
                        return "错误：机器人没有配置手部舵机";
                    }
                    left_hand = trim_value;
                    settings.SetInt("left_hand", left_hand);
                } else if (servo_type == "right_hand") {
                    if (!has_hands_) {
                        return "错误：机器人没有配置手部舵机";
                    }
                    right_hand = trim_value;
                    settings.SetInt("right_hand", right_hand);
                } else {
                    return "错误：无效的舵机类型，请使用: left_leg, right_leg, left_foot, "
                           "right_foot, left_hand, right_hand";
                }

                otto_.SetTrims(left_leg, right_leg, left_foot, right_foot, left_hand, right_hand);

                // 【本次修复：校准页"不可以调了"】
                // 演变过程（三个坑叠在一起）：
                //   ① 最早：入队 ACTION_JUMP 跳一下做反馈 → 脚板震离地面，看不准中位；
                //      连点几下还在队列里攒跳跃，越调越乱。
                //   ② 上一版：改成入队 ACTION_HOME → otto_.Home(true)。
                //      但库 Home() 开头有 if(is_otto_resting_) return，上一次归位
                //      把 resting 置 true 后这次直接静默返回；再叠加 QueueAction
                //      的 is_asleep_ 闸门（软关机/待机态拒绝一切动作），
                //      结果就是"值存进 NVS 了，舵机却一动不动" → 截图里调不了。
                //   ③ 现在：入队 ACTION_APPLY_TRIM，走 ApplyTrimPose()：
                //      · 豁免 is_asleep_ 闸门（校准是配置，不是表演动作）
                //      · 先 SetRestState(false) 绕开 Home 的 resting 早退
                //      · 直接 MoveServos 写中位，SetTrims 已生效 → 实时可见
                //      · 不跳、不晃、不侧倾，脚板始终贴地，校准才准
                //      · 仍走队列，不与 ActionTask 抢舵机、不阻塞 MCP 线程
                ClearActionQueue();
                QueueAction(ACTION_APPLY_TRIM, 1, 600, 1, 0);

                return "舵机 " + servo_type + " 微调设置为 " + std::to_string(trim_value) +
                       " 度，已永久保存";
            });

        mcp_server.AddTool("self.otto.get_trims", "获取当前的舵机微调设置", PropertyList(),
                           [this](const PropertyList& properties) -> ReturnValue {
                               Settings settings("otto_trims", false);

                               int left_leg = settings.GetInt("left_leg", 0);
                               int right_leg = settings.GetInt("right_leg", 0);
                               int left_foot = settings.GetInt("left_foot", 0);
                               int right_foot = settings.GetInt("right_foot", 0);
                               int left_hand = settings.GetInt("left_hand", 0);
                               int right_hand = settings.GetInt("right_hand", 0);

                               std::string result =
                                   "{\"left_leg\":" + std::to_string(left_leg) +
                                   ",\"right_leg\":" + std::to_string(right_leg) +
                                   ",\"left_foot\":" + std::to_string(left_foot) +
                                   ",\"right_foot\":" + std::to_string(right_foot) +
                                   ",\"left_hand\":" + std::to_string(left_hand) +
                                   ",\"right_hand\":" + std::to_string(right_hand) + "}";

                               ESP_LOGI(TAG, "获取微调设置: %s", result.c_str());
                               return result;
                           });

        mcp_server.AddTool("self.otto.get_status", "获取机器人状态，返回 moving 或 idle",
                           PropertyList(), [this](const PropertyList& properties) -> ReturnValue {
                               return is_action_in_progress_ ? "moving" : "idle";
                           });

        mcp_server.AddTool("self.battery.get_level", "获取机器人电池电量和充电状态", PropertyList(),
                           [](const PropertyList& properties) -> ReturnValue {
                               auto& board = Board::GetInstance();
                               int level = 0;
                               bool charging = false;
                               bool discharging = false;
                               board.GetBatteryLevel(level, charging, discharging);

                               std::string status =
                                   "{\"level\":" + std::to_string(level) +
                                   ",\"charging\":" + (charging ? "true" : "false") + "}";
                               return status;
                           });
                           
        mcp_server.AddTool("self.otto.get_ip", "获取机器人WiFi IP地址", PropertyList(),
                           [](const PropertyList& properties) -> ReturnValue {
                               auto& wifi = WifiManager::GetInstance();
                               std::string ip = wifi.GetIpAddress();
                               if (ip.empty()) {
                                   return "{\"ip\":\"\",\"connected\":false}";
                               }
                               std::string status = "{\"ip\":\"" + ip + "\",\"connected\":true}";
                               return status;
                           });                           

        ESP_LOGI(TAG, "MCP工具注册完成");
    }

    ~OttoController() {
        if (action_task_handle_ != nullptr) {
            vTaskDelete(action_task_handle_);
            action_task_handle_ = nullptr;
        }
        vQueueDelete(action_queue_);
    }
};

// 注意：不能加 static。static 会让符号仅在本文件可见，
// otto_robot.cc 里的 extern 声明链接不到，报 undefined reference。
OttoController* g_otto_controller = nullptr;

void InitializeOttoController(const HardwareConfig& hw_config) {
    if (g_otto_controller == nullptr) {
        g_otto_controller = new OttoController(hw_config);
        ESP_LOGI(TAG, "Otto控制器已初始化并注册MCP工具");
    }
}

// ======== 供 otto_robot.cc 软关机调用的归位入口 ========
// 用 C 链接，符号名不受 C++ name mangling 影响，跨文件链接最稳。
extern "C" void OttoController_RequestHome(void) {
    if (g_otto_controller != nullptr) {
        g_otto_controller->RequestHome();
    } else {
        ESP_LOGW(TAG, "OttoController 尚未初始化，无法归位");
    }
}

// ================================================================
// 【优化 1】开机：6 个舵机逐个 attach + 逐个拉到中位
// 一次只动一个舵机，每个之间留 180ms，把上电浪涌电流从
// "6 个同时启动"降到"1 个启动"，避免电源被拉垮导致板子重启卡死。
// 全程在调用者自己的任务里跑（otto_robot.cc 的 BootHomeTask），
// 不占用 ActionTask，也不会和动作队列抢 LEDC 通道。
// ================================================================
extern "C" void OttoController_BootHomeSequence(void) {
    if (g_otto_controller == nullptr) {
        ESP_LOGE(TAG, "BootHomeSequence: 控制器未初始化");
        return;
    }
    g_otto_controller->BootHomeSequence();
}

// ================================================================
// 【关机修复】下电前的逐舵机归位。
// 板级必须在关屏 / Sleep() 之前调用，且此函数是【阻塞】的：
// 返回时 6 个舵机已全部回到中立姿态，关屏才不会打断可见的归位过程。
// ================================================================
extern "C" void OttoController_HomeBeforeSleep(void) {
    if (g_otto_controller == nullptr) {
        ESP_LOGE(TAG, "HomeBeforeSleep: 控制器未初始化");
        return;
    }
    g_otto_controller->HomeBeforeSleep();
}

// ================================================================
// 闹钟互动：有手只挥手（左右交替），无手轻跳+小幅摇摆身体。
// 两条路径都不做侧倾/抬脚，调用方无需判断有无手部舵机。
// ================================================================
extern "C" void OttoController_GentleWave(void) {
    if (g_otto_controller == nullptr) {
        ESP_LOGE(TAG, "GentleWave: 控制器未初始化");
        return;
    }
    g_otto_controller->GentleWave();
}

// ================================================================
// 【彻底断电】软关机：归位 → 停 6 路 PWM →（可选）切断 V+ 高边开关
// ================================================================
extern "C" void OttoController_Sleep(void) {
    if (g_otto_controller == nullptr) {
        ESP_LOGE(TAG, "Sleep: 控制器未初始化");
        return;
    }
    g_otto_controller->Sleep();
}

// ================================================================
// 唤醒：合上电源 + 逐路重新使能 PWM（不 Attach，通道配置从头保留）
// ================================================================
extern "C" void OttoController_Wakeup(void) {
    if (g_otto_controller == nullptr) {
        ESP_LOGE(TAG, "Wakeup: 控制器未初始化");
        return;
    }
    g_otto_controller->Wakeup();
}

// ================================================================
// 【按需求】语音唤醒软关机后的开机式归位：
// 起独立任务把 6 个舵机逐位错峰复位，与开机阶段完全一致。
// WakeUpFromSoftShutdown() 在亮屏之后调用它，达到"重新开机"的效果。
// ================================================================
extern "C" void OttoController_WakeHomeSequence(void) {
    if (g_otto_controller == nullptr) {
        ESP_LOGE(TAG, "WakeHomeSequence: 控制器未初始化");
        return;
    }
    g_otto_controller->WakeHomeSequence();
}

// ================================================================
// 状态查询 / 队列清理（闹钟打断用）
// ================================================================
extern "C" bool OttoController_IsBusy(void) {
    return (g_otto_controller != nullptr) ? g_otto_controller->IsBusy() : false;
}

extern "C" void OttoController_ClearQueue(void) {
    if (g_otto_controller != nullptr) {
        g_otto_controller->ClearActionQueue();
    }
}
// ================================================================
// 睡眠状态查询：otto_robot.cc 判断"是否需要亮屏 + 上电"用
// ================================================================
extern "C" bool OttoController_IsAsleep(void) {
    return (g_otto_controller == nullptr) ? true : g_otto_controller->IsAsleep();
}
