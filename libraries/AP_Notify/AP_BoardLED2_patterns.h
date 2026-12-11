/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.


   AP_BoardLED2 双灯灯语 -- 纯逻辑层

   本文件不包含任何 ArduPilot/HAL 头文件，可以被主机 g++ 直接编译和测试。
   AP_BoardLED2.cpp 只负责把 AP_Notify::flags 填进 Inputs，再把输出的
   red/blue 写到两个 GPIO 上。

   硬件约定：red = LED_A（本板 PE4，GPIO 90）、blue = LED_B（本板 PE5，
   GPIO 91），高电平点亮（HAL_GPIO_LED_ON = 1）。

   8 个状态，从上到下先命中先显示：
     1 INIT          初始化/传感器校准      红蓝交替慢闪（1Hz，红蓝互补）
     2 LOW_BATTERY   低电量                红灯双闪（每 1.92s 两个 120ms 脉冲）
     3 FAILSAFE      故障保护/返航/降落    红灯常亮
     4 ARMED_GPS     已解锁且 GPS 可用     蓝灯常亮
     5 ARMED_NO_GPS  已解锁但无 GPS/姿态   蓝灯双闪（同 LOW_BATTERY 的时序，蓝色）
     6 PREARM_FAIL   硬件错误/禁止起飞     红灯 4Hz 快闪
     7 READY_TO_ARM  未解锁但 GPS 已锁定   蓝灯慢闪 1Hz
     8 WAIT_GPS      其余（等 GPS）        红灯慢闪 1Hz

   时序以 tick 为单位，tick = 60ms（16.67Hz）：
     slow   周期 16 tick（0.96s），前 8 tick 亮
     fast   周期  4 tick（0.24s），前 2 tick 亮
     double 周期 32 tick（1.92s），第 0~1 与 4~5 tick 亮
     交替   red = (tick & 8) != 0，blue = !red
 */
#pragma once

#include <stdint.h>

namespace BoardLEDPatterns {

// LED 刷新节拍（毫秒）。用 millis() / TICK_MS 得到 32 位 tick，
// 天然避免原厂 8 位计数器 (_counter/counter2) 的回绕问题。
static constexpr uint32_t TICK_MS = 60;

// 三种基础节奏的周期（tick），测试里直接引用
static constexpr uint32_t SLOW_PERIOD   = 16;
static constexpr uint32_t FAST_PERIOD   = 4;
static constexpr uint32_t DOUBLE_PERIOD = 32;
static constexpr uint32_t ALT_PERIOD    = 16;

// 单个基础节奏的取值为 true 表示"亮"
static inline bool slow_pattern(uint32_t tick)
{
    return (tick % SLOW_PERIOD) < (SLOW_PERIOD / 2);
}

static inline bool fast_pattern(uint32_t tick)
{
    return (tick % FAST_PERIOD) < (FAST_PERIOD / 2);
}

static inline bool double_pattern(uint32_t tick)
{
    const uint32_t t = tick % DOUBLE_PERIOD;
    return (t < 2) || (t >= 4 && t < 6);
}

// 状态优先级：枚举顺序即优先级顺序（先命中先显示）
enum class State : uint8_t {
    INIT = 0,           // 初始化/传感器校准
    LOW_BATTERY,        // 低电量
    FAILSAFE,           // 故障保护/返航/降落
    ARMED_GPS,          // 已解锁 + GPS 可用
    ARMED_NO_GPS,       // 已解锁 + 无 GPS / 姿态模式
    PREARM_FAIL,        // 硬件错误/校准失败/禁止起飞
    READY_TO_ARM,       // 未解锁但 GPS 已锁定、可解锁
    WAIT_GPS,           // 其余情况（等 GPS 锁定）
};

// 状态判定所需的全部输入（由 AP_BoardLED2.cpp 从 AP_Notify::flags 填充）
struct Inputs {
    // INIT
    bool initialising;
    bool gyro_calibrated;
    bool compass_cal_running;
    bool temp_cal_running;
    bool save_trim;
    bool esc_calibration;

    // 故障保护
    bool failsafe_battery;
    bool failsafe_radio;
    bool failsafe_gcs;
    bool failsafe_ekf;

    // 解锁 / pre-arm / GPS
    bool armed;
    bool ekf_bad;
    bool pre_arm_check;
    bool pre_arm_gps_check;
    uint8_t gps_status;     // 0/1 无定位, 2 2D, 3 3D, 4 DGPS, 5 RTK
    uint8_t flight_mode;    // 当前飞行模式号（Copter 模式号）
};

// 飞行模式分组：姿态模式（不依赖 GPS 导航的位置解算）
static constexpr uint8_t ATTITUDE_MODES[] = {
    0,      // STABILIZE
    1,      // ACRO
    2,      // ALT_HOLD
    13,     // SPORT
    14,     // FLIP
    15,     // AUTOTUNE
    20,     // GUIDED_NOGPS
    25,     // SYSTEMID
};

// 需要红灯常亮的"返航/降落"类模式
static constexpr uint8_t FAILSAFE_MODES[] = {
    6,      // RTL
    9,      // LAND
    21,     // SMART_RTL
    27,     // AUTO_RTL
};

template <typename T, unsigned N>
static inline bool in_set(const T (&set)[N], T value)
{
    for (unsigned i = 0; i < N; i++) {
        if (set[i] == value) {
            return true;
        }
    }
    return false;
}

// 姿态模式（STABILIZE/ACRO/ALT_HOLD/SPORT/FLIP/AUTOTUNE/GUIDED_NOGPS/SYSTEMID）
static inline bool is_attitude_mode(uint8_t mode)
{
    return in_set<uint8_t>(ATTITUDE_MODES, mode);
}

// 返航/降落类模式（RTL/LAND/SMART_RTL/AUTO_RTL）
static inline bool is_failsafe_mode(uint8_t mode)
{
    return in_set<uint8_t>(FAILSAFE_MODES, mode);
}

// 按优先级选状态（先命中先显示）
static inline State select(const Inputs &in)
{
    // 1) INIT：初始化 / 陀螺罗盘温控校准 / 保存配平 / 电调校准
    if (in.initialising ||
        !in.gyro_calibrated ||
        in.compass_cal_running ||
        in.temp_cal_running ||
        in.save_trim ||
        in.esc_calibration) {
        return State::INIT;
    }

    // 2) LOW_BATTERY：低电量（最高业务优先级，解锁前后都提示）
    if (in.failsafe_battery) {
        return State::LOW_BATTERY;
    }

    // 3) FAILSAFE：失控保护 / 地面站失联 / EKF 失效 / 返航降落模式
    if (in.failsafe_radio ||
        in.failsafe_gcs ||
        in.failsafe_ekf ||
        is_failsafe_mode(in.flight_mode)) {
        return State::FAILSAFE;
    }

    // 4) 5) 已解锁：GPS 可用且非姿态模式 -> 蓝常亮，否则蓝双闪
    if (in.armed) {
        if (in.gps_status >= 3 && !is_attitude_mode(in.flight_mode)) {
            return State::ARMED_GPS;
        }
        return State::ARMED_NO_GPS;
    }

    // 6) PREARM_FAIL：EKF 异常，或 pre-arm 未过（且 GPS 检查本身是通过的）
    if (in.ekf_bad || (!in.pre_arm_check && in.pre_arm_gps_check)) {
        return State::PREARM_FAIL;
    }

    // 7) READY_TO_ARM：未解锁、pre-arm 全过、GPS 已锁定
    if (in.pre_arm_check && in.gps_status >= 3) {
        return State::READY_TO_ARM;
    }

    // 8) WAIT_GPS：其余（等 GPS 锁定 / pre-arm 未就绪）
    return State::WAIT_GPS;
}

// 状态 -> 两个灯的亮灭（tick 从 0 开始，可任意大）
static inline void leds(State state, uint32_t tick, bool &red, bool &blue)
{
    red = false;
    blue = false;

    switch (state) {
    case State::INIT: {
        // 红蓝交替慢闪 1Hz（周期 16 tick）：tick 0~7 蓝、8~15 红，两灯互补
        const bool phase = (tick & (ALT_PERIOD / 2)) != 0;
        red = phase;
        blue = !phase;
        break;
    }

    case State::LOW_BATTERY:
        // 红灯双闪：周期 32 tick（1.92s），第 0~1 与 4~5 tick（120ms）亮
        red = double_pattern(tick);
        break;

    case State::FAILSAFE:
        // 红灯常亮
        red = true;
        break;

    case State::ARMED_GPS:
        // 蓝灯常亮
        blue = true;
        break;

    case State::ARMED_NO_GPS:
        // 蓝灯双闪：周期 32 tick（1.92s），第 0~1 与 4~5 tick 亮
        blue = double_pattern(tick);
        break;

    case State::PREARM_FAIL:
        // 红灯快闪 4Hz
        red = fast_pattern(tick);
        break;

    case State::READY_TO_ARM:
        // 蓝灯慢闪 1Hz
        blue = slow_pattern(tick);
        break;

    case State::WAIT_GPS:
    default:
        // 红灯慢闪 1Hz
        red = slow_pattern(tick);
        break;
    }
}

// 便于日志/测试打印
static inline const char *name(State state)
{
    switch (state) {
    case State::INIT:          return "INIT";
    case State::LOW_BATTERY:   return "LOW_BATTERY";
    case State::FAILSAFE:      return "FAILSAFE";
    case State::ARMED_GPS:     return "ARMED_GPS";
    case State::ARMED_NO_GPS:  return "ARMED_NO_GPS";
    case State::PREARM_FAIL:   return "PREARM_FAIL";
    case State::READY_TO_ARM:  return "READY_TO_ARM";
    case State::WAIT_GPS:      return "WAIT_GPS";
    }
    return "UNKNOWN";
}

}  // namespace BoardLEDPatterns
