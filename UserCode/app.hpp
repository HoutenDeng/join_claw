#ifndef JOIN_CLAW_USERCODE_APP_H_
#define JOIN_CLAW_USERCODE_APP_H_

#include "can_driver_types.hpp"
#include "eth/eth.hpp"
#include "fdcan.h"
#include "gpio_driver.hpp"
#include "cmsis_os2.h"
#include "main.h"
#include "stm32h723xx.h"
#include "tim.h"
#include "can_driver.hpp"
#include <cstdint>
#include <limits>
#include <cstring>
#include "static_object.hpp"
#include "gpmd.hpp"
#include "motor_vel_controller.hpp"
#include "motor_trajectory.hpp"
#include "watchdog.hpp"
#include <cmath>
#include "driverboard.hpp"

namespace join_claw
{

inline constexpr uint16_t kGpmdId    = 6;
inline constexpr uint8_t  kGateMask1 = 1U << 0U; // 用来夹块
inline constexpr uint8_t  kGateMask2 = 1U << 1U; // 用来和br交接
inline constexpr float kClawTarget = 1080.0f;

// GPMD 的 q 轴电流，单位 A。确认闭合方向及静止持续电流上限后再填写。
// 电流为 0 时保留原位置保持。上限仅约束软件指令，电调仍需独立保护。
inline constexpr float kClawHoldCurrentA    = 0.0f; // 带符号的保持电流
inline constexpr float kClawHoldMaxCurrentA = 0.0f; // 允许的持续电流绝对值
static_assert(kClawHoldMaxCurrentA >= 0.0f &&
              kClawHoldMaxCurrentA <= std::numeric_limits<float>::max() &&
              kClawHoldCurrentA >= -kClawHoldMaxCurrentA &&
              kClawHoldCurrentA <= kClawHoldMaxCurrentA,
              "Claw hold current exceeds the configured continuous current limit");

inline constexpr float    kClawHoldPreloadDeg = 30.0f; // 原位置保持目标，也用作电流保持的补偿行程边界
inline constexpr float    kClawStallErrDeg    = 5.0f; // 距目标还差这么多且不动，认为夹到方块
inline constexpr float    kClawStallRpm       = 2.0f; // 低于此速度认为电机静止
inline constexpr uint32_t kClawStillMs        = 150;  // 连续静止多久判定堵转
inline constexpr uint32_t kClawTimeoutMs      = 1000; // 夹紧超时兜底

void AppDeviceInit();

enum class ClawState
{
    kGet,
    kRelease,
};

void PneumaticInit();

void WaitAllConnected();

void update_1kHz();

void PollPneumatic1kHz();

void app_device_enableControl();

inline void Check(bool success)
{
    if (!success)
    {
        Error_Handler();
    }
}

void ResetClaw();
} // namespace join_claw

#endif // JOIN_CLAW_USERCODE_APP_H_
