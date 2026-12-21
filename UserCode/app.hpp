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

inline constexpr uint16_t kGpmdId    = 7;
inline constexpr uint8_t  kGateMask1 = 1U << 7U; // 光电门 8 上升沿闭合
inline constexpr float kClawTarget = 680.0f;

inline constexpr float    kClawHoldPreloadDeg = 30.0f; // 夹紧时额外预压，不超过闭合目标
inline constexpr float    kClawStallErrDeg    = 5.0f; // 距目标还差这么多且不动，认为夹到方块
inline constexpr float    kClawStallRpm       = 2.0f; // 低于此速度认为电机静止
inline constexpr uint32_t kClawStillMs        = 150;  // 连续静止多久判定堵转
inline constexpr uint32_t kClawTimeoutMs      = 1000; // 夹紧超时兜底

// 夹取时序，单位为毫秒（1000 ms = 1 秒）。
inline constexpr uint32_t kAutoReleaseMs = 3500U; // 从开始闭合计时，满 5 秒开始张开。
inline constexpr uint32_t kCloseBlockMs  = 1000U; // 从开始张开计时，1 秒内忽略闭合触发。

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