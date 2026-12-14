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

inline constexpr uint16_t kGpmdId    = 6;
inline constexpr uint8_t  kGateMask1 = 1U << 0U; // 用来夹块
inline constexpr uint8_t  kGateMask2 = 1U << 1U; // 用来和br交接
inline constexpr float kClawTarget = 680.0f;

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