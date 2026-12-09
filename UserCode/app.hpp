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
void AppDeviceInit();

enum class ClawState
{
    kReady,
    kGet,
    kRelease,
};

void PneumaticInit();

void WaitAllConnected();

void app_device_enableControl();

void update_1kHz();

void PollPneumatic1kHz();
} // namespace join_claw