#include "eth/eth.hpp"
#include "gpio_driver.hpp"
#include "cmsis_os2.h"

extern "C" void Init(void* argument)
{
    /* 初始化代码 */

    /* 初始化完成后退出线程 */
    ETH_Init();
    osThreadExit();
}

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    bsp::gpio::DispatchExtiInterrupt(GPIO_Pin);
}
