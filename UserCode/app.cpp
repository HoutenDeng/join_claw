#include "eth/eth.hpp"
#include "gpio_driver.hpp"
#include "cmsis_os2.h"
#include "main.h"
#include "stm32h723xx.h"
#include "tim.h"
#include "claw.hpp"

static void Check(bool success) //检查函数
{
    if (!success)
    {
    Error_Handler();
    }
}
namespace JoinClaw
{
    namespace
    {
    bsp::gpio::GpioPinInput photogate{
        GPIOB, KEY0_Pin
    };
    volatile int photogateCount = 0;
    volatile int lastPhotogateCount = 0;
    } // namespace

    /*函数的两个参数用不到，所以不需要写变量名*/
    void setPhotogateCount(const bsp::gpio::GpioPinInput* ,uint32_t )
    {
        notifyClawTrigger();
    }

    void initPhotogate()
    {
        bsp::gpio::RegisterExtiCallback(&photogate,setPhotogateCount);
    }

    } // namespace JoinClaw

extern "C" void Init(void* argument)
{
    /* 初始化代码 */
    JoinClaw::initPhotogate();
    Check(HAL_TIM_RegisterCallback(&htim5, HAL_TIM_PERIOD_ELAPSED_CB_ID, TIM5_Callback) ==
          HAL_OK);
    Check(HAL_TIM_Base_Start_IT(&htim5) == HAL_OK);

    static const osThreadAttr_t clawTaskAttr = {
    .name       = "claw",
    .stack_size = 2048,                      // 2 KB，够状态机 + 组帧
    .priority   = (osPriority_t)osPriorityRealtime;
    };
    JoinClaw::clawTaskHAndle = osThreadNew(ClawTask, nullptr, &clawTaskAttr);
    Check(JoinClaw::clawTaskHandle != nullptr);
    
    /* 初始化完成后退出线程 */
    ETH_Init();
    osThreadExit();
}

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    bsp::gpio::DispatchExtiInterrupt(GPIO_Pin);
}
