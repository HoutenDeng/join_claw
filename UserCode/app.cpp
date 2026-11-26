#include "can_driver_types.hpp"
#include "eth/eth.hpp"
#include "fdcan.h"
#include "gpio_driver.hpp"
#include "cmsis_os2.h"
#include "main.h"
#include "stm32h723xx.h"
#include "tim.h"
#include "claw.hpp"
#include "can_driver.hpp"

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
    static bsp::can::Can canBus{hfdcan1};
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

    static void onEscFrame(const bsp::can::FrameView& frame) { /* ISR 里只拷数据 */ };
    } // namespace JoinClaw

extern "C" void Init(void* argument)
{
    /* 初始化代码 */
    JoinClaw::initPhotogate();
    Check(JoinClaw::canBus.register_callback(JoinClaw::onEscFrame) == bsp::can::Status::Ok);
    Check(JoinClaw::canBus.start() == bsp::can::Status::Ok);

    static const osThreadAttr_t clawTaskAttr = {
    .name       = "claw",
    .stack_size = 2048,                      // 2 KB，够状态机 + 组帧
    .priority   = (osPriority_t)osPriorityRealtime,
    };
    JoinClaw::clawTaskHandle = osThreadNew(ClawTask, nullptr, &clawTaskAttr);
    Check(JoinClaw::clawTaskHandle != nullptr);
    
    /* 初始化完成后退出线程 */
    ETH_Init();
    osThreadExit();
}

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    bsp::gpio::DispatchExtiInterrupt(GPIO_Pin);
}
