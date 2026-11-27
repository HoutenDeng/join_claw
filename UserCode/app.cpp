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
#include "gpmd_esc.hpp"
#include <cstring>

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
    bsp::can::Can canBus{ hfdcan1 };
    bsp::can::IdFilter filter{};
    volatile uint32_t g_seq = 0;
    uint8_t g_raw[gpmd::kResponseBytes];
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

    static void onEscFrame(const bsp::can::FrameView& frame)
    {
        if (frame.data.size() < gpmd::kResponseBytes) return;
        g_seq = g_seq+1;
        memcpy(g_raw, frame.data.data(), gpmd::kResponseBytes);
        __DMB();
        g_seq = g_seq + 1;
    }

    bool takeFeedback(gpmd::Feedback& out)               // 任务里调
    {
        const uint32_t s0 = g_seq;
        if (s0 == 0U || (s0 & 1U) != 0U) return false;
        uint8_t tmp[gpmd::kResponseBytes];
        memcpy(tmp, g_raw, sizeof tmp);
        __DMB();
        if (s0 != g_seq) return false;
        return gpmd::parse_feedback({tmp, sizeof tmp}, out);
    }

    bool sendEscPosition(float deg)
    {
        uint8_t payload[gpmd::kRequestBytes];
        gpmd::build_position_request(payload, deg);

        bsp::can::FrameView frame{};
        frame.header.id              = kEscId;
        frame.header.id_type         = bsp::can::IdType::Standard;
        frame.header.format          = bsp::can::FrameFormat::Fd;
        frame.header.type            = bsp::can::FrameType::Data;
        frame.header.bit_rate_switch = true;
        frame.data                   = std::span<const uint8_t>(payload, gpmd::kRequestBytes);
        return canBus.send(frame) != bsp::can::SendResult::NotStarted;
    }

    bool sendEscStop()
    {
        uint8_t payload[gpmd::kRequestBytes];
        gpmd::build_stop_request(payload);        // 模式填 1，其余清零

        bsp::can::FrameView frame{};
        frame.header.id              = kEscId;
        frame.header.id_type         = bsp::can::IdType::Standard;
        frame.header.format          = bsp::can::FrameFormat::Fd;
        frame.header.type            = bsp::can::FrameType::Data;
        frame.header.bit_rate_switch = true;
        frame.data                   = std::span<const uint8_t>(payload, gpmd::kRequestBytes);

        return canBus.send(frame) != bsp::can::SendResult::NotStarted;
    }

    void CanInit()
    {
        filter.index   = 0;                              // element 下标，0~3 任选
        filter.id_type = bsp::can::IdType::Standard;
        filter.mode    = bsp::can::FilterMode::Mask;
        filter.action  = bsp::can::FilterAction::Fifo0;
        filter.id1     = kEscId;                         // 电调 config_id，默认 0
        filter.id2     = 0x7FFU;                         // 掩码：11 位全比较
        Check(canBus.configure_filter(filter) == bsp::can::Status::Ok);
            // 2) 未命中的帧一律拒收（否则可能什么都收）
        Check(canBus.configure_filter(bsp::can::GlobalFilter{}) == bsp::can::Status::Ok);
        Check(canBus.register_callback(onEscFrame) == bsp::can::Status::Ok);
        Check(canBus.start() == bsp::can::Status::Ok);
    }
    } // namespace JoinClaw



extern "C" void Init(void* argument)
{
    /* 初始化代码 */
    JoinClaw::initPhotogate();
    JoinClaw::CanInit();
    JoinClaw::sendEscStop();
    static const osThreadAttr_t clawTaskAttr = {
    .name       = "claw",
    .stack_size = 2048,                      // 2 KB，够状态机 + 组帧
    .priority   = (osPriority_t)osPriorityAboveNormal,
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
