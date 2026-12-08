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

using GPMDMotor          = motors::GPMD;
using MotorVelController = controllers::MotorVelController;
using MotorTrajectory    = trajectory::MotorTrajectory<1>;

volatile float     motor_ref_deg   = 100.0f;
volatile float     motor_angle_deg = 0.0f;
volatile float     start_deg       = 0.0f;
constexpr uint16_t GPMDId          = 187;

static void Check(bool success) // 检查函数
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
inline constexpr std::uint8_t            kGateMask     = 1U << 0U; // 光电门在气动板第 1 路输入
inline constexpr uint8_t                 kCylinderMask = 1U << 1U; // 气缸在第2路输出
inline constexpr uint8_t                 kGateMask2    = 1U << 2U;
inline int                               kGateFlag     = 0;
bsp::can::Can                            canBus{ hfdcan1 };
memory::StaticObject<GPMDMotor>          motor;
memory::StaticObject<MotorVelController> motor_controller;
memory::StaticObject<MotorTrajectory>    motor_trajectory;
bsp::can::Can                            pneumaticBus{ hfdcan2 };   // 新增
DriverBoard                              pneumatic{ pneumaticBus }; // 新增，默认 Immediate 模式

} // namespace

void AppDeviceInit()
{
    INIT_OBJECT(motor, { .can = canBus, .id = GPMDId });

    INIT_OBJECT(motor_controller,
                motor,
                {
                        .ctrl_mode          = controllers::ControlMode::InternalVel,
                        .internal_set_ratio = 1,
                });

    INIT_OBJECT(motor_trajectory,
                &*motor_controller,
                {
                        .max_spd  = 90.0f,  // deg/s
                        .max_acc  = 180.0f, // deg/s²
                        .max_jerk = 720.0f, // deg/s³
                },
                {
                        .Kp             = 4.0f,
                        .Kd             = 0.0f,
                        .abs_output_max = 30.0f, // 位置补偿速度上限（deg/s）
                });

    // 初始化0号CAN_Filter，掩码模式配置接收哪些ID的报文
    Check(GPMDMotor::CAN_FilterInit(canBus, 0, GPMDId) == bsp::can::Status::Ok);

    // 配置对未命中的报文的处理方式（通过配置GlobalFilter来丢弃）
    Check(canBus.configure_filter(bsp::can::GlobalFilter{}) == bsp::can::Status::Ok);
    // TDC，即发送延时补偿。CAN控制器发数据时也需要从RX引脚回读总线电平看是否发送成功，这个

    Check(canBus.configure_tx_delay_compensation(
                  { .enabled = true, .offset_mtq = 12, .filter_mtq = 0 }) == bsp::can::Status::Ok);
    // 由于驱动库逻辑是在构造电机时就直接注册对应的回调函数，而start函数会把对应的总线回调注
    //  册到HAL中，所以我们必须在构造电机之后再启动总线，否则会出现回调函数未注册的情况。
    Check(canBus.start() == bsp::can::Status::Ok);
}

void PneumaticInit()
{
    // hfdcan2 已由 MX_FDCAN2_Init() 按 1M/5M FD+BRS 配好。
    // start() 负责配过滤器/TDC、注册接收回调、启动总线；必须在任务上下文调用。
    Check(pneumatic.start());
}

void WaitAllConnected()
{
    while (!motor->isConnected())
    {
        motor->setReady();
        osDelay(1);
    }
}

void app_device_enableControl()
{
    start_deg     = motor->getAngle();
    motor_ref_deg = start_deg;
}

void update_1kHz()
{
    static int cnt = 0;
    cnt++;
    motor_angle_deg = motor->getAngle();
    if (std::abs(motor_angle_deg - motor_ref_deg) < 2)
    {
        pneumatic.setOutputOnImmediately(kCylinderMask);
    }
    if (cnt >= 50)
    {
        motor->setInternalPosition(motor_ref_deg, 0.0f);
        cnt = 0;
    }
}

void PollPneumatic1kHz()
{
    static std::uint8_t last = 0U;
    const std::uint8_t  now  = pneumatic.getInputs();

    // 光电门接在第 1 路输入：输入被拉低（遮挡）= 触发
    if ((now & kGateMask) != 0U && (last & kGateMask) == 0U && kGateFlag == 0)
    {
        motor_ref_deg = start_deg + 620.0f;
        kGateFlag     = 1;
    }
    if ((now & kGateMask2) != 0U && (last & kGateMask2) == 0U && kGateFlag)
    {
        motor_ref_deg = start_deg;
    }
    last = now;
}

} // namespace JoinClaw

extern "C" void TIM_Callback_1kHz(TIM_HandleTypeDef* htim)
{
    if (htim != &htim5)
        return;
    // 驱动库的看门狗服务， 每次更新时把snack喂狗， 每次收到电机反馈时补满snack，
    // 如果snack被吃完了说明电机掉线了， 可以用来检测电机在线状态。
    service::Watchdog::EatAll();
    JoinClaw::update_1kHz();
    JoinClaw::PollPneumatic1kHz();
}

extern "C" void Init(void* argument)
{
    /* 初始化代码 */
    JoinClaw::PneumaticInit();
    JoinClaw::AppDeviceInit();
    JoinClaw::WaitAllConnected();
    Check(HAL_TIM_RegisterCallback(&htim5, HAL_TIM_PERIOD_ELAPSED_CB_ID, TIM_Callback_1kHz) ==
          HAL_OK);
    JoinClaw::app_device_enableControl();
    Check(HAL_TIM_Base_Start_IT(&htim5) == HAL_OK);
    /* 初始化完成后退出线程 */
    ETH_Init();
    osThreadExit();
}

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    bsp::gpio::DispatchExtiInterrupt(GPIO_Pin);
}
