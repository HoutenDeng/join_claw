#include "app.hpp"
#include "cmsis_os2.h"

using GPMDMotor          = motors::GPMD;
using MotorVelController = controllers::MotorVelController;
using MotorTrajectory    = trajectory::MotorTrajectory<1>;

namespace join_claw
{
namespace
{
volatile float motor_ref_deg   = 100.0f;
volatile float motor_angle_deg = 0.0f;
volatile float motor_start_deg = 0.0f;

bsp::can::Can                            can_bus{ hfdcan1 };
memory::StaticObject<GPMDMotor>          motor;
memory::StaticObject<MotorVelController> motor_controller;
memory::StaticObject<MotorTrajectory>    motor_trajectory;
bsp::can::Can                            pneumatic_bus{ hfdcan2 };   // 新增
DriverBoard                              pneumatic{ pneumatic_bus }; // 新增，默认 Immediate 模式
ClawState                                claw_state = ClawState::kRelease;

} // namespace

void AppDeviceInit()
{
    INIT_OBJECT(motor, { .can = can_bus, .id = kGpmdId });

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
    Check(GPMDMotor::CAN_FilterInit(can_bus, 0, kGpmdId) == bsp::can::Status::Ok);

    // 配置对未命中的报文的处理方式（通过配置GlobalFilter来丢弃）
    Check(can_bus.configure_filter(bsp::can::GlobalFilter{}) == bsp::can::Status::Ok);
    // TDC，即发送延时补偿。CAN控制器发数据时也需要从RX引脚回读总线电平看是否发送成功，这个回路存在延迟，
    // 需要利用TDC来延后采样时间防止判定为错帧

    Check(can_bus.configure_tx_delay_compensation(
                  { .enabled = true, .offset_mtq = 12, .filter_mtq = 0 }) == bsp::can::Status::Ok);
    // 由于驱动库逻辑是在构造电机时就直接注册对应的回调函数，而start函数会把对应的总线回调注
    //  册到HAL中，所以我们必须在构造电机之后再启动总线，否则会出现回调函数未注册的情况。
    Check(can_bus.start() == bsp::can::Status::Ok);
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
    Check(motor_trajectory->enable());
    Check(motor_trajectory->setTarget(motor_ref_deg));
}

void update_1kHz()
{
    static unsigned tick = 0;
    ++tick;
    if (tick % 2 == 1)
    {
        motor_trajectory->errorUpdate(); // 奇数拍： 500 Hz
    }
    if (tick == 10)
    {
        motor_trajectory->profileUpdate(0.010f); // 第 10 拍： 100 Hz， 步长 10ms
        tick = 0;
    }
    motor_trajectory->controllerUpdate(); // 每拍： 1 kHz
    motor_angle_deg = motor->getAngle();
}

/**
 * @brief 检测光电门触发，改变电机目标位置。用上升沿检测光电门触发。
 *
 */
void PollPneumatic1kHz()
{
    static uint8_t last = 0U;
    const uint8_t  now  = pneumatic.getInputs();

    // 夹爪光电门触发
    if ((now & kGateMask1) != 0U && (last & kGateMask1) == 0U)
    {
        switch (claw_state)
        {
        case ClawState::kGet:
        {
            break;
        }
        case ClawState::kRelease:
        {
            motor_ref_deg = motor_start_deg + kClawTarget;
            motor_trajectory->setTarget(motor_ref_deg, trajectory::LinkMode::PreviousCurve);
            claw_state = ClawState::kGet;
            break;
        }
        default:
        {
            claw_state = ClawState::kRelease;
            break;
        }
        }
    }

    // 交接光电门触发
    if ((now & kGateMask2) != 0U && (last & kGateMask2) == 0U)
    {
        switch (claw_state)
        {
        case ClawState::kGet:
        {
            motor_ref_deg = motor_start_deg;
            motor_trajectory->setTarget(motor_ref_deg, trajectory::LinkMode::PreviousCurve);
            claw_state = ClawState::kRelease;
            break;
        }
        case ClawState::kRelease:
        {
            break;
        }
        default:
        {
            claw_state = ClawState::kRelease;
            break;
        }
        }
    }
    last = now;
}

void ResetClaw()
{
    constexpr float    kStepDeg     = 350.0f; // 单步幅度：用它限速
    constexpr uint32_t kSampleMs    = 60;    // 采样周期
    constexpr float    kStillEpsDeg = 0.5f;  // 变化小于此值视为“没动”
    constexpr uint32_t kStallMs     = 240;   // 连续多久没动算堵转

    float    last  = motor->getAngle();
    uint32_t still = 0;

    for (;;)
    {
        motor_angle_deg = motor->getAngle();
        motor_ref_deg   = motor_angle_deg - kStepDeg;
        motor->setInternalPosition(motor_ref_deg, 0.0f);

        osDelay(kSampleMs);

        const float now = motor->getAngle();
        still           = (std::abs(now - last) < kStillEpsDeg) ? still + kSampleMs : 0;
        last            = now;

        if (still >= kStallMs) // 顶到限位
            break;
    }

    motor_start_deg = motor->getAngle();
    motor_ref_deg   = motor_start_deg;
    motor->setInternalPosition(motor_ref_deg, 0.0f);
}

} // namespace join_claw

extern "C" void TIM_Callback_1kHz(TIM_HandleTypeDef* htim)
{
    if (htim != &htim5)
        return;
    // 驱动库的看门狗服务， 每次更新时把snack喂狗， 每次收到电机反馈时补满snack，
    // 如果snack被吃完了说明电机掉线了， 可以用来检测电机在线状态。
    service::Watchdog::EatAll();
    join_claw::update_1kHz();
    join_claw::PollPneumatic1kHz();
}

extern "C" void Init(void* argument)
{
    /* 初始化代码 */
    join_claw::PneumaticInit();
    join_claw::AppDeviceInit();
    join_claw::WaitAllConnected();
    join_claw::ResetClaw();
    join_claw::Check(HAL_TIM_RegisterCallback(&htim5,
                                              HAL_TIM_PERIOD_ELAPSED_CB_ID,
                                              TIM_Callback_1kHz) == HAL_OK);
    join_claw::Check(HAL_TIM_RegisterCallback(&htim5,
                                              HAL_TIM_PERIOD_ELAPSED_CB_ID,
                                              TIM_Callback_1kHz) == HAL_OK);
    join_claw::app_device_enableControl();
    join_claw::Check(HAL_TIM_Base_Start_IT(&htim5) == HAL_OK);
    /* 初始化完成后退出线程 */
    ETH_Init();
    osThreadExit();
}

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    bsp::gpio::DispatchExtiInterrupt(GPIO_Pin);
}
