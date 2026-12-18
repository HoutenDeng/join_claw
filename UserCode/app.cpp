#include "app.hpp"
#include "cmsis_os2.h"
#include <cstdlib>

using GPMDMotor          = motors::GPMD;
using MotorVelController = controllers::MotorVelController;
using MotorTrajectory    = trajectory::MotorTrajectory<1>;

namespace join_claw
{
namespace
{
enum class HoldMode { kNone, kPosition, kCurrent, kReady };

volatile float motor_ref_deg   = 100.0f;
volatile float motor_angle_deg = 0.0f;
volatile float motor_start_deg = 0.0f;
bool           claw_idle       = false;
HoldMode       claw_hold       = HoldMode::kNone;
uint32_t       idle_ticks      = 0;
uint32_t       hold_ticks      = 0;
uint32_t       clamp_wait      = 0;
uint32_t       clamp_still     = 0;
uint32_t       release_wait    = 0;
float          claw_hold_deg   = 0.0f;

bsp::can::Can                            can_bus{ hfdcan1 };
memory::StaticObject<GPMDMotor>          motor;
memory::StaticObject<MotorVelController> motor_controller;
memory::StaticObject<MotorTrajectory>    motor_trajectory;
bsp::can::Can                            pneumatic_bus{ hfdcan2 };   // 新增
DriverBoard                              pneumatic{ pneumatic_bus }; // 新增，默认 Immediate 模式
ClawState                                claw_state = ClawState::kRelease;

// 仅供启动复位使用。TIM5 在复位成功后才启动，不能依赖它给看门狗计时。
enum class ResetStatus
{
    kWaiting, kConnected, kSeeking, kHomed, kNoFeedback, kBadFeedback,
    kWrongMode, kOverspeed, kTravelLimit, kTimeout, kStopUnconfirmed
};
volatile ResetStatus reset_status = ResetStatus::kWaiting;
volatile bool reset_ready_confirmed = false;
volatile uint32_t reset_rx_count = 0;
volatile GPMDMotor::Mode reset_rx_mode = GPMDMotor::Mode::Fault;

// 在 GPMD::decode 之后注册。只统计与解码器匹配的帧，不能把旧角度当作静止。
void TrackResetFrame(const bsp::can::FrameView& frame) noexcept
{
    if (reset_status == ResetStatus::kHomed)
        return;
    const auto& h = frame.header;
    if (h.id != kGpmdId || h.id_type != bsp::can::IdType::Standard ||
        h.format != bsp::can::FrameFormat::Fd || h.type != bsp::can::FrameType::Data ||
        frame.data.size() != 16)
        return;
    reset_rx_mode = static_cast<GPMDMotor::Mode>(frame.data[0]);
    reset_rx_count = reset_rx_count + 1U;
}

struct ResetSample
{
    uint32_t count;
    GPMDMotor::Mode mode;
    float angle, rpm, current;

    bool valid() const
    {
        return std::isfinite(angle) && std::isfinite(rpm) && std::isfinite(current);
    }
};

ResetSample ReadResetSample()
{
    // 防止 CAN 中断在读取同一帧的不同字段之间更新数据。
    const auto mask = __get_PRIMASK();
    __disable_irq();
    const ResetSample sample{reset_rx_count, reset_rx_mode, motor->getAngle(),
                             motor->getVelocity(), motor->getCurrent()};
    __set_PRIMASK(mask);
    return sample;
}

// 这个工程的 RTOS 节拍为 1 kHz。setReady() 没有发送结果，必须等电调回报。
bool RequestReady(uint32_t timeout_ms)
{
    const uint32_t start = osKernelGetTickCount();
    const uint32_t before = reset_rx_count;
    do
    {
        motor->setReady();
        osDelay(5);
        const auto sample = ReadResetSample();
        if (sample.count != before && sample.mode == GPMDMotor::Mode::Ready && sample.valid())
            return true;
    } while (osKernelGetTickCount() - start < timeout_ms);
    return false;
}

} // namespace

void AppDeviceInit()
{
    INIT_OBJECT(motor, { .can = can_bus, .id = kGpmdId });
    Check(can_bus.register_callback(&TrackResetFrame) == bsp::can::Status::Ok);

    INIT_OBJECT(motor_controller,
                motor,
                {
                        .ctrl_mode          = controllers::ControlMode::InternalVel,
                        .internal_set_ratio = 1,
                });

    INIT_OBJECT(motor_trajectory,
                &*motor_controller,
                {
                        .max_spd  = 12400.0f,    // deg/s
                        .max_acc  = 496000.0f,   // deg/s²
                        .max_jerk = 19840000.0f, // deg/s³
                },
                {
                        .Kp             = 40.0f,
                        .Kd             = 10.0f,
                        .abs_output_max = 400.0f, // 位置补偿速度上限（deg/s）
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
    reset_status = RequestReady(2000) ? ResetStatus::kConnected : ResetStatus::kNoFeedback;
}

void app_device_enableControl()
{
    Check(motor_trajectory->enable());
    motor->setReady(); // 复位点不保持，直接断输出
    claw_idle   = true;  // 锁存：等第一次夹紧再恢复
    claw_hold   = HoldMode::kNone;
    idle_ticks  = 0;
    hold_ticks  = 0;
    clamp_wait  = 0;
    clamp_still = 0;
}

void update_1kHz()
{
    motor_angle_deg = motor->getAngle();

    // 只在"松开位 + 轨迹走完"这一刻锁存一次，之后不再用 2° 窗口反复判断
    if (!claw_idle && claw_state == ClawState::kRelease)
    {
        ++release_wait;
        if (motor_trajectory->isFinished() || release_wait >= 1000) // 1 s 兜底
        {
            claw_idle  = true;
            idle_ticks = 0;
            release_wait = 0;
            motor_trajectory->stop();
        }
    }

    if (claw_idle)
    {
        if (idle_ticks == 0)
            motor->setReady(); // 20 ms 心跳，防止单帧被电调请求缓存丢掉
        idle_ticks = (idle_ticks + 1) % 20;
        return;
    }

    // 只在持续堵转时允许电流保持，到位和超时仍用原来的位置保持。
    if (claw_state == ClawState::kGet && claw_hold == HoldMode::kNone)
    {
        ++clamp_wait;

        const float err_deg = motor_ref_deg - motor_angle_deg;
        const bool  stalled = std::fabs(motor->getVelocity()) < kClawStallRpm;
        if (err_deg > kClawStallErrDeg && stalled)
            ++clamp_still;
        else
            clamp_still = 0;

        const bool finished = motor_trajectory->isFinished();
        const bool timeout  = clamp_wait >= kClawTimeoutMs;
        const bool contact  = clamp_still >= kClawStillMs;
        if (finished || contact || timeout)
        {
            // 先把轨迹内部参考同步到实际位置，这样松开时会从实际位置重新规划。
            motor_trajectory->stop();
            claw_hold_deg = std::fmin(motor_angle_deg + kClawHoldPreloadDeg, motor_ref_deg);
            // 未离开松开原点就堵转时，也不施加持续电流。
            const bool use_current = kClawHoldCurrentA != 0.0f && contact && !finished &&
                                     !timeout && motor_angle_deg > motor_start_deg;
            claw_hold     = use_current ? HoldMode::kCurrent : HoldMode::kPosition;
            hold_ticks    = 0;
            clamp_wait    = 0;
            clamp_still   = 0;
        }
    }

    // 每毫秒检查电流保持，退出时立即换帧，本轮不自动重新加电流。
    if (claw_hold == HoldMode::kCurrent)
    {
        const float rpm = motor->getVelocity();
        if (!motor->isConnected() || !std::isfinite(motor_angle_deg) ||
            !std::isfinite(rpm) || !std::isfinite(motor->getCurrent()))
        {
            claw_hold  = HoldMode::kReady;
            hold_ticks = 0;
        }
        else if (motor_angle_deg >= claw_hold_deg || std::fabs(rpm) >= kClawStallRpm)
        {
            // 夹块移开或电机重新转动时，恢复原位置目标，避免持续加速。
            claw_hold  = HoldMode::kPosition;
            hold_ticks = 0;
        }
    }

    // 切换时立即发指令，此后每 20 ms 重发。保持期间不再发轨迹速度帧。
    if (claw_hold != HoldMode::kNone)
    {
        if (hold_ticks == 0)
        {
            if (claw_hold == HoldMode::kCurrent)
                motor->setCurrent(kClawHoldCurrentA);
            else if (claw_hold == HoldMode::kPosition)
                motor->setInternalPosition(claw_hold_deg, 0.0f);
            else
                motor->setReady();
        }
        hold_ticks = (hold_ticks + 1) % 20;
        return;
    }

    static unsigned tick = 0;
    ++tick;
    if (tick % 2 == 1)
    {
        motor_trajectory->errorUpdate();
    }
    else if (tick == 10)
    {
        motor_trajectory->profileUpdate(0.010f);
        tick = 0;
    }
    else
    {
        motor_trajectory->controllerUpdate();
    }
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
            claw_idle     = false; // 有新动作，恢复输出
            claw_hold     = HoldMode::kNone;
            release_wait  = 0;
            clamp_wait    = 0;
            clamp_still   = 0;
            hold_ticks    = 0;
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
            if (claw_hold == HoldMode::kCurrent)
                motor->setCurrent(0.0f); // 立即撤销保持电流，下一周期由松开轨迹接管
            motor_ref_deg = motor_start_deg;
            claw_idle     = false; // 有新动作，恢复输出
            claw_hold     = HoldMode::kNone;
            clamp_wait    = 0;
            clamp_still   = 0;
            hold_ticks    = 0;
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

namespace
{
ResetStatus SeekOpenStop(float& zero)
{
    // 仅限制位置指令的变化率和跟随误差。GPMD 忽略 maxv，不能据此保证实际限速或限流。
    constexpr uint32_t kPeriodMs = 5;
    constexpr float kStepDeg = 1.5f; // 位置给定最多 300°/s，约 50 rpm
    constexpr float kLeadDeg = 6.0f; // 复位跟随误差上限，独立于夹取预压
    constexpr float kTravelDeg = 692.0f; // 现有 680° 行程 + 12° 余量，不随夹取目标放大
    constexpr float kMaxRpm = 150.0f;
    constexpr uint32_t kTimeoutMs = 4000;
    constexpr uint32_t kFeedbackMs = 30;
    constexpr float kStillBandDeg = 0.5f;
    constexpr uint32_t kStillMs = 240;

    auto sample = ReadResetSample();
    if (!sample.valid() || sample.mode != GPMDMotor::Mode::Ready)
        return ResetStatus::kBadFeedback;
    if (std::fabs(sample.rpm) >= kClawStallRpm)
        return ResetStatus::kOverspeed;

    const float origin = sample.angle;
    const uint32_t start = osKernelGetTickCount();
    uint32_t received = start;
    float ref = origin;
    float furthest_open = origin;
    uint32_t still_since = start;
    float low = origin, high = origin;
    bool tracking_stop = false;
    bool position_ack = false;
    motor_angle_deg = origin;
    while (osKernelGetTickCount() - start < kTimeoutMs)
    {
        ref = std::fmax(ref - kStepDeg, sample.angle - kLeadDeg);
        if (origin - ref >= kTravelDeg)
            return ResetStatus::kTravelLimit;
        motor_ref_deg = ref;
        const auto previous_count = sample.count;
        const float previous_angle = sample.angle;
        do
        {
            // 没有新反馈时只重发同一个有界目标，不继续推进。
            motor->setInternalPosition(ref, 0.0f);
            osDelay(kPeriodMs);
            sample = ReadResetSample();
            if (osKernelGetTickCount() - start >= kTimeoutMs)
                return ResetStatus::kTimeout;
            if (osKernelGetTickCount() - received >= kFeedbackMs)
                return ResetStatus::kNoFeedback;
        } while (sample.count == previous_count);

        const uint32_t now = osKernelGetTickCount();
        if (!sample.valid())
            return ResetStatus::kBadFeedback;
        motor_angle_deg = sample.angle;
        furthest_open = std::fmin(furthest_open, sample.angle);
        if (origin - sample.angle >= kTravelDeg || sample.angle - furthest_open > kLeadDeg)
            return ResetStatus::kTravelLimit;
        if (std::fabs(sample.rpm) > kMaxRpm)
            return ResetStatus::kOverspeed;
        // 反馈跳变也必须停机，即使速度字段仍显示低速。rpm × 0.006 = °/ms。
        const float max_delta = kMaxRpm * 0.006f * (now - received) + kLeadDeg;
        if (std::fabs(sample.angle - previous_angle) > max_delta)
            return ResetStatus::kBadFeedback;
        received = now;
        if (sample.mode != GPMDMotor::Mode::PositionControl)
        {
            // 首次切换模式允许短暂收到上一条 Ready 的应答。
            if (sample.mode != GPMDMotor::Mode::Ready || position_ack || now - start >= kFeedbackMs)
                return ResetStatus::kWrongMode;
            ref = origin;
            continue;
        }
        position_ack = true;

        // 必须确实顶住目标，且整个静止窗口的角度跨度足够小，防止慢速爬行被当成零点。
        if (sample.angle - ref < kLeadDeg - kStillBandDeg ||
            std::fabs(sample.rpm) >= kClawStallRpm)
        {
            tracking_stop = false;
            continue;
        }
        low = std::fmin(low, sample.angle);
        high = std::fmax(high, sample.angle);
        if (!tracking_stop || high - low >= kStillBandDeg)
        {
            low = high = sample.angle;
            still_since = now;
            tracking_stop = true;
        }
        if (now - still_since >= kStillMs)
        {
            zero = sample.angle;
            return ResetStatus::kHomed;
        }
    }
    return ResetStatus::kTimeout;
}
} // namespace

void ResetClaw()
{
    if (reset_status != ResetStatus::kConnected)
        return;
    reset_status = ResetStatus::kSeeking;
    float zero = 0;
    ResetStatus result = SeekOpenStop(zero);
    reset_ready_confirmed = RequestReady(100);
    if (result == ResetStatus::kHomed && !reset_ready_confirmed)
        result = ResetStatus::kStopUnconfirmed;
    if (result == ResetStatus::kHomed)
    {
        motor_start_deg = zero;
        motor_ref_deg = zero;
    }
    reset_status = result;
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
    if (join_claw::reset_status != join_claw::ResetStatus::kHomed)
    {
        // 故障锁存，不再尝试运动，不启用 TIM5 或响应光电门。
        osThreadExit();
        return;
    }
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
