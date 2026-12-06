/**
 * @file driverboard.hpp
 * @brief 上位主控通过 CAN 控制 DriverBoard，并读取 ADS1220 反馈。
 * Upstream: Jerry-15/my_driver, branch driverboard-limit-switch-input
 * Commit: 83662263396976e1f79c2121557aad157088e789
 * 固定下位机协议：
 * - 0x100：经典帧，8 路气缸输出；
 * - 0x123：FD+BRS，64 字节，状态 + 8 路 ADC；
 * - 0x124：经典帧，行程开关事件（临时扩展，后续可能调整）。
 * 借用共享 Can 对象。start() 封装接收策略、TDC、回调注册与总线启动。
 * CAN 前提：宿主配置与下位机一致的波特率和 FD+BRS、64 字节收发容量。
 * 气缸输出：GND/低电平 = 关(0)，高电平 = 开(1)，不反相。
 */
#pragma once

#include "can_driver.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>

class DriverBoard
{
public:
    // 与固定下位机一致的协议常量。
    static constexpr std::uint32_t kControlId = 0x100U;
    static constexpr std::uint32_t kSensorId = 0x123U;
    static constexpr std::uint32_t kLimitEventId = 0x124U;
    static constexpr std::uint32_t kChannelCount = 8U;
    static constexpr std::uint32_t kOutputCount = 8U;
    static constexpr std::uint32_t kLimitSwitchCount = 8U;
    // 24 位有符号原始码的负满量程，协议约定为“该路无效”。
    static constexpr std::int32_t kInvalidAdcRaw = -8388608;
    // getDistancesDeciMm() 用此值表示该路无效，避免与正常距离混淆。
    static constexpr std::int32_t kInvalidDistanceDeciMm = std::numeric_limits<std::int32_t>::min();

    enum class OutputMode
    {
        Immediate, ///< setOutputOnImmediately()、setOutputOffImmediately() 等直接提交指令。
        Staged,    ///< 先设置目标，再由 sendOutputTargets() 统一提交。
    };

    // 共享同一个 Can；对象必须覆盖总线使用期。构造时选定输出方式，运行中不切换。
    explicit DriverBoard(bsp::can::Can& bus, OutputMode output_mode = OutputMode::Immediate);
    ~DriverBoard();
    // 注册回调后地址必须稳定，禁止复制。
    DriverBoard(const DriverBoard&) = delete;
    DriverBoard& operator=(const DriverBoard&) = delete;

    // DT35 线性标定：距离(cm) = k * ADC输入端电压(V) + b。
    // 默认 k=1,b=0 仅为占位，不代表真实传感器已经标定。
    struct Calibration
    {
        float k = 1.0f; // cm/V
        float b = 0.0f; // cm
    };

    // 总线参数可按宿主需求调整；默认接收所有标准/扩展数据帧到 FIFO0。
    struct BusConfig
    {
        bsp::can::GlobalFilter receive{
            .standard = bsp::can::NonMatchingAction::Fifo0,
            .extended = bsp::can::NonMatchingAction::Fifo0,
            .reject_standard_remote = true,
            .reject_extended_remote = true,
        };
        bsp::can::TxDelayCompensation tx_delay{
            .enabled = true, .offset_mtq = 17U, .filter_mtq = 0U,
        };
    };

    /// CubeMX 初始化后，在普通任务中调用一次，完成 CAN 配置、注册和启动。
    /// 同总线其他设备须提前注册回调。重复成功调用不会重新配置或启动总线。
    bool start();
    bool start(const BusConfig& config);

    /// 在 bus.start() 前注册本设备的接收回调；不改过滤器/TDC、不启动总线。
    /// true 仅表示回调已注册；宿主须先完成全部设备注册，再统一启动总线。
    bool init();

    /// 以下四个接口仅用于 Immediate；由一个任务调用，其他模式下返回 false 且不发帧。
    /// output 为 1..8。On 表示高电平开，Off 表示 GND/低电平关。
    /// 立即提交整帧，未指定的路沿用最近受理的指令（初始为全关）；true 不代表下位机已执行。
    bool setOutputOnImmediately(std::uint32_t output);
    bool setOutputOffImmediately(std::uint32_t output);
    /// bit0..7 控制气缸 1..8，1=开、0=关。例如 0x05：第 1、3 路开，其余关。
    bool setOutputs(std::uint8_t mask);
    /// 重发最近一次受理的输出指令，不改状态；应用可按约 10 ms 周期显式调用。
    bool resendOutputs();

    /// 仅用于 Staged；设置完整的 8 路目标（位 1=开），不发帧。
    /// 须先用本接口明确初始目标；目标设置接口可由多个普通任务调用，返回值表示目标是否写入。
    [[nodiscard]] bool setOutputTargets(std::uint8_t mask);
    /// 将 1..8 号气缸的目标设为开/关，不发帧。未设置完整目标或通道无效时返回 false。
    [[nodiscard]] bool setOutputOnTemp(std::uint32_t output);
    [[nodiscard]] bool setOutputOffTemp(std::uint32_t output);
    /// 一次设置选中的多路目标；selected 中的 1 选中该路，values 中对应的 1=开。
    /// 仅用于 Staged；未设置完整目标时返回 false。未选中的路不变。
    [[nodiscard]] bool updateOutputTargets(std::uint8_t selected, std::uint8_t values);
    /// 由一个发送任务调用（例如每约 10 ms），提交当前目标的一帧快照。
    /// 非 Staged 或尚未设置完整目标时返回 nullopt，不发帧。否则返回底层发送结果；
    /// 发送失败不清除目标，受理不代表已实际发送或下位机已执行。
    [[nodiscard]] std::optional<bsp::can::SendResult> sendOutputTargets();

    /// 最近一帧 0x123 的气缸输出回读，bit0..7；1=高电平开。
    std::uint8_t getOutputStates() const;
    /// output 为 1..8。读取气缸回读电平：true=高、false=低。
    bool isOutputOn(std::uint32_t output) const;

    /// 最近行程开关状态，bit0..7 对应开关 1..8，1=接地触发。
    /// 由 0x123 的 bit8..15 和 0x124 事件帧共同更新。
    std::uint8_t getInputs() const;
    /// input 为 1..8。true=接地触发，false=高电平未触发。
    bool getInput(std::uint32_t input) const;

    /// 读取并清除 0x124 的变化掩码，bit0..7 对应开关 1..8；无变化返回 0。
    /// 0x124 为临时扩展，后续协议调整时此接口可能同步修改。
    std::uint8_t takeLimitChanges();

    /// 距离最近一次有效 0x123 的时间，单位 ms；从未收到时返回 0xFFFFFFFF。
    std::uint32_t feedbackAgeMs() const;
    /// 是否在 timeoutMs 内收到过 0x123；默认 20 ms。
    bool isOnline(std::uint32_t timeoutMs = 20U) const;

    /// channel 为 0..7，与输出编号不同；返回 ADC 输入端电压，未包含板级分压换算。
    /// 尚未收到反馈，或该路原始码为 kInvalidAdcRaw 时，返回 NaN。
    float getVoltage(std::uint32_t channel) const;
    /// 该路最近一帧的原始码是否为有效值；未收到反馈或该路无效时为 false。
    [[nodiscard]] bool isAdcValid(std::uint32_t channel) const;
    /// 设置对应通道的实际标定系数后，再使用此距离接口；无效通道返回 NaN。
    float getDistanceCm(std::uint32_t channel) const;
    /// 一次读取同一份反馈缓存，返回 8 路四舍五入后的整数距离，每单位为 0.1 mm。
    /// 例如 12345 表示 1234.5 mm；无效通道填入 kInvalidDistanceDeciMm。
    std::array<std::int32_t, kChannelCount> getDistancesDeciMm() const;
    /// 把 8 路距离整数（单位 0.1 mm）整理为 "d0,d1,...,d7\r\n"，返回文本字节数。
    /// 无效通道输出整数 kInvalidDistanceDeciMm。缓冲不足或格式化失败返回 0；普通任务中调用，
    /// 调用期间借用 buffer，不保留指针。
    std::size_t formatDistancesDeciMm(std::span<char> buffer) const;
    bool setCalibration(std::uint32_t channel, const Calibration& calibration);
    /// 所有通道使用同一组标定系数，只需调用一次。
    void setCalibration(const Calibration& calibration);
    /// 数组引用：参数必须是恰好包含 8 项的 Calibration 数组，不会复制整份数组作为参数。
    void setCalibration(const Calibration (&calibrations)[kChannelCount]);
    /// 有效 0x123 反馈帧的累计数量；保持不变时，其他 get 接口可能仍返回旧数据。
    std::uint32_t receivedFrames() const;
    /// operator() 让对象可作为 CAN 回调使用；noexcept 表示不抛异常。由驱动在 ISR 调用。
    void operator()(const bsp::can::FrameView& frame) noexcept;

private:
    // private 成员只供本类实现使用；应用调用上面的 public 接口即可。
    static constexpr float kReferenceVoltage = 2.048f;
    static constexpr float kAdcScale = 8388608.0f;
    bsp::can::SendResult sendOutputFrame(std::uint8_t mask);
    void handleFeedbackFrame(const bsp::can::FrameView& frame) noexcept;
    void handleLimitEventFrame(const bsp::can::FrameView& frame) noexcept;

    bsp::can::Can& bus_;
    const OutputMode output_mode_;
    bool registered_ = false;
    bool bus_started_ = false;
    std::uint16_t opto_state_ = 0U;
    // Immediate 下是最近受理的指令；Staged 下是发送尝试不改变的目标。
    std::uint8_t output_mask_ = 0U;
    bool output_targets_initialized_ = false;
    std::uint8_t limit_changes_ = 0U; // 0x124 读后清零的变化掩码。
    std::array<std::int32_t, kChannelCount> ads_raw_;
    Calibration calibration_[kChannelCount]{};
    std::uint32_t received_frames_ = 0U;
    std::uint32_t last_feedback_tick_ = 0U;
};
