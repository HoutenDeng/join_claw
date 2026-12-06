/**
 * @file driverboard.cpp
 * @brief Synced from Jerry-15/my_driver, commit 83662263396976e1f79c2121557aad157088e789.
 * Branch: driverboard-limit-switch-input. Local library: shared CAN, fixed board protocol, typed I/O and RX counter.
 * Protocol and calibration arithmetic follow the downloaded DriverBoard driver.
 */
#include "driverboard.hpp"

#include "isr_lock.h"

#include <array>
#include <cstddef>
#include <cstdio>
#include <span>

namespace
{
constexpr std::size_t kSensorPayloadSize = 64U;
constexpr std::size_t kLimitEventPayloadSize = 2U;
constexpr std::size_t kAdsRawOffset = 2U;
constexpr std::size_t kAdsRawBytes = 3U;

constexpr std::uint8_t outputBit(const std::uint32_t output)
{
    return output >= 1U && output <= DriverBoard::kOutputCount
                   ? static_cast<std::uint8_t>(1U << (output - 1U))
                   : 0U;
}

constexpr bool sendAccepted(const bsp::can::SendResult result)
{
    using bsp::can::SendResult;
    return result == SendResult::Submitted || result == SendResult::Queued ||
           result == SendResult::ReplacedOldest;
}

std::int32_t decode_raw24(const std::uint8_t* data) noexcept
{
    // 下位机按小端发送 24 位有符号数：低字节在前，最高有效位 bit23 是符号位。
    // 先拼成无符号值，再对负数减去 2^24，得到 int32_t 表示的真实读数。
    const std::uint32_t u24 = static_cast<std::uint32_t>(data[0]) |
                             (static_cast<std::uint32_t>(data[1]) << 8U) |
                             (static_cast<std::uint32_t>(data[2]) << 16U);
    return (u24 & 0x800000U) != 0U ? static_cast<std::int32_t>(u24) - 0x1000000
                                  : static_cast<std::int32_t>(u24);
}
} // namespace

DriverBoard::DriverBoard(bsp::can::Can& bus, const OutputMode output_mode)
    : bus_(bus), output_mode_(output_mode)
{
    ads_raw_.fill(kInvalidAdcRaw); // 首帧前没有采样；原始码 0 本身是有效值。
}
DriverBoard::~DriverBoard() = default;

bool DriverBoard::start()
{
    return start(BusConfig{});
}

bool DriverBoard::start(const BusConfig& config)
{
    if (bus_started_)
        return true;
    if (bus_.configure_filter(config.receive) != bsp::can::Status::Ok ||
        bus_.configure_tx_delay_compensation(config.tx_delay) != bsp::can::Status::Ok)
        return false;
    if (!init())
        return false;
    bus_started_ = bus_.start() == bsp::can::Status::Ok;
    return bus_started_;
}

bool DriverBoard::init()
{
    if (registered_)
        return true;
    // 只加入共享总线的回调列表，不占硬件过滤器、不影响其他设备。
    if (bus_.register_callback(*this) != bsp::can::Status::Ok)
        return false;
    registered_ = true;
    return true;
}

bool DriverBoard::setOutputOnImmediately(const std::uint32_t output)
{
    const auto bit = outputBit(output);
    if (output_mode_ != OutputMode::Immediate || bit == 0U)
        return false;
    return setOutputs(static_cast<std::uint8_t>(output_mask_ | bit));
}

bool DriverBoard::setOutputOffImmediately(const std::uint32_t output)
{
    const auto bit = outputBit(output);
    if (output_mode_ != OutputMode::Immediate || bit == 0U)
        return false;
    return setOutputs(static_cast<std::uint8_t>(output_mask_ & ~bit));
}

bool DriverBoard::setOutputs(const std::uint8_t mask)
{
    if (output_mode_ != OutputMode::Immediate || !sendAccepted(sendOutputFrame(mask)))
        return false;
    output_mask_ = mask; // 发送未受理时不覆盖原来的指令缓存。
    return true;
}

bool DriverBoard::resendOutputs()
{
    return output_mode_ == OutputMode::Immediate && sendAccepted(sendOutputFrame(output_mask_));
}

bool DriverBoard::setOutputTargets(const std::uint8_t mask)
{
    if (output_mode_ != OutputMode::Staged)
        return false;
    ISRGuard guard;
    output_mask_ = mask;
    output_targets_initialized_ = true;
    return true;
}

bool DriverBoard::setOutputOnTemp(const std::uint32_t output)
{
    const auto bit = outputBit(output);
    return bit != 0U && updateOutputTargets(bit, bit);
}

bool DriverBoard::setOutputOffTemp(const std::uint32_t output)
{
    const auto bit = outputBit(output);
    return bit != 0U && updateOutputTargets(bit, 0U);
}

bool DriverBoard::updateOutputTargets(const std::uint8_t selected, const std::uint8_t values)
{
    if (output_mode_ != OutputMode::Staged)
        return false;
    ISRGuard guard;
    if (!output_targets_initialized_)
        return false;
    output_mask_ = static_cast<std::uint8_t>((output_mask_ & ~selected) | (values & selected));
    return true;
}

std::optional<bsp::can::SendResult> DriverBoard::sendOutputTargets()
{
    if (output_mode_ != OutputMode::Staged)
        return std::nullopt;
    std::uint8_t mask;
    {
        ISRGuard guard;
        if (!output_targets_initialized_)
            return std::nullopt;
        mask = output_mask_;
    }
    // 发送不修改目标；取快照后设置的新目标由下一次发送处理。
    return sendOutputFrame(mask);
}

std::uint8_t DriverBoard::getOutputStates() const
{
    ISRGuard guard;
    return static_cast<std::uint8_t>(opto_state_ & 0xFFU);
}

bool DriverBoard::isOutputOn(const std::uint32_t output) const
{
    if (output < 1U || output > kOutputCount)
        return false;
    return (getOutputStates() & (1U << (output - 1U))) != 0U;
}

std::uint8_t DriverBoard::getInputs() const
{
    ISRGuard guard;
    return static_cast<std::uint8_t>(opto_state_ >> 8U);
}

bool DriverBoard::getInput(const std::uint32_t input) const
{
    if (input < 1U || input > kLimitSwitchCount)
        return false;
    return (getInputs() & (1U << (input - 1U))) != 0U;
}

std::uint8_t DriverBoard::takeLimitChanges()
{
    ISRGuard guard;
    const std::uint8_t changes = limit_changes_;
    limit_changes_ = 0U;
    return changes;
}

std::uint32_t DriverBoard::feedbackAgeMs() const
{
    std::uint32_t tick;
    {
        ISRGuard guard;
        if (received_frames_ == 0U)
            return 0xFFFFFFFFU; // 从未收到有效 0x123。
        tick = last_feedback_tick_;
    }
    return HAL_GetTick() - tick;
}

bool DriverBoard::isOnline(const std::uint32_t timeoutMs) const
{
    ISRGuard guard;
    if (received_frames_ == 0U)
        return false;
    return (HAL_GetTick() - last_feedback_tick_) <= timeoutMs;
}

bsp::can::SendResult DriverBoard::sendOutputFrame(const std::uint8_t mask)
{
    if (!registered_)
        return bsp::can::SendResult::NotStarted;
    // 下行 Classic CAN：低字节是 8 路气缸指令，高字节固定为 0。
    // Can::send 在返回前提交硬件/复制到驱动队列，可使用局部数组。
    const std::array<std::uint8_t, 2> data{
        mask, 0U,
    };
    const bsp::can::FrameHeader header{
        .id = kControlId,
        .id_type = bsp::can::IdType::Standard,
        .format = bsp::can::FrameFormat::Classic,
        .type = bsp::can::FrameType::Data,
        .bit_rate_switch = false,
        .error_state_indicator = false,
        .remote_length = 0U,
    };
    return bus_.send({header, std::span<const std::uint8_t>{data}});
}

float DriverBoard::getVoltage(const std::uint32_t channel) const
{
    if (channel >= kChannelCount)
        return 0.0f;
    // ISR 可能更新 ads_raw_；短临界区确保读取时不被同核中断修改。
    ISRGuard guard;
    const auto raw = ads_raw_[channel];
    if (raw == kInvalidAdcRaw)
        return std::numeric_limits<float>::quiet_NaN();
    return static_cast<float>(raw) * kReferenceVoltage / kAdcScale;
}

bool DriverBoard::isAdcValid(const std::uint32_t channel) const
{
    if (channel >= kChannelCount)
        return false;
    ISRGuard guard;
    return ads_raw_[channel] != kInvalidAdcRaw;
}

float DriverBoard::getDistanceCm(const std::uint32_t channel) const
{
    if (channel >= kChannelCount)
        return 0.0f;
    Calibration calibration;
    std::int32_t raw;
    {
        ISRGuard guard;
        calibration = calibration_[channel];
        raw = ads_raw_[channel];
    }
    if (raw == kInvalidAdcRaw)
        return std::numeric_limits<float>::quiet_NaN();
    return calibration.k * (static_cast<float>(raw) * kReferenceVoltage / kAdcScale) + calibration.b;
}

std::array<std::int32_t, DriverBoard::kChannelCount> DriverBoard::getDistancesDeciMm() const
{
    std::array<std::int32_t, kChannelCount> raw;
    std::array<Calibration, kChannelCount> calibrations;
    {
        // 只在复制缓存时关中断，计算与文本打包不占用临界区。
        ISRGuard guard;
        for (std::size_t i = 0; i < kChannelCount; ++i)
        {
            raw[i] = ads_raw_[i];
            calibrations[i] = calibration_[i];
        }
    }

    std::array<std::int32_t, kChannelCount> distances;
    for (std::size_t i = 0; i < kChannelCount; ++i)
    {
        if (raw[i] == kInvalidAdcRaw)
        {
            distances[i] = kInvalidDistanceDeciMm;
            continue;
        }
        const float voltage = static_cast<float>(raw[i]) * kReferenceVoltage / kAdcScale;
        // cm 转为 0.1 mm 的整数刻度：1 cm = 100 个 0.1 mm。
        const float deci_mm = (calibrations[i].k * voltage + calibrations[i].b) * 100.0f;
        distances[i] = static_cast<std::int32_t>(deci_mm + (deci_mm >= 0.0f ? 0.5f : -0.5f));
    }
    return distances;
}

std::size_t DriverBoard::formatDistancesDeciMm(std::span<char> buffer) const
{
    if (buffer.empty())
        return 0U;
    const auto distances = getDistancesDeciMm();
    const int length = std::snprintf(buffer.data(), buffer.size(),
            "%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\r\n",
            static_cast<long>(distances[0]), static_cast<long>(distances[1]),
            static_cast<long>(distances[2]), static_cast<long>(distances[3]),
            static_cast<long>(distances[4]), static_cast<long>(distances[5]),
            static_cast<long>(distances[6]), static_cast<long>(distances[7]));
    if (length <= 0 || static_cast<std::size_t>(length) >= buffer.size())
    {
        buffer[0] = '\0';
        return 0U;
    }
    return static_cast<std::size_t>(length);
}

bool DriverBoard::setCalibration(const std::uint32_t channel, const Calibration& calibration)
{
    if (channel >= kChannelCount)
        return false;
    ISRGuard guard;
    calibration_[channel] = calibration;
    return true;
}

void DriverBoard::setCalibration(const Calibration& calibration)
{
    ISRGuard guard;
    for (auto& channel : calibration_)
        channel = calibration;
}

void DriverBoard::setCalibration(const Calibration (&calibrations)[kChannelCount])
{
    ISRGuard guard;
    for (std::uint32_t i = 0; i < kChannelCount; ++i)
        calibration_[i] = calibrations[i];
}

std::uint32_t DriverBoard::receivedFrames() const
{
    ISRGuard guard;
    return received_frames_;
}

void DriverBoard::operator()(const bsp::can::FrameView& frame) noexcept
{
    // 这是 CAN 接收回调，不是业务任务！先验证 ID、帧类型，再解释数据。
    // frame 只在本次回调期间有效，不保存它；中断内只解析并更新缓存。
    if (frame.header.id_type != bsp::can::IdType::Standard ||
        frame.header.type != bsp::can::FrameType::Data)
        return;

    if (frame.header.id == kSensorId)
        handleFeedbackFrame(frame);
    else if (frame.header.id == kLimitEventId)
        handleLimitEventFrame(frame);
}

void DriverBoard::handleFeedbackFrame(const bsp::can::FrameView& frame) noexcept
{
    // 0x123：FD+BRS，64 字节，[2 字节状态][8 路 × 3 字节 ADC 原始码][填充]。
    if (frame.header.format != bsp::can::FrameFormat::Fd ||
        !frame.header.bit_rate_switch || frame.data.size() != kSensorPayloadSize)
        return;
    const std::uint16_t state = static_cast<std::uint16_t>(frame.data[0]) |
                               (static_cast<std::uint16_t>(frame.data[1]) << 8U);
    std::int32_t raw[kChannelCount]{};
    for (std::size_t i = 0; i < kChannelCount; ++i)
        raw[i] = decode_raw24(frame.data.data() + kAdsRawOffset + kAdsRawBytes * i);
    // 全帧解析成功后再提交缓存，避免校验失败的帧覆盖上一次有效读数。
    ISRGuard guard;
    opto_state_ = state;
    for (std::size_t i = 0; i < kChannelCount; ++i)
        ads_raw_[i] = raw[i];
    last_feedback_tick_ = HAL_GetTick();
    ++received_frames_;
}

void DriverBoard::handleLimitEventFrame(const bsp::can::FrameView& frame) noexcept
{
    // 0x124：经典帧，byte0 = 8 路开关状态，byte1 = 变化掩码。
    // 临时扩展：协议后续调整时只改这一处和 takeLimitChanges()。
    if (frame.header.format != bsp::can::FrameFormat::Classic ||
        frame.header.bit_rate_switch || frame.data.size() != kLimitEventPayloadSize)
        return;
    const std::uint8_t inputs = frame.data[0];
    const std::uint8_t changes = frame.data[1];
    ISRGuard guard;
    opto_state_ = static_cast<std::uint16_t>(
            (opto_state_ & 0x00FFU) | (static_cast<std::uint16_t>(inputs) << 8U));
    limit_changes_ = static_cast<std::uint8_t>(limit_changes_ | changes);
}
