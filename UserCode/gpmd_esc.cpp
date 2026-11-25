#include "gpmd/gpmd_esc.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace gpmd
{

namespace
{

/// 判断模式字节是否落在协议定义的取值范围内。
[[nodiscard]] bool is_valid_mode(std::uint8_t value) noexcept
{
    return value >= static_cast<std::uint8_t>(Mode::Stop) &&
           value <= static_cast<std::uint8_t>(Mode::Fault);
}

} // namespace

float target_turns(float current_deg, float turns) noexcept
{
    return current_deg + turns * kDegreesPerTurn;
}

void encode_be_f32(std::uint8_t* out, float value) noexcept
{
    std::uint32_t bits = 0U;
    std::memcpy(&bits, &value, sizeof(bits));
    out[0] = static_cast<std::uint8_t>(bits >> 24U);
    out[1] = static_cast<std::uint8_t>(bits >> 16U);
    out[2] = static_cast<std::uint8_t>(bits >> 8U);
    out[3] = static_cast<std::uint8_t>(bits);
}

float decode_be_f32(const std::uint8_t* in) noexcept
{
    const std::uint32_t bits = (static_cast<std::uint32_t>(in[0]) << 24U) |
                               (static_cast<std::uint32_t>(in[1]) << 16U) |
                               (static_cast<std::uint32_t>(in[2]) << 8U) |
                               static_cast<std::uint32_t>(in[3]);
    float value = 0.0F;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

void build_position_request(std::uint8_t* frame, float position_deg) noexcept
{
    std::memset(frame, 0, kRequestBytes);
    frame[0] = static_cast<std::uint8_t>(Mode::Position);
    encode_be_f32(frame + 1, position_deg);
}

void build_speed_request(std::uint8_t* frame, float speed_rpm) noexcept
{
    std::memset(frame, 0, kRequestBytes);
    frame[0] = static_cast<std::uint8_t>(Mode::Speed);
    encode_be_f32(frame + 1, speed_rpm);
}

void build_stop_request(std::uint8_t* frame) noexcept
{
    std::memset(frame, 0, kRequestBytes);
    frame[0] = static_cast<std::uint8_t>(Mode::Stop);
}

bool parse_feedback(std::span<const std::uint8_t> data, Feedback& feedback) noexcept
{
    if (data.size() < kResponseBytes || !is_valid_mode(data[0])) {
        return false;
    }

    const float speed_rpm    = decode_be_f32(data.data() + 1);
    const float position_deg = decode_be_f32(data.data() + 5);
    const float current_a    = decode_be_f32(data.data() + 9);
    if (!std::isfinite(speed_rpm) || !std::isfinite(position_deg) ||
        !std::isfinite(current_a)) {
        return false;
    }

    feedback.mode         = static_cast<Mode>(data[0]);
    feedback.speed_rpm    = speed_rpm;
    feedback.position_deg = position_deg;
    feedback.current_a    = current_a;
    return true;
}

void Move::start(float current_deg, float turns, std::uint32_t now_ms) noexcept
{
    target_deg_   = target_turns(current_deg, turns);
    status_       = MoveStatus::Moving;
    start_ms_     = now_ms;
    // 回退一个重发周期，保证下一次 poll() 立刻发出锁存目标。
    last_send_ms_ = now_ms - config_.resend_period_ms;
}

Action Move::poll(const Feedback& feedback, std::uint32_t now_ms) noexcept
{
    if (status_ != MoveStatus::Moving) {
        return Action::None;
    }

    if (feedback.mode == Mode::Fault) {
        status_ = MoveStatus::Fault;
        return Action::None;
    }

    const float error_deg = feedback.position_deg - target_deg_;
    const float error_abs = error_deg < 0.0F ? -error_deg : error_deg;
    if (error_abs <= config_.tolerance_deg) {
        status_ = MoveStatus::Arrived;
        return Action::None;
    }

    if (now_ms - start_ms_ >= config_.timeout_ms) {
        status_ = MoveStatus::Timeout;
        return Action::None;
    }

    if (now_ms - last_send_ms_ >= config_.resend_period_ms) {
        last_send_ms_ = now_ms;
        return Action::SendTarget;
    }

    return Action::None;
}

void Move::abort() noexcept
{
    status_ = MoveStatus::Idle;
}

namespace
{

/// 统一处理 snprintf 的截断/失败：失败或截断时返回 0，调用方据此跳过发送。
[[nodiscard]] std::size_t checked_length(int length, std::size_t size) noexcept
{
    if (length <= 0 || static_cast<std::size_t>(length) >= size) {
        return 0U;
    }
    return static_cast<std::size_t>(length);
}

} // namespace

std::size_t format_set_position(char* buf, std::size_t size, float position_deg) noexcept
{
    return checked_length(std::snprintf(buf, size, "set_position %.3f\r\n",
                                        static_cast<double>(position_deg)),
                          size);
}

std::size_t format_stop(char* buf, std::size_t size) noexcept
{
    return checked_length(std::snprintf(buf, size, "stop\r\n"), size);
}

std::size_t format_clear_fault(char* buf, std::size_t size) noexcept
{
    return checked_length(std::snprintf(buf, size, "clear_fault\r\n"), size);
}

std::size_t format_get_position(char* buf, std::size_t size) noexcept
{
    return checked_length(std::snprintf(buf, size, "get_position\r\n"), size);
}

std::size_t format_get_config(char* buf, std::size_t size) noexcept
{
    return checked_length(std::snprintf(buf, size, "get_config\r\n"), size);
}

std::size_t format_config_position_pid(char* buf, std::size_t size, float kp, float ki,
                                       float kd, float output_max_rpm) noexcept
{
    return checked_length(
            std::snprintf(buf, size, "config_position_pid %.4g %.4g %.4g %.4g\r\n",
                          static_cast<double>(kp), static_cast<double>(ki),
                          static_cast<double>(kd), static_cast<double>(output_max_rpm)),
            size);
}

} // namespace gpmd
