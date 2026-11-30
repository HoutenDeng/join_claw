/**
 * @file    gpmd_esc.hpp
 * @brief   GPMD 自研电调（FDCAN / UART4 文本协议）的最小交互层。
 *
 * 协议与单位约定来自电调固件 `GPMD_Code/APP/APP/fdcan_com.hpp` 与 `uart_com.cpp`：
 * - FDCAN 请求固定 8 字节：模式 + 大端 float 目标值 + 3 字节保留，
 *   标准 11 位 ID 等于电机的 `config_id`（电调出厂默认 0）；
 * - FDCAN 响应固定 16 字节：模式 + 机械速度 rpm + 累计位置 deg + q 轴电流 A + 3 字节保留；
 * - UART4 文本协议：460800 8N1，命令以 CRLF 结尾。
 *
 * 位置指令是"累计机械角度"，电调上电初始化时从 0 开始累加、不折返；所以"转两圈"
 * 必须先取当前反馈，再锁存 当前 + 720°，不能每周期用新反馈重算，否则目标会随反馈
 * 一起前移，电机变成匀速正转。
 *
 * 本文件不包含 HAL，也不做阻塞等待：帧编码/解码是纯函数，动作推进由调用方周期
 * 调用 Move::poll() 驱动，便于放进任意任务或控制周期。
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace gpmd
{

inline constexpr std::size_t kRequestBytes   = 8U;  ///< FDCAN 请求负载字节数，电调只接受恰好 8 字节。
inline constexpr std::size_t kResponseBytes  = 16U; ///< FDCAN 响应负载字节数。
inline constexpr float       kDegreesPerTurn = 360.0F;

/// 协议模式字节，取值与电调 `fdcan_com_t::mode_t` 一致。
//这是电调模式，速度模式、位置模式之类的
enum class Mode : std::uint8_t
{
    Stop     = 1U,
    Position = 2U,
    Speed    = 3U,
    Current  = 4U,
    Fault    = 5U
};

/// 一帧电调反馈。
struct Feedback
{
    Mode  mode{Mode::Stop};   ///< 电调当前模式；Fault 表示过流或编码器故障。
    float speed_rpm{0.0F};    ///< 机械速度，rpm。
    float position_deg{0.0F}; ///< 累计机械角度，deg；上电零点由电调初始化时刻决定。
    float current_a{0.0F};    ///< q 轴电流，A。
};

/// 一次"转到指定圈数"动作的参数。
struct MoveConfig
{
    std::uint32_t resend_period_ms{2U}; ///< 目标重发周期；电调请求只有一个单槽缓存，新帧会被丢弃。
    std::uint32_t timeout_ms{3000U};    ///< 动作超时，超时后不再重发目标。
    float         tolerance_deg{1.0F};  ///< 到位判据，单位 deg。
};

/// 电机的动作状态。
enum class MoveStatus : std::uint8_t
{
    Idle,    ///< 未启动、已放弃或已结束。
    Moving,  ///< 正在等待到位。
    Arrived, ///< 已进入到位容差。
    Timeout, ///< 超过 timeout_ms 仍未到位。
    Fault    ///< 电调上报 Fault。
};

/// Move::poll() 要求调用方执行的动作。
// 这里的Action应该携程SendAction，表示发送帧的行为
enum class Action : std::uint8_t
{
    None,       ///< 本周期无需发送。
    SendTarget, ///< 发送锁存的位置目标（8 字节位置请求）。
    SendStop    ///< 放弃动作后由调用方发停机请求，不属于 poll() 的自动行为。
};

/**
 * @brief 非阻塞的"转到固定圈数"状态机。
 *
 * start() 锁存目标；之后周期调用 poll()，按返回的 Action 发送位置帧；
 * 到位 / 超时 / Fault 之后状态不再改变，也不会再要求发送，松不松力矩由调用方决定。
 * 不分配内存、不加锁，可在任意单线程上下文中调用。
 */
class Move
{
public:
    /**
     * @brief 锁存目标并开始动作。
     * @param current_deg 动作开始时的累计机械角度（取自最近一帧反馈）。
     * @param turns 目标圈数，正数朝电机正方向，负数为反向。
     * @param now_ms 当前毫秒时间戳。
     */
    void start(float current_deg, float turns, std::uint32_t now_ms) noexcept;

    /**
     * @brief 用最新反馈推进动作。
     * @param feedback 最近一帧反馈；没有新帧时重复传入同一帧即可。
     * @param now_ms 当前毫秒时间戳。
     * @return 本周期需要执行的动作。
     */
    Action poll(const Feedback& feedback, std::uint32_t now_ms) noexcept;

    /// 放弃动作，状态回到 Idle；后续是否发停机帧由调用方决定。
    void abort() noexcept;

    [[nodiscard]] MoveStatus       status() const noexcept { return status_; }
    [[nodiscard]] float            target_deg() const noexcept { return target_deg_; }
    [[nodiscard]] const MoveConfig& config() const noexcept { return config_; }
    [[nodiscard]] MoveConfig&      config() noexcept { return config_; }

private:
    MoveConfig    config_{};
    MoveStatus    status_{MoveStatus::Idle};
    float         target_deg_{0.0F};
    std::uint32_t start_ms_{0U};
    std::uint32_t last_send_ms_{0U};
};

/// 由"当前累计角度 + 圈数"算出绝对目标，单位 deg。
[[nodiscard]] float target_turns(float current_deg, float turns) noexcept;

/// 按大端写入 32 位浮点（电调要求大端）。
void encode_be_f32(std::uint8_t* out, float value) noexcept;

/// 按大端读取 32 位浮点。
[[nodiscard]] float decode_be_f32(const std::uint8_t* in) noexcept;

/**
 * @brief 组装位置请求帧。
 * @param frame 至少 kRequestBytes 字节的输出缓冲。
 * @param position_deg 累计机械角度目标，deg。
 */
void build_position_request(std::uint8_t* frame, float position_deg) noexcept;

/// 组装速度请求帧；@p speed_rpm 为机械速度，rpm。
void build_speed_request(std::uint8_t* frame, float speed_rpm) noexcept;

/// 组装停机请求帧（模式字节为 Stop，其余为 0）。
void build_stop_request(std::uint8_t* frame) noexcept;

/**
 * @brief 解析响应帧。
 * @param data 接收到的负载，字节数须由 `HAL_FDCAN_DLC2Bytes()` 换算得到，不能直接传 DLC 枚举。
 * @param feedback 解析结果；仅在返回 true 时被写入。
 * @return 长度足够、模式字节合法且数值有限时返回 true。
 */
[[nodiscard]] bool parse_feedback(std::span<const std::uint8_t> data,
                                  Feedback&                      feedback) noexcept;

/// UART4：`set_position <deg>\r\n`，返回写入长度（不含结尾 NUL）。
std::size_t format_set_position(char* buf, std::size_t size, float position_deg) noexcept;

/// UART4：`stop\r\n`。
std::size_t format_stop(char* buf, std::size_t size) noexcept;

/// UART4：`clear_fault\r\n`，仅 Fault 状态可用。
std::size_t format_clear_fault(char* buf, std::size_t size) noexcept;

/// UART4：`get_position\r\n`，打开 1 kHz 位置回传。
std::size_t format_get_position(char* buf, std::size_t size) noexcept;

/// UART4：`get_config\r\n`，读取全部配置。
std::size_t format_get_config(char* buf, std::size_t size) noexcept;

/// UART4：`config_position_pid <kp> <ki> <kd> <outmax>\r\n`，outmax 单位 rpm，写 Flash。
std::size_t format_config_position_pid(char* buf, std::size_t size, float kp, float ki,
                                       float kd, float output_max_rpm) noexcept;

} // namespace gpmd
