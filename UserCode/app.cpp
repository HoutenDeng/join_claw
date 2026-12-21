#include "cmsis_os2.h"
#include "driverboard.hpp"
#include "fdcan.h"
#include "main.h"

namespace join_claw
{
namespace
{
bsp::can::Can pneumatic_bus{hfdcan2};
DriverBoard pneumatic{pneumatic_bus};
} // namespace
} // namespace join_claw

extern "C" void Init(void*)
{
    using join_claw::pneumatic;
    if (!pneumatic.start())
    {
        Error_Handler();
        return;
    }

    // 等待首帧获取实际电平。上电时已遮挡不算上升沿。
    while (pneumatic.receivedFrames() == 0U)
        osDelay(1);

    constexpr std::uint32_t kGate = 8U; // 光电门 8，输出仍为通道 1
    bool last = pneumatic.getInput(kGate);
    bool output_high = false; // 1 号输出初始为低，第一次触发切到高
    bool pending = true;

    for (;;)
    {
        const bool now = pneumatic.getInput(kGate);
        if (now && !last)
        {
            output_high = !output_high;
            pending = true;
        }
        last = now;

        if (pending)
        {
            // 0x100 同时控制 8 路，保留 2～8 路回读状态，只修改 bit0。
            const auto others = pneumatic.getOutputStates() & 0xFEU;
            const auto mask = static_cast<std::uint8_t>(others | (output_high ? 1U : 0U));
            pending = !pneumatic.setOutputs(mask); // 未受理时重试，不重复翻转
        }
        osDelay(1);
    }
}
