#include "claw.hpp"

namespace JoinClaw
{
osThreadId_t clawTaskHandle = nullptr;

void notifyClawTrigger()
{
    if (clawTaskHandle != nullptr)
        osThreadFlagsSet(clawTaskHandle, kClawTriggerFlag);
}
} // namespace JoinClaw

extern "C" void ClawTask(void* argument)
{
    for (;;)
    {
        // 等待"触发"，最多等 1 tick（你的 tick=1 kHz，即 1 ms）
        const std::uint32_t flags =
            osThreadFlagsWait(JoinClaw::kClawTriggerFlag, osFlagsWaitAny, 1U);

        const bool triggered = (flags & JoinClaw::kClawTriggerFlag) != 0U;
        // triggered == true  → 光电门来了一个新边沿，这里判断能否进入 Closing
        // 每 1 ms 都会走到这里 → 推进状态机、重发目标、判到位/夹持
    }
}