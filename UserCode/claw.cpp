#include "claw.hpp"


namespace JoinClaw
{
osThreadId_t clawTaskHandle = nullptr;
uint32_t  lastFrameMs = 0;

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
        const uint32_t flags = osThreadFlagsWait(JoinClaw::kClawTriggerFlag, osFlagsWaitAny, 1U);
        const bool triggered = (flags & JoinClaw::kClawTriggerFlag) != 0U;
        
    }
}