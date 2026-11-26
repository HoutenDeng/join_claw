#include "claw.hpp"
#include "cmsis_os2.h"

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
        const uint32_t flags =
            osThreadFlagsWait(JoinClaw::kClawTriggerFlag, osFlagsWaitAny, osWaitForever);

        
        
    }
}