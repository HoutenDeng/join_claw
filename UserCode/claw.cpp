#include "claw.hpp"


namespace JoinClaw
{
osThreadId_t clawTaskHandle = nullptr;
gpmd::Move     move;
gpmd::Feedback fb{};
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

        gpmd::Feedback newest;
        if (JoinClaw::takeFeedback(newest)) { JoinClaw::fb = newest; JoinClaw::lastFrameMs = HAL_GetTick(); }

        const bool fresh   = JoinClaw::lastFrameMs != 0U && (HAL_GetTick() - JoinClaw::lastFrameMs < 100U);
        const bool idle    = JoinClaw::move.status() != gpmd::MoveStatus::Moving;
        /*抓住块*/
        if (triggered && idle && fresh && JoinClaw::fb.mode != gpmd::Mode::Fault)
            JoinClaw::move.start(JoinClaw::fb.position_deg, +2.0f, HAL_GetTick());
        /*放下块*/
        if (JoinClaw::putFlag && idle && fresh && JoinClaw::fb.mode != gpmd::Mode::Fault)
            JoinClaw::move.start(JoinClaw::fb.position_deg, -2.0f, HAL_GetTick());


        /*持续性发送帧*/
        if (JoinClaw::move.poll(JoinClaw::fb, HAL_GetTick()) == gpmd::Action::SendTarget)
            JoinClaw::sendEscPosition(JoinClaw::move.target_deg());
        
    }
}