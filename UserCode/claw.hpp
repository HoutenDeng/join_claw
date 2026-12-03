#pragma once
#include <cstdint>
#include "cmsis_os2.h"
#include "main.h"


namespace JoinClaw
{
extern osThreadId_t           clawTaskHandle;
inline constexpr uint32_t     kClawTriggerFlag = 1U << 0U;
inline constexpr uint32_t     kEscId           = 0U;
inline bool putFlag = false;

/// 可在中断上下文调用
void notifyClawTrigger();
} // namespace JoinClaw

extern "C" void ClawTask(void* argument);