/**
 * @file log_rtt_config.h
 * @author Leonardo Kenji Kobaicy
 * @brief This header is exists only as a more convenient way of changing the
 *        configuration of RTT.
 * @date 2026-05-03
 *
 * @details See the `log_rtt.h` header for more explanation and references of
 *          RTT.
 */
#pragma once

// This is to get access to the interrupt level that FreeRTOS uses, so we can
// estimate a good level for the RTT as well.
#include "FreeRTOS.h"  // IWYU pragma: keep

// We only use it for logging, so no need to add unnecessary buffers.
#define SEGGER_RTT_MAX_NUM_UP_BUFFERS   (1)  // The buffer for logging.
#define SEGGER_RTT_MAX_NUM_DOWN_BUFFERS (0)  // We do not expect data from the host.

// Try to output as much as possible, even if there is no space, but do not
// block.
#define SEGGER_RTT_MODE_DEFAULT SEGGER_RTT_MODE_NO_BLOCK_TRIM

// There are some configurations that the defaults are sufficient, so they
// won't be cited here.

// Using the same max interrupt level as the one defined for FreeRTOS seems
// like a good default, as it won't have it shouldn't have any conflict with
// FreeRTOS APIs.
#define SEGGER_RTT_MAX_INTERRUPT_PRIORITY configMAX_SYSCALL_INTERRUPT_PRIORITY

// Not implementing SEGGER_RTT_LOCK nor SEGGER_RTT_UNLOCK as the default
// implementation that they have seem sufficient for locking the RTOS.
