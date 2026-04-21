/**
 * @file log_rtt.h
 * @author Leonardo Kenji Kobaicy
 * @brief This module is a thin wrapper for the RTT logging provided by the
 *        Segger library so it conforms to our log "API", as well as the place
 *        to do any configuration related to it.
 * @date 2026-04-19
 *
 * @details For better understanding of how RTT works, and how we can customize
 * it, there are a few useful references:
 * - https://kb.segger.com/RTT is a great reference from Segger for how RTT
 *   works and how to configure it.
 * - The readme from their library, found in the third party folder.
 *
 * @warning Note that to use RTT, a external program (debug adapter) is needed,
 * my personal (Kenji) recommendation is probe-rs, with the command:
 * ```
 * probe-rs attach firmware/Debug/firmware.elf --chip STM32H753ZI
 * ```
 * Instead of attach, run can be used for flashing as well, this command will
 * automatically pick up on RTT.
 * @warning Untested alternatives are:
 * - PyOCD made by ARM.
 * - System View by Segger.
 */

#pragma once

// This is to get access to the interrupt level that FreeRTOS uses, so we can
// estimate a good level for the RTT as well.
#include "FreeRTOS.h"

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

// Having the include at the end is weird, but since there is a need to
// implement some custom functions for ifndefs from the library before its
// included, this must be at the end of this header.
#include "RTT/RTT/SEGGER_RTT.h"

/**
 * @brief The init function of this module, must be called before any logging
 *        takes place.
 */
void log_rtt_init(void);

// Just a simple "wrapper" to follow the project naming standard.
#define log_rtt_printf(...) SEGGER_RTT_printf(0, __VA_ARGS__);
