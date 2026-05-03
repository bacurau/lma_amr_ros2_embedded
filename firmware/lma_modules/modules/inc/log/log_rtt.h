/**
 * @file log_rtt.h
 * @author Leonardo Kenji Kobaicy
 * @brief This module is a thin wrapper for the RTT logging provided by the
 *        Segger library so it conforms to our log "API".
 * @date 2026-04-19
 *
 * @details For better understanding of how RTT works, and how we can customize
 * it, there are a few useful references:
 * - https://kb.segger.com/RTT is a great reference from Segger for how RTT
 *   works and how to configure it.
 * - The readme from their library, found in the third party folder.
 *
 * @details The configurations for RTT are defined in the header
 * `log_rtt_config.h`.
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

// Adding this include, so any files using the logging API do not need to do it
// explicitly.
#include "RTT/RTT/SEGGER_RTT.h" // IWYU pragma: export

/**
 * @brief The init function of this module, must be called before any logging
 *        takes place.
 */
void log_rtt_init(void);

// Just a simple "wrapper" to follow the project naming standard.
#define log_rtt_printf(...) SEGGER_RTT_printf(0, __VA_ARGS__);
