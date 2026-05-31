/**
 * @file    log.h
 * @brief   A header containing most definitions of the logging
 *          functions/macros.
 * @author  Leonardo Kenji Kobaicy
 * @date    2026-04-13
 *
 * This module takes heavy inspiration on the ESP HAL from Espressif.
 *
 * @details Most of the customization for the logging is defined on the MACRO
 * LOG_COMMON_FUNCTION by the inclusion of the log functions defined in the log
 * submodules identified as log_x.c files, where x is the "flavor" of logging.
 * @warning !!! Note that the user MUST read the documentation of each log
 *          implementation to understand what are the upsides and
 *          downsides/consequences of using each implementation, as they might
 *          not be obvious, such as but not limited to increasing in latency,
 *          ease of use, usability in critical sections or interrupts, memory
 *          usage (RAM and FLASH), limitation of build mode, etc...
 * @note Each flavor of log implementation should also document how they are
 *       read, as some might require external tools such as - uROS - Debugger
 *       adapter (e.g., probe-rs) - STM32CubeIDE
 *
 * @section usage Usage
 *
 * Before any logging takes place, the function log_init must be called.
 * @note This means that very early initialization code might not be able to do
 *       any logging.
 *
 * For logging, one of the function LOG_X must be called, where X can be
 * `VERBOSE`, `DEBUG`, `INFO`, `WARNING` or `ERROR`. The signature of these
 * functions is:
 *
 * ```
 * void LOG_X(const strict char* tag, const strict char* fmt_string, ...)
 * ```
 * @param tag: Null terminated string. This is an identifier, for each module
 *             one constant tag can be used for pointing where the log message
 *             came from, like declaring const char[] TAG = "LED"; in the start
 *             of a led.c file. See any module with logging for a more concrete
 *             example.
 * @param  fmt_string: Null terminated string. Same as a printf function, but
 *                     the underlying flavor of log might choose to ignore
 *                     this.
 * @param ...: var args. Same as a printf function, but the underlying flavor
 *             of log might choose to ignore this.
 *
 * @warning !!! Do not call LOG functions inside ISRs. TODO explain this
 * better.
 *
 * @subsection log_level Log Level
 *
 * The purpose of the log levels is to allow some control of what kind of
 * messages will be displayed, this is intended as permanent infrastructure
 * (aka not printfs that will be inserted and removed for debugging), since we
 * can configure what level and which module will output messages, this allows
 * full instrumentation of the code without affecting log readability and
 * timing of the system by enabling higher levels on specific modules and
 * keeping the rest at a sane level. The available levels are:
 * - VERBOSE: For very common events, and used for tracing, will probably spam
 *            the log.
 * - DEBUG: Used in debugging of a module, normally only useful for
 *          troubleshooting, something, otherwise mostly noise.
 * - INFO: For common events that might be of interest for logging, like
 *         peripheral registering initialization of a peripheral or tasks.
 * - WARNING: For unexpected events, this probably requires attention from the
 *            programmer, but the system can continue execution.
 * - ERROR: For actual errors, this means that the program found something that
 *          it can't deal or recover, this is not necessarily fatal (we have a
 *          different module for dealing with fatal errors this in this project
 *          due to safety requirements).
 *
 * Log calls that are "weaker" (VERBOSE is weaker than DEBUG, that in turn is
 * weaker than INFO and so on) than the current log level won't be compiled
 * into the code (so don't worry about "spamming" the higher level messages
 * where appropriate).
 * @subsubsection configuring_log_level Configuring log level
 *
 * There are two main ways to configure the log level:
 * - GLOBAL_LOG_LEVEL will be the level for every log call by default (It has a
 *     sane default of warning, as anything higher would pollute the log)
 * - CURRENT_LOG_LEVEL allows changing the log level of a translation unit (aka
 *     a .c file) (If not defined it defaults to the global logging level).
 *     E.g. if you want to get more info on a module foo, but does not want to
 *     get more unecessary messages from other modules you can locally increase
 *     the loging level of only foo. To configure the local log level simply
 *     add `#define CURRENT_LOG_LEVEL X` where X is the log level you want for
 *     the module.
 * @attention !!! The define should appear BEFORE the #include "log.h" line,
 *            otherwise it will be ignored. This local customization will
 *            probably only be used during a debugging section and won't reach
 *            git (hopefully).
 * @warning !!! It is recommended for the log include to be the first one to
 *          avoid any unexpected pre processor shenanigans, as well as only
 *          including the log.h inside a source file (.c), if you still decide
 *          to include it in a header (.h), you must understand how the
 *          preprocessor works and how it will affect each translation unit, so
 *          BE CAREFUL if doing so.
 *
 * @subsection log_customization Log Customization
 *
 * Some pieces of the logging string can be disabled, being the color, tag,
 * acronym and timestamp, each being disabled by a USE_X define being set to 0,
 * by default all this features are enabled. Anything above this that isn't in
 * the format string plus varargs requires edits to the source code.
 */

#pragma once

// lma modules
#include "ansi_escape_sequences.h"
#include "log/log_rtt.h"

// C Standard library
#include <inttypes.h>
#include <stddef.h>
#include <stdint.h>

// STM HAL
// For time-stamping:
#include "stm32h7xx_hal.h"  // IWYU pragma: export

/**
 * @brief This define represents the GLOBAL LOG LEVEL, and can be locally
 *        overriden by changing CURRENT_LOG_LEVEL. See this module
 *        documentation for a more thorough explanation.
 */
#ifndef GLOBAL_LOG_LEVEL
#define GLOBAL_LOG_LEVEL LOG_LEVEL_WARNING
#endif  // !GLOBAL_LOG_LEVEL

/**
 * @brief This define represents local log level, if not defined, it will
 *        default to the global log level. Can be locally overriden for more
 *        granular logging of some sections. See this module documentation for
 *        a more thorough explanation.
 */
#ifndef CURRENT_LOG_LEVEL
#define CURRENT_LOG_LEVEL GLOBAL_LOG_LEVEL
#endif  // !CURRENT_LOG_LEVEL

/**
 * @brief This define toggles if the log will output with colors.
 */
#ifndef LOG_USE_COLOR
#define LOG_USE_COLOR 1
#endif  // !LOG_USE_COLOR

/**
 * @brief This define toggles if the log will output a acronym letter for its
 *        level.
 */
#ifndef LOG_USE_ACRONYM
#define LOG_USE_ACRONYM 1
#endif  // !LOG_USE_ACRONYM

/**
 * @brief This define toggles if the log will output with a timestamp.
 */
#ifndef LOG_USE_TIMESTAMP
#define LOG_USE_TIMESTAMP 1
#endif  // !LOG_USE_TIMESTAMP

/**
 * @brief This define toggles if the log will output with the tag from the
 *        module that called it.
 */
#ifndef LOG_USE_TAG
#define LOG_USE_TAG 1
#endif  // !LOG_USE_TAG

/**
 * @brief Calls the init function of each of the enabled log flavors.
 */
void log_init(void);

/**
 * @brief This is the "function" that is called by every logging MACRO, you can
 *        edit it to change how it will behave, mostly by changing what
 *        interfaces will be used for logging.
 *
 * Some reasons of why this is implemented as a MACRO:
 * * It allows the use of some special symbols that can be useful for debug
 *   such as __LINE__, __FILE__ and __function__ (non C99 compliant).
 * * It "simplifies" the use variadic arguments.
 * * It allows the use of concatenation of string literals, which save some
 *   processing power and RAM usage when composing strings together. E.g. in C,
 *   if you write "a" "b" in the source code, the compiler will "see" it as
 *   "ab".
 *
 * Note that in the parameters, some are described as string literals, this is
 * required due the explanation above, so a char* will not work in this case.
 *
 * Some of this arguments can have their output disabled, but they are still
 * required in the syntax. See #LOG_COMMON_PRINTF_ARGUMENT.
 *
 * @param [in] LOG_LEVEL_ACRONYM: string literal. This argument is
 *                                automatically passed by the LOG_X functions.
 *                                Can be used as a simple representation of the
 *                                log level of the message.
 * @param [in] COLOR: string literal. This argument is automatically passed by
 *                    the LOG_X functions.
 *                    Is a color code for an ANSI escape sequence, most useful
 *                    colors are already defined in the colors header.
 * @param [in] TAG: const char*. It's a tag that can be defined in each module
 *                  that logs something. Useful for identifying from where the
 *                  message came when viewing logs.
 * @param [in] string: string literal. This is the format string passed by the
 *                     user. Most probably will be handled as the same as the
 *                     printf family of functions, although it may be passed
 *                     literally for simpler implementations of logs.
 * @param [in] va_args: ..., These are the variadic arguments passed by the
 *                      user. Should follow the convention of the printf family
 *                      functions, although it may be ignored for simpler
 *                      implementations of logs.
 */
#define LOG_COMMON_FUNCTION(LOG_LEVEL_ACRONYM, COLOR, TAG, string, ...)                                  \
  do {                                                                                                   \
    log_rtt_printf(                                                                                      \
        LOG_COMMON_PRINTF_ARGUMENT(LOG_LEVEL_ACRONYM, COLOR, LOG_GET_TIME(), TAG, string, __VA_ARGS__)); \
  } while (0)

/**
 * @brief This is simply a helper to avoid repetition. It provides a "standard"
 * format for the log messages but can be altered if needed.
 *
 * This function mostly do the trick of concatenating string literals to do
 * some of the "heavy lifting" of building the format string where possible.
 * Currently it generates a message in the following format:
 * "<COLOR_START> <LOG_LEVEL_ACRONYM> [<TIMESTAMP>] <TAG> <FORMAT_STRING>;
 * <COLOR_END> \n"
 *
 * Most of the arguments are self explanatory as they are simply parts of a
 * string, but for some context of how they are used or generated see
 * #LOG_COMMON_FUNCTION.
 *
 * @param [in] LOG_LEVEL_ACRONYM: string literal. Can be disabled via a define
 *                                : TODO
 * @param [in] COLOR: string literal. Can be disabled via a define: TODO
 * @param [in] TIMESTAMP: uint32_t. Can be disabled via a define: TODO
 * @param [in] TAG: const char*. Can be disabled via a define: TODO
 * @param [in] string: string literal.
 * @param [in] va_args: ..., These are the variadic arguments.
 */
#define LOG_COMMON_PRINTF_ARGUMENT(LOG_LEVEL_ACRONYM, COLOR, TIMESTAMP, TAG, string, ...) \
  LOG_COLOR(COLOR)                                                                        \
  LOG_ACRONYM_FMT(LOG_LEVEL_ACRONYM)                                                      \
  LOG_TIMESTAMP_FMT LOG_TAG_FMT string ";" LOG_COLOR_RESET "\n",                          \
      LOG_TIMESTAMP_ARG(TIMESTAMP) LOG_TAG_ARG(TAG) __VA_ARGS__

#if (LOG_USE_COLOR == 1)
#define LOG_COLOR(COLOR) ANSI_ESCAPE(COLOR)
#define LOG_COLOR_RESET  ANSI_ESCAPE(ANSI_RESET)
#else
#define LOG_COLOR(COLOR)
#define LOG_COLOR_RESET
#endif

#if (LOG_USE_ACRONYM == 1)
#define LOG_ACRONYM_FMT(ACRONYM) ACRONYM
#else
#define LOG_ACRONYM_ARG(ACRONYM)
#endif

#if (LOG_USE_TIMESTAMP == 1)
#define LOG_TIMESTAMP_FMT            "[%" PRIu32 "]"
#define LOG_TIMESTAMP_ARG(TIMESTAMP) TIMESTAMP,
#else
#define LOG_TIMESTAMP_FMT ""
#define LOG_TIMESTAMP_ARG(TIMESTAMP)
#endif

#if (LOG_USE_TAG == 1)
#define LOG_TAG_FMT      " %s: "
#define LOG_TAG_ARG(TAG) TAG,
#else
#define LOG_TAG_FMT ""
#define LOG_TAG_ARG(TAG)
#endif

// #define LOG_GET_TIME() (uint32_t)time(NULL)
#define LOG_GET_TIME() (uint32_t)HAL_GetTick()

// Library code

// I whish this was an enum, but for the comparisons in the macro it needs to be
// defines.
#define LOG_LEVEL_NONE    0
#define LOG_LEVEL_ERROR   1
#define LOG_LEVEL_WARNING 2
#define LOG_LEVEL_INFO    3
#define LOG_LEVEL_DEBUG   4
#define LOG_LEVEL_VERBOSE 5
#define LOG_LEVEL_ALL     6

/**
 * @brief Just a MACRO to signal that this LOG_LEVEL is not being compiled.
 *
 */
#define NO_LOG

// The MACROS bellow all follow the same pattern, its a LOG_X, where X is the
// LOG_LEVEL, and they are either "wired" to call LOG_COMMON_FUNCTION, or
// NO_LOG if the CURRENT_LOG_LEVEL is bigger than the function level.
// All of them follow a simillar calling convention to printf, with a added
// argument as the first parameter for displaying where the log came from.

#if (CURRENT_LOG_LEVEL >= LOG_LEVEL_VERBOSE)
#define LOG_VERBOSE(TAG, string, ...) LOG_COMMON_FUNCTION("V", ANSI_RESET, TAG, string, __VA_ARGS__)
#else
#define LOG_VERBOSE(TAG, string, ...) NO_LOG
#endif

#if (CURRENT_LOG_LEVEL >= LOG_LEVEL_DEBUG)
#define LOG_DEBUG(TAG, string, ...) LOG_COMMON_FUNCTION("D", ANSI_RESET, TAG, string, __VA_ARGS__)
#else
#define LOG_DEBUG(TAG, string, ...) NO_LOG
#endif

#if (CURRENT_LOG_LEVEL >= LOG_LEVEL_INFO)
#define LOG_INFO(TAG, string, ...) LOG_COMMON_FUNCTION("I", ANSI_COLOR_GREEN, TAG, string, __VA_ARGS__)
#else
#define LOG_INFO(TAG, string, ...) NO_LOG
#endif

#if (CURRENT_LOG_LEVEL >= LOG_LEVEL_WARNING)
#define LOG_WARNING(TAG, string, ...) LOG_COMMON_FUNCTION("W", ANSI_COLOR_YELLOW, TAG, string, __VA_ARGS__)
#else
#define LOG_WARNING(TAG, string, ...) NO_LOG
#endif

#if (CURRENT_LOG_LEVEL >= LOG_LEVEL_ERROR)
#define LOG_ERROR(TAG, string, ...) LOG_COMMON_FUNCTION("E", ANSI_COLOR_RED, TAG, string, __VA_ARGS__)
#else
#define LOG_ERROR(TAG, string, ...) NO_LOG
#endif
