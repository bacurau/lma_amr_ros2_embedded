/**
 * @file ansi_codes.h
 * @author Leonardo Kenji Kobaicy
 * @brief A file containing macros for ANSI escape sequences for formatting
 *        texts on compatible terminals.
 * @date 2026-04-19
 */
#pragma once

/**
 * @brief Macro for generating an ANSI scape sequence (\033[Xm), where X are
 *        the parameters.
 * @param SEQUENCE: Is string literal of semicolon separated parameters.
 */
#define ANSI_ESCAPE(SEQUENCE) "\033[" SEQUENCE "m"

#define ANSI_RESET "0"

// ANSI Color Codes:
// Macros for defining foreground colors (text).
#define ANSI_COLOR_BLACK   "30"
#define ANSI_COLOR_RED     "31"
#define ANSI_COLOR_GREEN   "32"
#define ANSI_COLOR_YELLOW  "33"
#define ANSI_COLOR_BLUE    "34"
#define ANSI_COLOR_MAGENTA "35"
#define ANSI_COLOR_CYAN    "36"
#define ANSI_COLOR_WHITE   "37"
#define ANSI_COLOR_DEFAULT "39"
