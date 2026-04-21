/**
 * @file lma_main.h
 * @author Leonardo Kenji Kobaicy
 * @brief This module only exists for separating our "main" code from the auto
 *        generated files from STM32CubeIDE.
 * @date 2026-04-19
 *
 * @details It mostly consists of inits that normally would be placed on the
 *          main of a embedded project. Note that there is no replacement for
 *          an actual main function since this project uses FreeRTOS and the
 *          auto generated main starts the scheduler for us.
 *
 */

#pragma once

/**
 * @brief This contains all the initialization required by our modules. It is
 *        called after all the peripherals and HAL have been initialized.
 *
 */
void lma_main_init(void);