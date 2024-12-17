#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "cmsis_os2.h"

typedef uint32_t mpmc_bitfield;

struct mpmc_t {
  bool configured;
  uint8_t number_of_registered_tasks;
  uint32_t registered_bitfields;
  void* data;
  osEventFlagsId_t evt_id;
  osMutexId_t mutex;
};

enum mpmc_error_t {
  MPMC_OK,
  MPMC_TIMEOUT,
  MPMC_UNKNOWN,
  MPMC_ISR,
  MPMC_TODO,
  MPMC_INCONSITENT,
};

/**
 * @brief Initializes a mpmc, it will crash if fails to allocate memory.
 *
 * @param mpmc pointer to the mpmc that will be initialized, must not be NULL.
 * @param data pointer to the data that will act as the mpmc buffer.
 */
void mpmc_init(struct mpmc_t* mpmc, void* data);

/**
 * @brief Register a task for notification. Any task that want to be able to
 *        wait for a read in a mpmc must first register into it using this
 *        function.
 *
 * @param mpmc Pointer to the mpmc that the task wants to register into it.
 * @param out_bitfield Pointer to the bitfield that will be used for reading
 *                     from the mpmc.
 * @return enum mpmc_error_t Result of the operation.
 */
enum mpmc_error_t mpmc_register_for_notification(struct mpmc_t* mpmc, mpmc_bitfield* out_bitfield);

/**
 * @brief Wait for data to be available in the mpmc.
 *
 * @param mpmc pointer to the mpmc that will be waited upon.
 * @param bitfield The value obtained from the mpmc_register_for_notification
 *                 function that the current task called.
 * @param timeout Timout in system ticks.
 * @param data out parameter, this will be overwriten with the value of the
 *             buffer for read.
 * @return enum mpmc_error_t Result of the operation
 */
enum mpmc_error_t mpmc_read_start(struct mpmc_t* mpmc, mpmc_bitfield bitfield, uint32_t timeout,
                                  void** const data);

/**
 * @brief Ends a read started from the task. It must be called after every
 *        read, otherwise the mpmc will not be available anymore.
 *
 * @param mpmc pointer to the mpmc.
 * @return enum mpmc_error_t Result of the operation.
 */
enum mpmc_error_t mpmc_read_end(struct mpmc_t* mpmc);

/**
 * @brief Start a write into a mpmc.
 *
 * @param mpmc pointer to the mpmc that will be written to.
 * @param timeout Timeout in system ticks.
 * @param data out parameter, this will be overwriten with the value of the
 *             buffer for writing.
 * @return enum mpmc_error_t Result of the operation.
 */
enum mpmc_error_t mpmc_write_start(struct mpmc_t* mpmc, uint32_t timeout, void** const data);

/**
 * @brief Ends a write started from the task. It must be called after every
 *        read, otherwise the mpmc will not be available anymore.
 * 
 * @param mpmc pointer to the mpmc.
 * @return enum mpmc_error_t Result of the operation.
 */
enum mpmc_error_t mpmc_write_end(struct mpmc_t* mpmc);