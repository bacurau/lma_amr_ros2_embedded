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

void mpmc_init(struct mpmc_t* mpmc, void* data);
enum mpmc_error_t mpmc_register_for_notification(struct mpmc_t* mpmc, mpmc_bitfield* out_bitfield);
enum mpmc_error_t mpmc_read_start(struct mpmc_t* mpmc, mpmc_bitfield bitfield, uint32_t timeout,
                                  void** const data);
enum mpmc_error_t mpmc_read_end(struct mpmc_t* mpmc);
enum mpmc_error_t mpmc_write_start(struct mpmc_t* mpmc, uint32_t timeout, void** const data);
enum mpmc_error_t mpmc_write_end(struct mpmc_t* mpmc);