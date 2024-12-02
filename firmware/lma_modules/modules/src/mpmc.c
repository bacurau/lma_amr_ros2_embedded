#include <assert.h>

#include "cmsis_os2.h"
#include "utils.h"

//
#include "mpmc.h"

void mpmc_init(struct mpmc_t* mpmc, void* data) {
  mpmc->data = data;
  mpmc->number_of_registered_tasks = 0;
  mpmc->registered_bitfields = 0;
  mpmc->mutex = osMutexNew(NULL);
  assert(mpmc->mutex != NULL);
  mpmc->evt_id = osEventFlagsNew(NULL);
  assert(mpmc->evt_id != NULL);
  mpmc->configured = true;
}

enum mpmc_error_t mpmc_register_for_notification(struct mpmc_t* mpmc, mpmc_bitfield* out_bitfield) {
  osKernelLock();
  assert(mpmc->configured);
  // TODO remove this magic number
  // Its 31 since this is the maximum amount available for event flags, as the msb is used for error
  // signaling.
  in_contract(mpmc->number_of_registered_tasks < 31, MPMC_TODO);

  *out_bitfield = 1 << mpmc->number_of_registered_tasks;
  mpmc->number_of_registered_tasks += 1;
  mpmc->registered_bitfields |= *out_bitfield;
  osKernelUnlock();
  return MPMC_OK;
}

// Due the use of a mutex, it can't be used inside a ISR.
enum mpmc_error_t mpmc_read_start(struct mpmc_t* mpmc, mpmc_bitfield bitfield, uint32_t timeout,
                                  void** const data) {
  enum mpmc_error_t err = MPMC_OK;

  const uint32_t tic = osKernelGetTickCount();
  int32_t flags = osEventFlagsWait(mpmc->evt_id, bitfield, osFlagsNoClear, timeout);

  // The Cmsis OS API uses the MSB for signaling an error condition.
  if (flags < 0) {
    // Taken from their API:
    // osFlagsErrorUnknown:   unspecified error.
    // osFlagsErrorTimeout:   awaited flags have not been set in the given time.
    // osFlagsErrorResource:  awaited flags have not been set when no timeout was specified.
    // osFlagsErrorParameter: parameter ef_id does not identify a valid event flags object or flags has
    //                        highest bit set.
    switch (flags) {
      case osFlagsErrorTimeout:
        err = MPMC_TIMEOUT;
      case osFlagsErrorResource:
        if (timeout == 0)
          err = MPMC_TIMEOUT;
        else
          err = MPMC_UNKNOWN;
        break;
      case osFlagsErrorParameter:  // Fall trough
      case osFlagsErrorUnknown:    // Fall trough
      default:
        err = MPMC_UNKNOWN;
    }
  }

  if (err != MPMC_OK) {
    return err;
  }

  flags = osEventFlagsClear(mpmc->evt_id, bitfield);
  if (flags < 0) {
    // There is meaninfull error code for flags clear.
    return MPMC_UNKNOWN;
  }

  // Every other flag that isn't the one who was being waited.
  const uint32_t other_flags = flags & ~bitfield;
  osEventFlagsSet(mpmc->evt_id, other_flags);

  // Aquire the mutex
  const uint32_t toc = osKernelGetTickCount();
  const uint32_t cmsis_err = osMutexAcquire(mpmc->mutex, timeout - (toc - tic));
  // osOK: the mutex has been obtained.
  // osErrorTimeout: the mutex could not be obtained in the given time.
  // osErrorResource: the mutex could not be obtained when no timeout was specified.
  // osErrorParameter: parameter mutex_id is NULL or invalid.
  // osErrorISR: cannot be called from interrupt service routines.

  switch (cmsis_err) {
    case osOK:
      // Do nothing
      break;
    case osErrorTimeout:  // Fall trough
    case osErrorResource:
      err = MPMC_TIMEOUT;
      break;
    case osErrorParameter:
      err = MPMC_UNKNOWN;
      break;
    case osErrorISR:
      err = MPMC_ISR;
      break;
  }

  if (err == MPMC_OK) {
    *data = mpmc->data;
  }
  return err;
}

enum mpmc_error_t mpmc_read_end(struct mpmc_t* mpmc) {
  // osOK:             the mutex has been correctly released.
  // osErrorResource:  the mutex could not be released (mutex was not acquired or running thread is not the
  //                   owner).
  // osErrorParameter: parameter mutex_id is NULL or invalid. osErrorISR: osMutexRelease cannot be
  //                   called from interrupt service routines.
  enum mpmc_error_t err = MPMC_OK;
  uint32_t cmsis_err = osMutexRelease(mpmc->mutex);
  switch (cmsis_err) {
    case osOK:
      err = MPMC_OK;
      break;
    case osErrorResource:
      err = MPMC_INCONSITENT;
      break;
    case osErrorParameter:
      if (mpmc->mutex != NULL) {
        err = MPMC_ISR;
      } else {
        err = MPMC_UNKNOWN;
      }
      break;
    default:
      err = MPMC_UNKNOWN;
      break;
  }
  return err;
}

enum mpmc_error_t mpmc_write_start(struct mpmc_t* mpmc, uint32_t timeout, void** const data) {
  enum mpmc_error_t err;
  const uint32_t cmsis_err = osMutexAcquire(mpmc->mutex, timeout);
  // osOK: the mutex has been obtained.
  // osErrorTimeout: the mutex could not be obtained in the given time.
  // osErrorResource: the mutex could not be obtained when no timeout was specified.
  // osErrorParameter: parameter mutex_id is NULL or invalid.
  // osErrorISR: cannot be called from interrupt service routines.

  switch (cmsis_err) {
    case osOK:
      err = MPMC_OK;
      break;
    case osErrorTimeout:  // Fall trough
    case osErrorResource:
      err = MPMC_TIMEOUT;
      break;
    case osErrorParameter:
      err = MPMC_UNKNOWN;
      break;
    case osErrorISR:
      err = MPMC_ISR;
      break;
  }

  if (err == MPMC_OK) {
    *data = mpmc->data;
  }

  return err;
}

enum mpmc_error_t mpmc_write_end(struct mpmc_t* mpmc) {
  // Notify all tasks that registered that new data is available.
  osEventFlagsSet(mpmc->evt_id, mpmc->registered_bitfields);
  // Same behaviour as a end read
  return mpmc_read_end(mpmc);
}
