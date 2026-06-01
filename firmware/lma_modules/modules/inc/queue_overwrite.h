/**
 * @file    queue_overwrite.h
 * @brief   This module extends the CMSIS queue with a method that allows it to
 *          overwrite old data.
 * @author  Leonardo Kenji Kobaicy
 * @date 2026-05-30
 *
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "cmsis_os2.h"

/**
 * @brief This method will write data to a queue, if the queue is full, it will
 *        drop the newest item. This function is ISR safe. Note that this
 *        function can be in a critical section for the period of a queue read
 *        plus a queue write.
 *
 * @param[in] mq_id The CMSIS queue.
 * @param[in] data Pointer to the data to be written, can't be null.
 * @param[out] drop_scratch_space_ptr Pointer to a scratch space, it must have
 *               the same size as the data of the queue, can't be null this is
 *               necessary for draining the queue if full. If a item is
 *               dropped, its contents will be there.
 * @param[out] overwritten_ptr If not null will indicate if a item was dropped
 *               and drop_scratch_space_ptr was populated.
 * @return osStatus_t osOk if there was no problem.
 */
osStatus_t queue_overwrite_write(osMessageQueueId_t mq_id, void *const data, void *drop_scratch_space_ptr,
                                 bool *overwritten_ptr);
