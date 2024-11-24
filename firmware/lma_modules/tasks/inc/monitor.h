#pragma once

// C standard library
#include <stdint.h>

typedef uint32_t monitor_id_t;

monitor_id_t subscribe(uint32_t period_ticks);
void loop_start(monitor_id_t id);
void loop_end(monitor_id_t id);