#pragma once

#include "flash.h"

#define fatal_error()   \
  do {                  \
    __asm__("BKPT #0"); \
  } while (0)
