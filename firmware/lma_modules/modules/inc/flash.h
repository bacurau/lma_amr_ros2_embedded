#pragma once

// For including the flash hal
#include <main.h>

// C standard library
#include <stdint.h>

// TODO define a flash address type
// TODO define a address type

// Constants
#define kFlashWordSizeBytes (FLASH_NB_32BITWORD_IN_FLASHWORD * sizeof(uint32_t))
#define kFlashSectorsPerBank (FLASH_SECTOR_TOTAL)
#define kFlashSectorSizeBytes (FLASH_SECTOR_SIZE)
#define kFlashBank1StartAddrs ((uint8_t *)FLASH_BANK1_BASE)
#define kFlashBank1EndAddrs \
  ((uint8_t *)(kFlashBank1StartAddrs + kFlashSectorsPerBank * kFlashSectorSizeBytes))
#define kFlashBank2StartAddrs ((uint8_t *)FLASH_BANK2_BASE)
#define kFlashBank2EndAddrs \
  ((uint8_t *)(kFlashBank2StartAddrs + kFlashSectorsPerBank * kFlashSectorSizeBytes))

// Enums
enum FlashError {
  kFlashError_Ok = 0,
  kFlashError_InvalidAddress,
  kFlashError_InvalidParameter,
  kFlashError_Unknown = -1,
};

// Public functions
enum FlashError flash_read_data(uint8_t *flash_address, uint8_t *dest_buffer, uint32_t n_bytes);

enum FlashError flash_write_data(uint8_t *flash_address, uint8_t *src_buffer, uint32_t n_bytes);

void flash_test();