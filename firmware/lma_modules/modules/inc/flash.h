#pragma once

// For including the flash hal
#include <main.h>

// C standard library
#include <stdint.h>

// TODO move to separate file
#define in_contract(x) assert(x)
#define out_contract(x) assert(x)
#define min(a, b) ((a) < (b) ? (a) : (b))

// TODO VERY IMPORTANT
// datasheet pg 25
// 32
#define kFlashWordSizeBytes (FLASH_NB_32BITWORD_IN_FLASHWORD * sizeof(uint32_t))

#define kFlashSectorsPerBank (FLASH_SECTOR_TOTAL)
#define kFlashSectorSizeBytes (FLASH_SECTOR_SIZE)

#define kFlashBank1Addrs ((uint8_t *)FLASH_BANK1_BASE)
#define kFlashBank2Addrs ((uint8_t *)FLASH_BANK2_BASE)
#define kFlashBank2EndAddrs \
  ((uint8_t *)(kFlashBank2Addrs + kFlashSectorsPerBank * kFlashSectorSizeBytes))

enum FlashError {
  kFlashError_Ok = 0,
  kFlashError_Unknown = -1,
};

void Flash_Read_Data(uint8_t *StartSectorAddress, uint8_t *RxBuf,
                     uint32_t numberofwords);

enum FlashError Flash_Write_Data(uint8_t *tgt_addrs, uint8_t *src_addrs,
                                 uint32_t n_bytes);

void flash_test();