#pragma once

// For including the flash hal
#include <main.h>

// C standard library
#include <stdint.h>

// TODO move to separate file
#define in_contract(x) assert(x)
#define out_contract(x) assert(x)

// TODO VERY IMPORTANT
// datasheet pg 25
// 32
#define FLASH_WORD_SIZE_BYTES \
  (FLASH_NB_32BITWORD_IN_FLASHWORD * sizeof(uint32_t))

#define FLASH_BANK_1_ADDRS (FLASH_BANK1_BASE)
#define FLASH_BANK_2_ADDRS (FLASH_BANK2_BASE)
#define FLASH_BANK_2_END_ADDRS \
  (FLASH_BANK2_BASE + FLASH_SECTOR_TOTAL * FLASH_SECTOR_SIZE)
// #define FLASH_BANK_2_END_ADDRS (FLASH_END + 1)
// TODO test define end addrs with FLASH_BANK_SIZE

// uint32_t a = FLASH_WORD_SIZE_BYTES;

enum FlashError {
  kFlashError_Ok = 0,
  kFlashError_Unknown = -1,
};

void Flash_Read_Data(uint32_t StartSectorAddress, uint32_t *RxBuf,
                     uint16_t numberofwords);

uint32_t Flash_Write_Data(uint32_t StartSectorAddress, uint32_t *Data,
                          uint16_t numberofwords);

void flash_test();