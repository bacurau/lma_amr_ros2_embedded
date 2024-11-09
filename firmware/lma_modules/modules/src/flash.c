#include "flash.h"

// Required for the CMSIS modifiers
#include <main.h>

//
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>

#include "stm32h753xx.h"

// Flash data
// 2 MB divided into 2 banks of 1MB
// 32 bytes wide write.
// 128 KB sector erase
// 1, 2, 4 and 8 byte wide reads.

// HAL compatible enumeration.
enum FlashBank {
  kFlashBank1 = FLASH_BANK_1,
  kFlashBank2 = FLASH_BANK_2,
};

// Forward declaration of private functions
static enum FlashBank get_bank(uint8_t *address);
static enum FlashError flash_erase(enum FlashBank bank, uint32_t sector,
                                   uint32_t n_sectors);
static uint32_t GetSector(uint8_t const *const kpku8Address);

void Flash_Read_Data(uint32_t StartSectorAddress, uint32_t *RxBuf,
                     uint16_t numberofwords) {
  while (1) {
    *RxBuf = *(__IO uint32_t *)StartSectorAddress;
    StartSectorAddress += 4;
    RxBuf++;
    if (!(numberofwords--)) break;
  }
}

// Not ready to deal with rewriting code in flash.
uint32_t Flash_Write_Data(uint32_t tgt_addrs, uint32_t *src_addrs,
                          const uint16_t n_bytes) {
  // TODO remove, make return an error.
  // Guarantee alignment
  in_contract((uint32_t)tgt_addrs % 32 == 0);
  // Guarantee number of words is valid
  in_contract(n_bytes % 4 == 0);
  // Make sure that all targets are in the same bank
  in_contract(GetSector(tgt_addrs) == GetSector(tgt_addrs + n_bytes));
  // TODO check bounds to see if is in valid flash address.

  uint32_t n_words = n_bytes / 4;

  /* Unlock the Flash to enable the flash control register access *************/
  HAL_FLASH_Unlock();

  /* Erase the user Flash area */

  /* Get the number of sector to erase from 1st sector */

  uint32_t StartSector = GetSector(tgt_addrs);
  uint32_t EndSectorAddress = ((uint32_t)tgt_addrs) + n_bytes;
  uint32_t EndSector = GetSector(EndSectorAddress);
  flash_erase(get_bank(tgt_addrs), StartSector, (EndSector - StartSector) + 1);

  /* Program the user Flash area word by word
    (area defined by FLASH_USER_START_ADDR and FLASH_USER_END_ADDR)
    ***********/

  uint32_t u32_words_written = 0;
  while (u32_words_written < n_words) {
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, tgt_addrs,
                          (uint32_t)(&src_addrs[u32_words_written])) ==
        HAL_OK) {
      tgt_addrs += FLASH_WORD_SIZE_BYTES;
      u32_words_written += FLASH_WORD_SIZE_BYTES / 4;
    } else {
      /* Error occurred while writing data in Flash memory*/
      return HAL_FLASH_GetError();
    }
  }

  /* Lock the Flash to disable the flash control register access (recommended
     to protect the FLASH memory against possible unwanted operation) *********/
  HAL_FLASH_Lock();

  return 0;
}

void flash_test() {
  const uint32_t buff_size = 10;

  uint32_t buffer[buff_size];

  for (uint32_t i = 0; i < buff_size; i++) {
    buffer[i] = 0xabcdef00;
  }

  uint32_t data[] = {1, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
  volatile uint32_t cavalo;
  while (true) {
    uint32_t addrs = FLASH_BANK_2_ADDRS;
    uint32_t write_result = Flash_Write_Data(addrs, data, 3 * 4);
    if (write_result != HAL_FLASH_ERROR_NONE) {
      __asm("BKPT #0");
    }
    Flash_Read_Data(addrs, buffer, buff_size);
    cavalo = *((uint32_t *)(FLASH_BANK_2_ADDRS));
  }
}

// Private functions

static enum FlashError hal_error_to_module_error(uint32_t hal_error) {
  enum FlashError module_error = kFlashError_Ok;
  switch (hal_error) {
    case HAL_FLASH_ERROR_NONE:
      module_error = kFlashError_Ok;
      break;
    default:
      module_error = kFlashError_Unknown;
      break;
  }
  return module_error;
}

static enum FlashError flash_erase(enum FlashBank bank, uint32_t sector,
                                   uint32_t n_sectors) {
  FLASH_EraseInitTypeDef erase_config;
  uint32_t SECTORError;

  /* Fill EraseInit structure*/
  erase_config.TypeErase = FLASH_TYPEERASE_SECTORS;
  erase_config.VoltageRange = FLASH_VOLTAGE_RANGE_4;
  erase_config.Sector = sector;
  erase_config.NbSectors = n_sectors;
  erase_config.Banks = bank;

  if (HAL_FLASHEx_Erase(&erase_config, &SECTORError) != HAL_OK) {
    return hal_error_to_module_error(HAL_FLASH_GetError());
  }

  return kFlashError_Ok;
}

static enum FlashBank get_bank(uint8_t *address) {
  const uint32_t ku32Address = (uint32_t)address;

  in_contract(ku32Address >= FLASH_BANK_1_ADDRS &&
              ku32Address < FLASH_BANK_2_END_ADDRS);

  if (ku32Address >= FLASH_BANK_1_ADDRS && ku32Address < FLASH_BANK_2_ADDRS) {
    return kFlashBank1;
  } else if (ku32Address >= FLASH_BANK_2_ADDRS &&
             ku32Address < FLASH_BANK_2_END_ADDRS) {
    return kFlashBank2;
  } else {
    // Isn't in any bank, invalid address.
    // TODO handle error;
    assert(0);
  }
}

static uint32_t GetSector(uint8_t const *const kpku8Address) {
  const uint32_t ku32Address = (uint32_t)kpku8Address;

  in_contract(ku32Address >= FLASH_BANK_1_ADDRS &&
              ku32Address < FLASH_BANK_2_END_ADDRS);

  uint32_t u32FlashBankBase = 0;
  if (ku32Address >= FLASH_BANK_1_ADDRS && ku32Address < FLASH_BANK_2_ADDRS) {
    // Is in bank 1.
    u32FlashBankBase = FLASH_BANK_1_ADDRS;
  } else if (ku32Address >= FLASH_BANK_2_ADDRS &&
             ku32Address < FLASH_BANK_2_END_ADDRS) {
    // Is in bank 2.
    u32FlashBankBase = FLASH_BANK_2_ADDRS;
  } else {
    // Isn't in any bank, invalid address.
    // TODO handle error;
    assert(0);
  }

  const uint32_t u32Sector =
      (ku32Address - u32FlashBankBase) / FLASH_SECTOR_SIZE;

  out_contract(u32Sector < FLASH_SECTOR_TOTAL);

  return u32Sector;
}