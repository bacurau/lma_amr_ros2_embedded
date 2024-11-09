#include "flash.h"

// Required for the CMSIS modifiers
#include <main.h>

//
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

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
static enum FlashError hal_error_to_module_error(uint32_t hal_error);
static enum FlashBank get_address_bank(uint8_t *address);
static enum FlashError flash_erase(enum FlashBank bank, uint32_t sector,
                                   uint32_t n_sectors);
static uint32_t get_address_sector(uint8_t const *const kpku8Address);
static uint8_t *get_sector_start_address(enum FlashBank bank, uint32_t sector);

// TODO change names to make sense
void Flash_Read_Data(uint8_t *StartSectorAddress, uint8_t *RxBuf,
                     uint32_t numberofwords) {
  memcpy(RxBuf, StartSectorAddress, numberofwords);
}

// uint8_t flash_write_buffer[FLASH_SECTOR_SIZE];
uint8_t __attribute__((section(".ram2section")))
flash_write_buffer[FLASH_SECTOR_SIZE];
// uint8_t __attribute__((section("ram2section"))) flash_write_buffer[10];

// Not ready to deal with rewriting code in flash.
enum FlashError Flash_Write_Data(uint8_t *tgt_addrs, uint8_t *src_addrs,
                                 uint32_t n_bytes) {
  // TODO remove, make return an error.
  // TODO check bounds to see if is in valid flash address.
  in_contract(tgt_addrs >= kFlashBank1Addrs &&
              ((tgt_addrs + n_bytes) < kFlashBank2EndAddrs));

  // Unlock the flash
  HAL_FLASH_Unlock();

  uint32_t written_bytes = 0;

  uint8_t *current_flash_addrs = tgt_addrs;

  while (written_bytes < n_bytes) {
    enum FlashBank current_bank = get_address_bank(current_flash_addrs);
    uint32_t current_sector = get_address_sector(current_flash_addrs);
    uint8_t *current_sector_start_addrs =
        get_sector_start_address(current_bank, current_sector);
    // Only relevant for the first sector write
    uint32_t offset = current_flash_addrs - current_sector_start_addrs;

    current_flash_addrs = current_sector_start_addrs;

    Flash_Read_Data(current_sector_start_addrs, flash_write_buffer,
                    kFlashSectorSizeBytes);

    flash_erase(current_bank, current_sector, 1);

    // Write data to scratch buffer
    uint32_t bytes_to_write =
        min(n_bytes - written_bytes, kFlashSectorSizeBytes - offset);
    memcpy(flash_write_buffer + offset, src_addrs + written_bytes,
           bytes_to_write);
    written_bytes += bytes_to_write;

    // Write the modified buffer back to the sector
    for (uint32_t i = 0; i < kFlashSectorSizeBytes; i += kFlashWordSizeBytes) {
      // TODO Skip write if buffer word is already 0xFFFFFFF
      if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                            (uint32_t)current_flash_addrs,
                            (uint32_t)(flash_write_buffer + i)) == HAL_OK) {
        current_flash_addrs += kFlashWordSizeBytes;
      } else {
        /* Error occurred while writing data in Flash memory*/
        return hal_error_to_module_error(HAL_FLASH_GetError());
      }
    }
  }

  /* Lock the Flash to disable the flash control register access (recommended
     to protect the FLASH memory against possible unwanted operation) *********/
  HAL_FLASH_Lock();

  return kFlashError_Ok;
}

void flash_test() {
  const uint32_t buff_size = 64;

  uint32_t buffer[buff_size];

  for (uint32_t i = 0; i < buff_size; i++) {
    buffer[i] = 0xabcdef00;
  }

  uint32_t data1[] = {1, 2};
  uint32_t data2[] = {3, 4};
  uint32_t data3[] = {5, 6};
  uint8_t data4[] = "Fala galerinha do youtube";
  volatile uint32_t cavalo;
  while (true) {
    uint8_t *addrs = (uint8_t *)kFlashBank2Addrs - 5;
    uint8_t *start_addrs = addrs;
    uint32_t write_result =
        Flash_Write_Data(addrs, (uint8_t *)data1, sizeof(data1));
    if (write_result != HAL_FLASH_ERROR_NONE) {
      __asm("BKPT #0");
    }

    addrs += 8;

    write_result = Flash_Write_Data(addrs, (uint8_t *)data2, sizeof(data2));
    if (write_result != HAL_FLASH_ERROR_NONE) {
      __asm("BKPT #0");
    }
    addrs += 8;

    write_result = Flash_Write_Data(addrs, (uint8_t *)data3, sizeof(data3));
    if (write_result != HAL_FLASH_ERROR_NONE) {
      __asm("BKPT #0");
    }
    addrs += 8;

    write_result = Flash_Write_Data(addrs, (uint8_t *)data4, sizeof(data4));
    if (write_result != HAL_FLASH_ERROR_NONE) {
      __asm("BKPT #0");
    }

    Flash_Read_Data(start_addrs, (uint8_t *)buffer, buff_size);
    cavalo = *((uint32_t *)(kFlashBank2Addrs));
    __asm("BKPT #0");
    while (1)
      ;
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

static enum FlashBank get_address_bank(uint8_t *address) {
  in_contract(address >= kFlashBank1Addrs && address < kFlashBank2EndAddrs);

  if (address >= kFlashBank1Addrs && address < kFlashBank2Addrs) {
    return kFlashBank1;
  } else if (address >= kFlashBank2Addrs && address < kFlashBank2EndAddrs) {
    return kFlashBank2;
  } else {
    // Isn't in any bank, invalid address.
    // TODO handle error;
    assert(0);
  }
}

static uint32_t get_address_sector(uint8_t const *const kpku8Address) {
  in_contract(kpku8Address >= kFlashBank1Addrs &&
              kpku8Address < kFlashBank2EndAddrs);

  uint8_t *pu8FlashBankBase = 0;
  if (kpku8Address >= kFlashBank1Addrs && kpku8Address < kFlashBank2Addrs) {
    // Is in bank 1.
    pu8FlashBankBase = kFlashBank1Addrs;
  } else if (kpku8Address >= kFlashBank2Addrs &&
             kpku8Address < kFlashBank2EndAddrs) {
    // Is in bank 2.
    pu8FlashBankBase = kFlashBank2Addrs;
  } else {
    // Isn't in any bank, invalid address.
    // TODO handle error;
    assert(0);
  }

  const uint32_t u32Sector =
      (kpku8Address - pu8FlashBankBase) / FLASH_SECTOR_SIZE;

  out_contract(u32Sector < FLASH_SECTOR_TOTAL);

  return u32Sector;
}

static uint8_t *get_sector_start_address(enum FlashBank bank, uint32_t sector) {
  uint8_t *base_address;
  switch (bank) {
    case kFlashBank1:
      base_address = (uint8_t *)kFlashBank1Addrs;
      break;
    case kFlashBank2:
      base_address = (uint8_t *)kFlashBank2Addrs;
      break;
    default:
      in_contract(0 && "Internal function received invalid input");
  }
  return base_address + sector * kFlashSectorSizeBytes;
}
