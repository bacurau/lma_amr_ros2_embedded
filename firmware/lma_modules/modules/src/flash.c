#include "flash.h"

#include "utils.h"

// Required for the CMSIS modifiers
#include <main.h>

// C standard library
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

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

// Private static variables
// This buffer is to big to fit into the standard bss section, so it's being
// placed into RAM_D2.
static uint8_t __attribute__((section(".ram2section"))) flash_write_buffer[FLASH_SECTOR_SIZE];

// Forward declaration of private functions
static enum FlashError flash_erase(enum FlashBank bank, uint32_t sector, uint32_t n_sectors);
static enum FlashError flash_hal2module_error(uint32_t hal_error);
static enum FlashError get_address_bank(uint8_t *address, enum FlashBank *out_flash_bank);
static enum FlashError get_address_sector(uint8_t const *const kpku8Address, uint32_t *out_sector);
static enum FlashError get_sector_start_address(enum FlashBank bank, uint32_t sector, uint8_t **out_address);

enum FlashError flash_read_data(uint8_t *flash_address, uint8_t *dest_buffer, uint32_t n_bytes) {
  in_contract(dest_buffer != NULL, kFlashError_InvalidParameter);
  in_contract(flash_address >= kFlashBank1StartAddrs && ((flash_address + n_bytes) < kFlashBank2EndAddrs),
              kFlashError_InvalidAddress);
  memcpy(dest_buffer, flash_address, n_bytes);
  return kFlashError_Ok;
}

// Not ready to deal with rewriting code in flash.
enum FlashError flash_write_data(uint8_t *flash_address, uint8_t *src_buffer, uint32_t n_bytes) {
  enum FlashError error = kFlashError_Ok;

  in_contract(src_buffer != NULL, kFlashError_InvalidParameter);

  in_contract(flash_address >= kFlashBank1StartAddrs && ((flash_address + n_bytes) < kFlashBank2EndAddrs),
              kFlashError_InvalidAddress);

  // Unlock the flash
  HAL_FLASH_Unlock();

  uint32_t written_bytes = 0;

  uint8_t *current_flash_addrs = flash_address;

  uint32_t current_sector;
  uint8_t *current_sector_start_addrs;
  enum FlashBank current_bank;
  while (written_bytes < n_bytes) {
    // TODO squash this into one function that returns a struct with the bank and the sector.
    error = get_address_bank(current_flash_addrs, &current_bank);
    expect(error == kFlashError_Ok, error);
    error = get_address_sector(current_flash_addrs, &current_sector);
    expect(error == kFlashError_Ok, error);
    error = get_sector_start_address(current_bank, current_sector, &current_sector_start_addrs);
    expect(error == kFlashError_Ok, error);
    // Only relevant for the first sector write
    uint32_t offset = current_flash_addrs - current_sector_start_addrs;

    current_flash_addrs = current_sector_start_addrs;

    flash_read_data(current_sector_start_addrs, flash_write_buffer, kFlashSectorSizeBytes);

    flash_erase(current_bank, current_sector, 1);

    // Write data to scratch buffer
    uint32_t bytes_to_write = min(n_bytes - written_bytes, kFlashSectorSizeBytes - offset);
    memcpy(flash_write_buffer + offset, src_buffer + written_bytes, bytes_to_write);
    written_bytes += bytes_to_write;

    // Write the modified buffer back to the sector
    for (uint32_t i = 0; i < kFlashSectorSizeBytes; i += kFlashWordSizeBytes) {
      // TODO Skip write if buffer word is already 0xFFFFFFF
      if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, (uint32_t)current_flash_addrs,
                            (uint32_t)(flash_write_buffer + i)) == HAL_OK) {
        current_flash_addrs += kFlashWordSizeBytes;
      } else {
        /* Error occurred while writing data in Flash memory*/
        return flash_hal2module_error(HAL_FLASH_GetError());
      }
    }
  }

  /* Lock the Flash to disable the flash control register access (recommended
     to protect the FLASH memory against possible unwanted operation) *********/
  HAL_FLASH_Lock();

  return kFlashError_Ok;
}

// TODO make this into a more organized code
void flash_test() {
  const uint32_t buff_size = 64;

  uint32_t buffer[buff_size];

  for (uint32_t i = 0; i < buff_size; i++) {
    buffer[i] = 0xabcdef00;
  }

  uint32_t data1[] = {1, 2};
  uint32_t data2[] = {3, 4};
  uint32_t data3[] = {5, 6};
  uint8_t data4[] = "String de teste";
  while (true) {
    uint8_t *addrs = (uint8_t *)kFlashBank2StartAddrs - 5;
    uint8_t *start_addrs = addrs;
    uint32_t write_result = flash_write_data(addrs, (uint8_t *)data1, sizeof(data1));
    if (write_result != HAL_FLASH_ERROR_NONE) {
      __asm("BKPT #0");
    }

    addrs += 8;

    write_result = flash_write_data(addrs, (uint8_t *)data2, sizeof(data2));
    if (write_result != HAL_FLASH_ERROR_NONE) {
      __asm("BKPT #0");
    }
    addrs += 8;

    write_result = flash_write_data(addrs, (uint8_t *)data3, sizeof(data3));
    if (write_result != HAL_FLASH_ERROR_NONE) {
      __asm("BKPT #0");
    }
    addrs += 8;

    write_result = flash_write_data(addrs, (uint8_t *)data4, sizeof(data4));
    if (write_result != HAL_FLASH_ERROR_NONE) {
      __asm("BKPT #0");
    }

    flash_read_data(start_addrs, (uint8_t *)buffer, buff_size);
    __asm("BKPT #0");
    while (1)
      ;
  }
}

// Private functions

static enum FlashError flash_hal2module_error(uint32_t hal_error) {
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

static enum FlashError flash_erase(enum FlashBank bank, uint32_t sector, uint32_t n_sectors) {
  FLASH_EraseInitTypeDef erase_config;
  uint32_t SECTORError;

  /* Fill EraseInit structure*/
  erase_config.TypeErase = FLASH_TYPEERASE_SECTORS;
  erase_config.VoltageRange = FLASH_VOLTAGE_RANGE_4;
  erase_config.Sector = sector;
  erase_config.NbSectors = n_sectors;
  erase_config.Banks = bank;

  if (HAL_FLASHEx_Erase(&erase_config, &SECTORError) != HAL_OK) {
    return flash_hal2module_error(HAL_FLASH_GetError());
  }

  return kFlashError_Ok;
}

static enum FlashError get_address_bank(uint8_t *address, enum FlashBank *out_flash_bank) {
  in_contract(address >= kFlashBank1StartAddrs && address < kFlashBank2EndAddrs, kFlashError_InvalidAddress);

  if (address >= kFlashBank1StartAddrs && address < kFlashBank2StartAddrs) {
    *out_flash_bank = kFlashBank1;
  } else if (address >= kFlashBank2StartAddrs && address < kFlashBank2EndAddrs) {
    *out_flash_bank = kFlashBank2;
  } else {
    // Isn't in any bank, invalid address, shouldn't ever get to here since
    // there is a guard at the start of the function.
    expect(ALWAYS_FAIL, kFlashError_InvalidAddress);
  }
  return kFlashError_Ok;
}

static enum FlashError get_address_sector(uint8_t const *const kpku8Address, uint32_t *out_sector) {
  in_contract(kpku8Address >= kFlashBank1StartAddrs && kpku8Address < kFlashBank2EndAddrs,
              kFlashError_InvalidAddress);

  uint8_t *pu8FlashBankBase = 0;
  if (kpku8Address >= kFlashBank1StartAddrs && kpku8Address < kFlashBank2StartAddrs) {
    // Is in bank 1.
    pu8FlashBankBase = kFlashBank1StartAddrs;
  } else if (kpku8Address >= kFlashBank2StartAddrs && kpku8Address < kFlashBank2EndAddrs) {
    // Is in bank 2.
    pu8FlashBankBase = kFlashBank2StartAddrs;
  } else {
    // Isn't in any bank, invalid address, shouldn't ever get to here since
    // there is a guard at the start of the function.
    expect(ALWAYS_FAIL, kFlashError_InvalidAddress);
  }

  *out_sector = (kpku8Address - pu8FlashBankBase) / FLASH_SECTOR_SIZE;

  out_contract(*out_sector < FLASH_SECTOR_TOTAL, kFlashError_InvalidAddress);

  return kFlashError_Ok;
}

static enum FlashError get_sector_start_address(enum FlashBank bank, uint32_t sector, uint8_t **out_address) {
  in_contract(sector < kFlashSectorsPerBank, kFlashError_InvalidAddress);

  uint8_t *base_address;
  switch (bank) {
    case kFlashBank1:
      base_address = (uint8_t *)kFlashBank1StartAddrs;
      break;
    case kFlashBank2:
      base_address = (uint8_t *)kFlashBank2StartAddrs;
      break;
    default:
      in_contract(0 && "Internal function received invalid input", kFlashError_InvalidAddress);
  }
  *out_address = base_address + sector * kFlashSectorSizeBytes;
  return kFlashError_Ok;
}
