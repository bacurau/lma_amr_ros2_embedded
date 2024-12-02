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
/**
 * @brief This function copy data from a flash address to a given pointer.
 *        There is no restriction about alignment or page/bank boundaries.
 *
 * @param flash_address Address from flash, must be a valid flash address.
 * @param dest_buffer Pointer where the data will be copied to, can't be NULL.
 * @param n_bytes Number of bytes to be copied.
 * @return enum FlashError The result of the read.
 */
enum FlashError flash_read_data(uint8_t *flash_address, uint8_t *dest_buffer, uint32_t n_bytes);

/**
 * @brief This function saves a array of bytes into a flash address. There is
 *        no restriction about alignment or page/bank boundaries. This function
 *        is safe to call from anywhere, but it is VERY slow.
 *
 * @param flash_address Address from flash where the data will be stored, must
 *                      be a valid flash address.
 * @param src_buffer pointer containing the data that will be saved, must not
 *                   be a NULL.
 * @param n_bytes The number of bytes that will be saved.
 * @return enum FlashError The result of the write.
 */
enum FlashError flash_write_data(uint8_t *flash_address, uint8_t *src_buffer, uint32_t n_bytes);

void flash_test();