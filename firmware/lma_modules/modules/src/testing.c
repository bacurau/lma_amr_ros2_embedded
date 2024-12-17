#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "flash.h"
#include "usart.h"

#define BREAK_POINT __asm("BKPT #0")

// void Flash_Read_Data(uint8_t *flash_address, uint8_t *read_buffer, uint32_t n_bytes);
// enum FlashError Flash_Write_Data(uint8_t *tgt_addrs, uint8_t *src_addrs, uint32_t n_bytes);

void cavalo() {
  printf("\n\nStart of test\n");

  SCB->CCR |= (1 << 4);
  volatile uint32_t denominator = 0;
  volatile uint32_t numerator = 1;
  volatile uint32_t division = numerator / denominator;

  char buff[256];
  uint32_t len = sizeof(buff);
  for (uint32_t i = 0; i < len; i++) {
    buff[i] = 0;
  }

  //   Flash_Write_Data(kFlashBank2StartAddrs, buff, len);
  flash_read_data(kFlashBank2StartAddrs, buff, len);

  while (true) {
    printf("%s\n", buff);
    BREAK_POINT;
    // printf("cavalo\n");
  }
}

void fatal_error() {
  const char msg[] = "Message on flash from hardfault handler";
  flash_write_data(kFlashBank2StartAddrs, (uint8_t*)msg, strlen(msg));
  BREAK_POINT;
}
