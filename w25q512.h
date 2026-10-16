#ifndef W25Q512_H_
#define W25Q512_H_

#include <stdbool.h>
#include <stdint.h>

#define W25Q512_CAPACITY_BYTES    0x04000000UL
#define GD25Q128_CAPACITY_BYTES   0x01000000UL
#define W25Q512_SECTOR_SIZE       4096U
#define W25Q512_PAGE_SIZE         256U

bool W25Q512_Init(uint32_t system_clock_hz);
bool W25Q512_Read(uint32_t address, uint8_t *data, uint32_t length);
bool W25Q512_Program(uint32_t address, const uint8_t *data, uint32_t length);
bool W25Q512_EraseSector(uint32_t address);
bool W25Q512_IsReady(void);
uint32_t W25Q512_GetCapacityBytes(void);

#endif
