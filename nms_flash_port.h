#ifndef NMS_FLASH_PORT_H_
#define NMS_FLASH_PORT_H_

#include <stdbool.h>
#include <stdint.h>

/*
 * Provisional MVI-board routing for the external W25Q512JV.
 * Keep all board-dependent QSSI/GPIO choices in this file.  Change these
 * definitions when the revised MVI schematic fixes the production pinout;
 * the flash driver and NMS journal do not depend on the selected SSI module.
 *
 * Current development mapping (SSI1, legacy single-bit SPI mode):
 *   PB5  SSI1CLK
 *   PE4  SSI1XDAT0 / MOSI
 *   PE5  SSI1XDAT1 / MISO
 *   PB4  GPIO chip select (active low)
 * SSI1 quad-data pins PD4/XDAT2 and PD5/XDAT3 are not used by the current
 * single-bit driver.
 */
#define NMS_FLASH_SPI_HZ       12000000U

bool NMSFlashPort_Init(uint32_t system_clock_hz);
void NMSFlashPort_Select(void);
void NMSFlashPort_Deselect(void);
uint8_t NMSFlashPort_Transfer(uint8_t value);
void NMSFlashPort_DelayMs(uint32_t milliseconds);

#endif
