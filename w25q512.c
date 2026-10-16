#include "w25q512.h"

#include <stddef.h>
#include "nms_flash_port.h"

#define W25Q_CMD_WRITE_ENABLE       0x06U
#define W25Q_CMD_READ_STATUS_1      0x05U
#define W25Q_CMD_JEDEC_ID           0x9FU
#define W25Q_CMD_READ_4BYTE         0x13U
#define W25Q_CMD_PAGE_PROGRAM_4BYTE 0x12U
#define W25Q_CMD_SECTOR_ERASE_4BYTE 0x21U
#define W25Q_CMD_RESET_ENABLE       0x66U
#define W25Q_CMD_RESET              0x99U

#define GD25Q_CMD_READ_3BYTE         0x03U
#define GD25Q_CMD_PAGE_PROGRAM_3BYTE 0x02U
#define GD25Q_CMD_SECTOR_ERASE_3BYTE 0x20U

#define W25Q_STATUS_BUSY            0x01U
#define W25Q_MANUFACTURER_WINBOND   0xEFU
#define W25Q_MEMORY_TYPE_Q25        0x40U
#define W25Q_CAPACITY_512MBIT       0x20U
#define GD25Q_MANUFACTURER           0xC8U
#define GD25Q_MEMORY_TYPE_Q25        0x40U
#define GD25Q_CAPACITY_128MBIT       0x18U
#define W25Q_PROGRAM_TIMEOUT_MS     10U
#define W25Q_ERASE_TIMEOUT_MS       2000U

static uint32_t g_flash_capacity_bytes;
static uint8_t g_flash_address_bytes;
static uint8_t g_flash_read_command;
static uint8_t g_flash_program_command;
static uint8_t g_flash_erase_command;

static void W25Q_SendAddress(uint32_t address)
{
    uint8_t remaining = g_flash_address_bytes;

    while(remaining != 0U)
    {
        remaining--;
        (void)NMSFlashPort_Transfer(
            (uint8_t)(address >> ((uint32_t)remaining * 8U)));
    }
}

static uint8_t W25Q_ReadStatus1(void)
{
    uint8_t status;

    NMSFlashPort_Select();
    (void)NMSFlashPort_Transfer(W25Q_CMD_READ_STATUS_1);
    status = NMSFlashPort_Transfer(0xFFU);
    NMSFlashPort_Deselect();
    return status;
}

static bool W25Q_WaitReady(uint32_t timeout_ms)
{
    while(timeout_ms != 0U)
    {
        if((W25Q_ReadStatus1() & W25Q_STATUS_BUSY) == 0U)
        {
            return true;
        }
        NMSFlashPort_DelayMs(1U);
        timeout_ms--;
    }
    return false;
}

static void W25Q_WriteEnable(void)
{
    NMSFlashPort_Select();
    (void)NMSFlashPort_Transfer(W25Q_CMD_WRITE_ENABLE);
    NMSFlashPort_Deselect();
}

bool W25Q512_Init(uint32_t system_clock_hz)
{
    uint8_t manufacturer;
    uint8_t memory_type;
    uint8_t capacity;

    g_flash_capacity_bytes = 0U;
    g_flash_address_bytes = 0U;
    g_flash_read_command = 0U;
    g_flash_program_command = 0U;
    g_flash_erase_command = 0U;

    if(!NMSFlashPort_Init(system_clock_hz))
    {
        return false;
    }

    NMSFlashPort_Select();
    (void)NMSFlashPort_Transfer(W25Q_CMD_RESET_ENABLE);
    NMSFlashPort_Deselect();
    NMSFlashPort_Select();
    (void)NMSFlashPort_Transfer(W25Q_CMD_RESET);
    NMSFlashPort_Deselect();
    NMSFlashPort_DelayMs(1U);

    NMSFlashPort_Select();
    (void)NMSFlashPort_Transfer(W25Q_CMD_JEDEC_ID);
    manufacturer = NMSFlashPort_Transfer(0xFFU);
    memory_type = NMSFlashPort_Transfer(0xFFU);
    capacity = NMSFlashPort_Transfer(0xFFU);
    NMSFlashPort_Deselect();

    if((manufacturer == W25Q_MANUFACTURER_WINBOND) &&
       (memory_type == W25Q_MEMORY_TYPE_Q25) &&
       (capacity == W25Q_CAPACITY_512MBIT))
    {
        g_flash_capacity_bytes = W25Q512_CAPACITY_BYTES;
        g_flash_address_bytes = 4U;
        g_flash_read_command = W25Q_CMD_READ_4BYTE;
        g_flash_program_command = W25Q_CMD_PAGE_PROGRAM_4BYTE;
        g_flash_erase_command = W25Q_CMD_SECTOR_ERASE_4BYTE;
        return true;
    }

    /* Bench profile: GD25Q128 (JEDEC C8 40 18), 16 MiB with 24-bit
     * addressing.  Production remains the W25Q512 profile above. */
    if((manufacturer == GD25Q_MANUFACTURER) &&
       (memory_type == GD25Q_MEMORY_TYPE_Q25) &&
       (capacity == GD25Q_CAPACITY_128MBIT))
    {
        g_flash_capacity_bytes = GD25Q128_CAPACITY_BYTES;
        g_flash_address_bytes = 3U;
        g_flash_read_command = GD25Q_CMD_READ_3BYTE;
        g_flash_program_command = GD25Q_CMD_PAGE_PROGRAM_3BYTE;
        g_flash_erase_command = GD25Q_CMD_SECTOR_ERASE_3BYTE;
        return true;
    }

    return false;
}

bool W25Q512_IsReady(void)
{
    return (W25Q_ReadStatus1() & W25Q_STATUS_BUSY) == 0U;
}

bool W25Q512_Read(uint32_t address, uint8_t *data, uint32_t length)
{
    uint32_t i;

    if((data == NULL) || (g_flash_capacity_bytes == 0U) ||
       (length > g_flash_capacity_bytes) ||
       (address > (g_flash_capacity_bytes - length)))
    {
        return false;
    }

    NMSFlashPort_Select();
    (void)NMSFlashPort_Transfer(g_flash_read_command);
    W25Q_SendAddress(address);
    for(i = 0U; i < length; i++)
    {
        data[i] = NMSFlashPort_Transfer(0xFFU);
    }
    NMSFlashPort_Deselect();
    return true;
}

bool W25Q512_Program(uint32_t address, const uint8_t *data, uint32_t length)
{
    uint32_t page_bytes;
    uint32_t i;

    if((data == NULL) || (g_flash_capacity_bytes == 0U) ||
       (length > g_flash_capacity_bytes) ||
       (address > (g_flash_capacity_bytes - length)))
    {
        return false;
    }

    while(length != 0U)
    {
        page_bytes = W25Q512_PAGE_SIZE - (address & (W25Q512_PAGE_SIZE - 1U));
        if(page_bytes > length)
        {
            page_bytes = length;
        }

        W25Q_WriteEnable();
        NMSFlashPort_Select();
        (void)NMSFlashPort_Transfer(g_flash_program_command);
        W25Q_SendAddress(address);
        for(i = 0U; i < page_bytes; i++)
        {
            (void)NMSFlashPort_Transfer(data[i]);
        }
        NMSFlashPort_Deselect();
        if(!W25Q_WaitReady(W25Q_PROGRAM_TIMEOUT_MS))
        {
            return false;
        }

        address += page_bytes;
        data += page_bytes;
        length -= page_bytes;
    }
    return true;
}

bool W25Q512_EraseSector(uint32_t address)
{
    address &= ~((uint32_t)W25Q512_SECTOR_SIZE - 1U);
    if((g_flash_capacity_bytes == 0U) ||
       (address >= g_flash_capacity_bytes))
    {
        return false;
    }

    W25Q_WriteEnable();
    NMSFlashPort_Select();
    (void)NMSFlashPort_Transfer(g_flash_erase_command);
    W25Q_SendAddress(address);
    NMSFlashPort_Deselect();
    return W25Q_WaitReady(W25Q_ERASE_TIMEOUT_MS);
}

uint32_t W25Q512_GetCapacityBytes(void)
{
    return g_flash_capacity_bytes;
}
