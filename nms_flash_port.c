#include "nms_flash_port.h"

#include "inc/hw_memmap.h"
#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/ssi.h"
#include "driverlib/sysctl.h"

#define NMS_FLASH_SSI_BASE       SSI1_BASE
#define NMS_FLASH_SSI_PERIPH     SYSCTL_PERIPH_SSI1
#define NMS_FLASH_CLOCK_PERIPH   SYSCTL_PERIPH_GPIOB
#define NMS_FLASH_CLOCK_BASE     GPIO_PORTB_BASE
#define NMS_FLASH_DATA_PERIPH    SYSCTL_PERIPH_GPIOE
#define NMS_FLASH_DATA_BASE      GPIO_PORTE_BASE
#define NMS_FLASH_CLK_PIN        GPIO_PIN_5
#define NMS_FLASH_MOSI_PIN       GPIO_PIN_4
#define NMS_FLASH_MISO_PIN       GPIO_PIN_5
#define NMS_FLASH_CS_PIN         GPIO_PIN_4

static uint32_t g_flash_system_clock_hz;

bool NMSFlashPort_Init(uint32_t system_clock_hz)
{
    uint32_t discard;

    g_flash_system_clock_hz = system_clock_hz;
    SysCtlPeripheralEnable(NMS_FLASH_CLOCK_PERIPH);
    SysCtlPeripheralEnable(NMS_FLASH_DATA_PERIPH);
    SysCtlPeripheralEnable(NMS_FLASH_SSI_PERIPH);
    while(!SysCtlPeripheralReady(NMS_FLASH_CLOCK_PERIPH))
    {
    }
    while(!SysCtlPeripheralReady(NMS_FLASH_DATA_PERIPH))
    {
    }
    while(!SysCtlPeripheralReady(NMS_FLASH_SSI_PERIPH))
    {
    }

    GPIOPinConfigure(GPIO_PB5_SSI1CLK);
    GPIOPinConfigure(GPIO_PE4_SSI1XDAT0);
    GPIOPinConfigure(GPIO_PE5_SSI1XDAT1);
    GPIOPinTypeSSI(NMS_FLASH_CLOCK_BASE, NMS_FLASH_CLK_PIN);
    GPIOPinTypeSSI(NMS_FLASH_DATA_BASE,
                   NMS_FLASH_MOSI_PIN | NMS_FLASH_MISO_PIN);

    GPIOPinTypeGPIOOutput(NMS_FLASH_CLOCK_BASE, NMS_FLASH_CS_PIN);
    GPIOPinWrite(NMS_FLASH_CLOCK_BASE, NMS_FLASH_CS_PIN, NMS_FLASH_CS_PIN);

    SSIDisable(NMS_FLASH_SSI_BASE);
    SSIConfigSetExpClk(NMS_FLASH_SSI_BASE, system_clock_hz,
                       SSI_FRF_MOTO_MODE_0, SSI_MODE_MASTER,
                       NMS_FLASH_SPI_HZ, 8U);
    SSIEnable(NMS_FLASH_SSI_BASE);
    while(SSIDataGetNonBlocking(NMS_FLASH_SSI_BASE, &discard))
    {
    }
    return true;
}

void NMSFlashPort_Select(void)
{
    GPIOPinWrite(NMS_FLASH_CLOCK_BASE, NMS_FLASH_CS_PIN, 0U);
}

void NMSFlashPort_Deselect(void)
{
    while(SSIBusy(NMS_FLASH_SSI_BASE))
    {
    }
    GPIOPinWrite(NMS_FLASH_CLOCK_BASE, NMS_FLASH_CS_PIN, NMS_FLASH_CS_PIN);
}

uint8_t NMSFlashPort_Transfer(uint8_t value)
{
    uint32_t received;

    SSIDataPut(NMS_FLASH_SSI_BASE, value);
    SSIDataGet(NMS_FLASH_SSI_BASE, &received);
    return (uint8_t)received;
}

void NMSFlashPort_DelayMs(uint32_t milliseconds)
{
    while(milliseconds != 0U)
    {
        SysCtlDelay(g_flash_system_clock_hz / 3000U);
        milliseconds--;
    }
}
