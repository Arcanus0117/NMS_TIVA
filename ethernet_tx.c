//Ethernet Code for Data transmission between Two Tiva MCUs: Tiva1 transmits while Tiva2 receives

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "inc/hw_ints.h"
#include "inc/hw_memmap.h"
#include "driverlib/flash.h"
#include "driverlib/gpio.h"
#include "driverlib/interrupt.h"
#include "driverlib/rom.h"
#include "driverlib/rom_map.h"
#include "driverlib/sysctl.h"
#include "driverlib/systick.h"
#include "drivers/pinout.h"
#include "lwip/tcp.h"
#include "utils/lwiplib.h"
#include "utils/ustdlib.h"
#include "driverlib/pin_map.h"
#include "driverlib/uart.h"

#include "lwip/inet.h"

#define SYSTICKHZ               100
#define SYSTICKMS               (1000 / SYSTICKHZ)
#define SYSTICK_INT_PRIORITY    0x80
#define ETHERNET_INT_PRIORITY   0xC0

#define MAX_RECV_PACKETS        10
#define MAX_PACKET_SIZE         256

uint32_t g_ui32SysClock;
uint32_t IP_Addr  = 0;

uint32_t ui32User0, ui32User1;
uint8_t  MAC_Addr[6];

struct tcp_pcb *g_pClientPCB = NULL;
volatile uint8_t g_bConnected = 0;

char     g_RecvBuf[4096] = {0};   //Received Data Buffer
uint32_t g_RecvBufLen    = 0;

char g_pctcpBuffer[4096] = {0};

void UART7Send(char *p)
{
    while(*p)
        UARTCharPut(UART7_BASE, *p++);
}

void delay_ms(uint32_t ms){
    SysCtlDelay((g_ui32SysClock/3/1000)*ms);
}

void SysTickIntHandler(void)
{
    lwIPTimer(SYSTICKMS);
}

// Checks whether IP address changed or not
void lwIPHostTimerHandler(void)
{
    uint32_t New_IP_Addr = lwIPLocalIPAddrGet();

    if(New_IP_Addr != IP_Addr)
    {
        IP_Addr = New_IP_Addr;

        if(New_IP_Addr == 0xffffffff)
        {
            UART7Send("Waiting for link.\n");
        }
        else if(New_IP_Addr == 0)
        {
            UART7Send("Waiting for IP...\n");
        }
        else
        {
            char pcBuf[32];
            UART7Send("IP Address: ");
            usprintf(pcBuf, "%d.%d.%d.%d\n",
                     New_IP_Addr & 0xff,
                     (New_IP_Addr >>  8) & 0xff,
                     (New_IP_Addr >> 16) & 0xff,
                     (New_IP_Addr >> 24) & 0xff);
            UART7Send(pcBuf);
            UART7Send("Server ready. Waiting for connection...\n");
        }
    }
}

static err_t client_connected(void *arg,
                              struct tcp_pcb *pcb,
                              err_t err)
{
    LWIP_UNUSED_ARG(arg);

    if(err == ERR_OK)
    {
        UART7Send("Connected to server\r\n");
        g_bConnected = 1;
    }
    else
    {
        UART7Send("Connect failed\r\n");
    }

    return err;
}

void tcp_client_init(void)
{
    ip_addr_t server_ip;

    IP4_ADDR(&server_ip, 192,168,137,100);

    g_pClientPCB = tcp_new();

    if(g_pClientPCB == NULL)
    {
        UART7Send("tcp_new failed\r\n");
        return;
    }

    UART7Send("Connecting...\r\n");

    tcp_connect(g_pClientPCB,
                &server_ip,
                23,
                client_connected);
}

void TCP_Send(char *data)
{
    err_t err;

    if(!g_bConnected)
    {
        UART7Send("Not connected\r\n");
        return;
    }

    err = tcp_write(g_pClientPCB,
                    data,
                    strlen(data),
                    TCP_WRITE_FLAG_COPY);

    if(err == ERR_OK)
    {
        tcp_output(g_pClientPCB);
        UART7Send("Sent\r\n");
    }
    else
    {
        UART7Send("tcp_write failed\r\n");
    }
}

void uart7_init(void){

    // UART7 on PC4/PC5
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOC);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOC));

    SysCtlPeripheralEnable(SYSCTL_PERIPH_UART7);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_UART7));

    GPIOPinConfigure(GPIO_PC4_U7RX);
    GPIOPinConfigure(GPIO_PC5_U7TX);

    GPIOPinTypeUART(GPIO_PORTC_BASE, GPIO_PIN_4 | GPIO_PIN_5);

    UARTConfigSetExpClk(UART7_BASE, g_ui32SysClock, 115200,
                        (UART_CONFIG_WLEN_8 |
                                UART_CONFIG_STOP_ONE |
                                UART_CONFIG_PAR_NONE));
}

int main(void)
{
    g_ui32SysClock = SysCtlClockFreqSet((SYSCTL_XTAL_25MHZ  |
            SYSCTL_OSC_MAIN    |
            SYSCTL_USE_PLL     |
            SYSCTL_CFG_VCO_240), 120000000);

    uart7_init();

    // Enable GPIOA for DCTRL
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOA);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOA));

    // RS485 DE pin
    GPIOPinTypeGPIOOutput(GPIO_PORTA_BASE,
                          GPIO_PIN_5);

    // Transmit mode
    GPIOPinWrite(GPIO_PORTA_BASE,
                 GPIO_PIN_5,
                 GPIO_PIN_5);

    //Required for lwip
    MAP_SysTickPeriodSet(g_ui32SysClock / SYSTICKHZ);
    MAP_SysTickEnable();
    MAP_SysTickIntEnable();

    // Read MAC from flash
    MAP_FlashUserGet(&ui32User0, &ui32User1);
    if((ui32User0 == 0xffffffff) || (ui32User1 == 0xffffffff))
    {
        UART7Send("No MAC programmed!\n");
        while(1);
    }

    MAC_Addr[0] = (ui32User0 >>  0) & 0xff;
    MAC_Addr[1] = (ui32User0 >>  8) & 0xff;
    MAC_Addr[2] = (ui32User0 >> 16) & 0xff;
    MAC_Addr[3] = (ui32User1 >>  0) & 0xff;
    MAC_Addr[4] = (ui32User1 >>  8) & 0xff;
    MAC_Addr[5] = (ui32User1 >> 16) & 0xff;

    UART7Send("Waiting for IP.\n");

    //lwIPInit(g_ui32SysClock, MAC_Addr, 0, 0, 0, IPADDR_USE_DHCP);
    lwIPInit(g_ui32SysClock,
             MAC_Addr,
             0xC0A88965,      //192.168.137.100
             0xFFFFFF00,      //255.255.255.0
             0,      //192.168.137.1
             IPADDR_USE_STATIC);

    delay_ms(1000);

    extern struct netif g_sNetIF;

    char buf[50];

    usprintf(buf, "IP = %08X\r\n", g_sNetIF.ip_addr.addr);
    UART7Send(buf);

    usprintf(buf, "MASK = %08X\r\n", g_sNetIF.netmask.addr);
    UART7Send(buf);

    usprintf(buf, "GW = %08X\r\n", g_sNetIF.gw.addr);
    UART7Send(buf);

    tcp_client_init();

    MAP_IntPrioritySet(INT_EMAC0,     ETHERNET_INT_PRIORITY);
    MAP_IntPrioritySet(FAULT_SYSTICK, SYSTICK_INT_PRIORITY);

    while(1)
    {
        if(g_bConnected)
        {
            TCP_Send("Hello from Rksharma\r\n");
        }

        delay_ms(2000);
    }
}
