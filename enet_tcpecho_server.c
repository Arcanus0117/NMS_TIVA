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

struct tcp_pcb *g_pActivePCB = NULL;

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

//Acknowledge
static err_t echo_sent(void *arg, struct tcp_pcb *tpcb, u16_t len)
{
    LWIP_UNUSED_ARG(arg);
    char buf[40];
    usprintf(buf, "Sent %d bytes acknowledged.\n", len);
    UART7Send(buf);
    return ERR_OK;
}

//Receive Data Function
static err_t echo_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err)
{
    LWIP_UNUSED_ARG(arg);

    // Remote side closed connection gracefully
    if(p == NULL)
    {
        UART7Send("Client disconnected.\n");
        // Do NOT close our side - just wait, echo_init already listening
        g_pActivePCB = NULL;         // <-- clear it
        return ERR_OK;
    }

    if(err != ERR_OK)
    {
        pbuf_free(p);
        return err;
    }

    // Tell lwIP we consumed the data
    tcp_recved(pcb, p->tot_len);

    char *pcpayLoad = (char *)p->payload;
    uint32_t ui32len = p->tot_len;

    // --- Store in receive log (watch g_RecvLog in expression window) ---
    uint32_t i;

    for(i = 0; i < ui32len && g_RecvBufLen < sizeof(g_RecvBuf) - 1; i++)
    {
        g_RecvBuf[g_RecvBufLen++] = pcpayLoad[i];
    }

    g_RecvBuf[g_RecvBufLen] = '\0';  // always null-terminate

    // Log to UART
    char buf[40];
    usprintf(buf, "Received %d bytes.\n", ui32len);
    UART7Send(buf);

    // Echo back as-is (copy to send buffer)
    uint32_t sendLen = (ui32len > tcp_sndbuf(pcb)) ? tcp_sndbuf(pcb) : ui32len;
    memcpy(g_pctcpBuffer, pcpayLoad, sendLen);

    pbuf_free(p);

    tcp_write(pcb, g_pctcpBuffer, sendLen, TCP_WRITE_FLAG_COPY);   // Echo back: PC receives its own message
    tcp_sent(pcb, echo_sent);

    return ERR_OK;
}

//When its get connected to the other side
static err_t echo_accept(void *arg, struct tcp_pcb *pcb, err_t err)
{
    LWIP_UNUSED_ARG(arg);
    LWIP_UNUSED_ARG(err);

    UART7Send("Client connected!\n");

    g_pActivePCB = pcb;          // <-- save it

    tcp_setprio(pcb, TCP_PRIO_MIN);
    tcp_recv(pcb, echo_recv);
    tcp_err(pcb, NULL);

    return ERR_OK;
}

//Transmission Code
void TCP_Send(char *data, uint32_t len)
{
    if(g_pActivePCB == NULL)
    {
        UART7Send("No client connected.\n");
        return;
    }

    // Check send buffer has enough space
    if(tcp_sndbuf(g_pActivePCB) < len)
    {
        UART7Send("Send buffer full.\n");
        return;
    }

    tcp_write(g_pActivePCB, data, len, TCP_WRITE_FLAG_COPY);
    tcp_output(g_pActivePCB);    // <-- flush immediately
}

//Creates TCP Server
void echo_init(void)
{
    struct tcp_pcb *tcp_pcb = tcp_new();   // Create PCB (Protocol Control Block: Points to the Active TCP Connection)
    tcp_bind(tcp_pcb, IP_ADDR_ANY, 23);    // Accept packets arriving at port 23.
    tcp_pcb = tcp_listen(tcp_pcb);
    tcp_accept(tcp_pcb, echo_accept);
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
             0xC0A88965,      //192.168.137.101
             0xFFFFFF00,      //255.255.255.0
             0,               //192.168.137.1
             IPADDR_USE_STATIC);

    extern struct netif g_sNetIF;

    echo_init();

    MAP_IntPrioritySet(INT_EMAC0,     ETHERNET_INT_PRIORITY);
    MAP_IntPrioritySet(FAULT_SYSTICK, SYSTICK_INT_PRIORITY);

    while(1)
    {

    }
}
