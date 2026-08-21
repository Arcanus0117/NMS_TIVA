// LOCAL_IP  = 192.168.137.100   PEER_IP = 192.168.1.101

//Code for Primary STCAS

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "inc/hw_ints.h"
#include "inc/hw_memmap.h"
#include "inc/hw_can.h"
#include "driverlib/flash.h"
#include "driverlib/gpio.h"
#include "driverlib/interrupt.h"
#include "driverlib/rom.h"
#include "driverlib/rom_map.h"
#include "driverlib/sysctl.h"
#include "driverlib/systick.h"
#include "driverlib/can.h"
#include "drivers/pinout.h"
#include "lwip/tcp.h"
#include "utils/lwiplib.h"
#include "utils/ustdlib.h"
#include "driverlib/pin_map.h"
#include "driverlib/uart.h"
#include "lwip/inet.h"

#include "pdi_messages.h"   // all PDI struct defs, enums, ParsePdiMessage()
#include "pdi_rri_payload.h"

// ---- THIS BOARD's static IP (192.168.137.101) ----
#define LOCAL_IP_0   192
#define LOCAL_IP_1   168
#define LOCAL_IP_2   137
#define LOCAL_IP_3   101

// ---- PEER board's static IP (192.168.137.100) ----
#define PEER_IP_0    192
#define PEER_IP_1    168
#define PEER_IP_2    137
#define PEER_IP_3    100

#define TCP_PORT     23

//1ms tick
#define SYSTICKHZ               1000
#define SYSTICKMS               (1000 / SYSTICKHZ)

#define SYSTICK_INT_PRIORITY    0x80
#define ETHERNET_INT_PRIORITY   0xC0

#define NMS_CAN_ID              0x220U
#define NMS_CAN_MSG_OBJ         21U
#define NMS_PKT_TYPE           0x01U
#define NMS_TOTAL_FRAGMENTS    64U
#define NMS_PAYLOAD_SIZE       384U
#define NMS_FRAGMENT_SIZE      6U

#define NMS_ACK_MAX_FRAME_SIZE    64U
#define NMS_ACK_MSG_TYPE          0x1FU

#define NMS_CAN_TX_ID              0x221U
#define NMS_CAN_TX_MSG_OBJ         22U

uint8_t  NMS_ack_stream_buf[NMS_ACK_MAX_FRAME_SIZE];
uint16_t NMS_ack_stream_len = 0U;
uint8_t  NMS_ack_payload[NMS_ACK_MAX_FRAME_SIZE];
uint16_t NMS_ack_payload_len = 0U;

volatile uint8_t NMS_ack_ready = 0U;

volatile uint16_t NMS_ack_msg_sequence = 0U;
volatile uint16_t NMS_ack_nms_system_id = 0U;
volatile uint32_t NMS_ack_kavach_subsystem_id = 0U;
volatile uint8_t NMS_ack_subsystem_type = 0U;

uint8_t NMS_can_rx_data[8];
volatile uint8_t NMS_can_frame_count;
volatile uint8_t NMS_packet_count;
volatile uint8_t NMS_packet_ready;
volatile uint8_t NMS_payload[NMS_PAYLOAD_SIZE];
volatile uint8_t NMS_rx_active = 0U;
volatile uint8_t NMS_seq_total = 0U;
volatile uint64_t NMS_received_mask = 0U;
volatile uint16_t NMS_payload_len = 0U;

tCANMsgObject NMS_CAN_rxMsg;
tCANMsgObject txMsg;

uint8_t can_data[8];

uint32_t g_ui32SysClock;
uint32_t IP_Addr = 0;

uint32_t ui32User0, ui32User1;
uint8_t  MAC_Addr[6];

// CLIENT (TX) side state
struct tcp_pcb *g_pClientPCB   = NULL;   // PCB used while attempting/holding outbound connection
volatile uint8_t g_bConnected  = 0;
volatile uint8_t g_bConnecting = 0;

// SERVER (RX) side state
struct tcp_pcb *g_pActivePCB = NULL;     // PCB for the inbound connection accepted from peer

//Receive Buffer
char     g_RecvBuf[128] = {0};
uint32_t g_RecvBufLen    = 0;
char     g_pctcpBuffer[4096] = {0};

//Transmit Buffer
uint8_t txBuf[512];
uint32_t len;

PDI_Message_t PDI_Message;

bool pdi_command_message_received = 0;
bool versioncheckok = 0;
bool  heartbeat_ok = 0;
bool train_taken_over_received = 0;

/*extern */struct netif g_sNetIF;

//volatile uint32_t tick_1ms   = 0U;
volatile uint32_t tick_5ms   = 0U;
volatile uint32_t tick_10ms  = 0U;
volatile uint32_t tick_100ms = 0U;
volatile uint32_t tick_1sec  = 0U;

volatile uint8_t flag_1ms   = 0U;
volatile uint8_t flag_5ms   = 0U;
volatile uint8_t flag_10ms  = 0U;
volatile uint8_t flag_100ms = 0U;
volatile uint8_t flag_1sec  = 0U;

err_t NMS_Ack_Recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err);

uint32_t CRC32_CCITT(const uint8_t *data, uint16_t len)
{
    uint32_t crc = 0xFFFFFFFFU;
    uint16_t i;
    uint8_t j;

    for(i = 0U; i < len; i++)
    {
        crc ^= data[i];

        for(j = 0U; j < 8U; j++)
        {
            if(crc & 0x00000001U)
            {
                crc = (crc >> 1U) ^ 0xEDB88320U;
            }
            else
            {
                crc >>= 1U;
            }
        }
    }

    return crc ^ 0xFFFFFFFFU;
}

uint32_t ReadBE(const uint8_t *data, uint8_t num_bytes)
{
    uint32_t value = 0U;
    uint8_t i;

    for(i = 0U; i < num_bytes; i++)
    {
        value = (value << 8U) | data[i];
    }

    return value;
}

//UART7 Tx Function
void UART7Send(char *p)
{
    while(*p)
        UARTCharPut(UART7_BASE, *p++);
}

// Delay Function
void delay_ms(uint32_t ms)
{
    SysCtlDelay((g_ui32SysClock / 3 / 1000) * ms);
}

volatile uint32_t lwip_tick = 0U;

void SysTickIntHandler(void)
{
    /* 1 ms base tick */
//    lwIPTimer(SYSTICKMS);

    /* 1 ms */
    flag_1ms = 1U;

    /* 5 ms */
    if(++tick_5ms >= 5U)
    {
        tick_5ms = 0U;
        flag_5ms = 1U;
    }

    /* 10 ms */
    if(++tick_10ms >= 10U)
    {
        tick_10ms = 0U;
        flag_10ms = 1U;
    }

    /* 100 ms */
    if(++tick_100ms >= 100U)
    {
        tick_100ms = 0U;
        flag_100ms = 1U;
    }

    /* 1 second */
    if(++tick_1sec >= 1000U)
    {
        tick_1sec = 0U;
        flag_1sec = 1U;
    }

    /* lwIP timer */
    if(++lwip_tick >= 10U)
    {
        lwip_tick = 0U;
        lwIPTimer(10U);
    }
}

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
            usprintf(pcBuf, "%d.%d.%d.%d\n", New_IP_Addr & 0xff, (New_IP_Addr >>  8) & 0xff, (New_IP_Addr >> 16) & 0xff, (New_IP_Addr >> 24) & 0xff);
            UART7Send(pcBuf);
            UART7Send("Ready.\n");
        }
    }
}

//==============================================================================
// CLIENT (TX) SIDE -- connects out to the peer's server
//==============================================================================

static void tcp_client_connect(void);   // fwd decl

static void client_err_cb(void *arg, err_t err)
{
    LWIP_UNUSED_ARG(arg);
    LWIP_UNUSED_ARG(err);

    // lwIP already freed the pcb when tcp_err fires - never reference it again
    UART7Send("Client TCP error - will retry connect\r\n");

    g_pClientPCB   = NULL;
    g_bConnected   = 0;
    g_bConnecting  = 0;
}

static err_t client_connected(void *arg, struct tcp_pcb *pcb, err_t err)
{
    LWIP_UNUSED_ARG(arg);

    if(err == ERR_OK)
    {
        UART7Send("Connected to peer (TX link up)\r\n");
        g_bConnected  = 1;
        g_bConnecting = 0;
        /* Receive ACK on same TCP connection */
        tcp_recv(pcb, NMS_Ack_Recv);
    }
    else
    {
        UART7Send("Connect failed\r\n");
        g_bConnected  = 0;
        g_bConnecting = 0;
        g_pClientPCB  = NULL;
    }

    return err;
}

static void tcp_client_connect(void)
{
    ip_addr_t peer_ip;

    if(g_bConnected || g_bConnecting)
        return;   // already connected / already trying

    IP4_ADDR(&peer_ip, PEER_IP_0, PEER_IP_1, PEER_IP_2, PEER_IP_3);

    g_pClientPCB = tcp_new();
    if(g_pClientPCB == NULL)
    {
        UART7Send("tcp_new (client) failed\r\n");
        return;
    }

    tcp_err(g_pClientPCB, client_err_cb);

    g_bConnecting = 1;
    UART7Send("Connecting to peer...\r\n");

    if(tcp_connect(g_pClientPCB, &peer_ip, TCP_PORT, client_connected) != ERR_OK)
    {
        UART7Send("tcp_connect call failed\r\n");
        g_bConnecting = 0;
        g_pClientPCB  = NULL;
    }
}

//Transmission Code
bool TCP_Transmit(uint8_t *data, uint16_t len)
{
    err_t err;
    if(!g_bConnected || g_pClientPCB == NULL)
    {
        return false;
    }

    err = tcp_write(g_pClientPCB, data, len, TCP_WRITE_FLAG_COPY);

    if(err != ERR_OK)
    {
        UART7Send("TX: tcp_write failed\r\n");
        return false;
    }

    err = tcp_output(g_pClientPCB);

    if(err != ERR_OK)
    {
        UART7Send("TX: tcp_output failed\r\n");
        return false;
    }

    UART7Send("TX: Sent\r\n");
    return true;
}

//Acknowledge
static err_t echo_sent(void *arg, struct tcp_pcb *tpcb, u16_t len)
{
    LWIP_UNUSED_ARG(arg);
    LWIP_UNUSED_ARG(tpcb);
    char buf[40];
    usprintf(buf, "RX: %d bytes ACKed.\n", len);
    UART7Send(buf);
    return ERR_OK;
}

static void server_err_cb(void *arg, err_t err)
{
    LWIP_UNUSED_ARG(arg);
    LWIP_UNUSED_ARG(err);

    UART7Send("RX: server-side TCP error\r\n");
    g_pActivePCB = NULL;   // pcb already freed by lwIP
}

static void HandleParsedPdiMessage(const PDI_Message_t *rx)
{
    char buf[80];

    switch(rx->msgType)
    {
    case MSG_CMD_PDI_VERSION_CHECK:
        usprintf(buf, "PDI: 0x0101 CmdVersionCheck, ver=0x%02X, Rp=0x%04X\r\n", rx->versionCheckCmd.pdiVersionPrimary, rx->versionCheckCmd.primaryRandomNumberRp);
        UART7Send(buf);
        break;

    case MSG_PDI_VERSION_CHECK:
        usprintf(buf, "PDI: 0x0102 VersionCheck, result=0x%02X, ver=0x%02X\r\n", rx->versionCheck.resultPdiVersionCheck, rx->versionCheck.pdiVersionSecondary);
        UART7Send(buf);
        break;

    case MSG_HEART_BEAT:
        usprintf(buf, "PDI: 0x0103 HeartBeat, frame=%lu, seq=%u\r\n", (unsigned long)rx->heartBeat.frameNumber, rx->heartBeat.seqNumber);
        UART7Send(buf);
        break;

    case MSG_TRAIN_HANDOVER_REQUEST:
        usprintf(buf, "PDI: 0x0104 TrainHandoverReq, borderTag=0x%04X, MAsections=%u\r\n", rx->trainHandoverReq.borderRfidTag, rx->trainHandoverReq.maFromBorderTagSections);
        UART7Send(buf);
        break;

    case MSG_TRAIN_RRI:
        usprintf(buf, "PDI: 0x0105 TrainRRI, borderRfid=0x%04X, refProfileId=0x%02X, payloadLen=%lu\r\n", rx->trainRRI.borderRfid, rx->trainRRI.refProfileId);
        UART7Send(buf);
        break;

    case MSG_TRAIN_TAKEN_OVER:
        usprintf(buf, "PDI: 0x0106 TrainTakenOver, onboardId=%lu\r\n", (unsigned long)rx->trainTakenOver.onboardKavachId);
        UART7Send(buf);
        break;

    case MSG_TRAIN_HANDOVER_CANCELLATION:
        usprintf(buf, "PDI: 0x0107 TrainHandoverCancel, onboardId=%lu\r\n", (unsigned long)rx->trainHandoverCancel.onboardKavachId);
        UART7Send(buf);
        break;

    case MSG_TRAIN_LENGTH_INFORMATION:
        usprintf(buf, "PDI: 0x0108 TrainLengthInfo, status=0x%02X\r\n", rx->trainLengthInfo.trainLengthInfoStatus);
        UART7Send(buf);
        break;

    case MSG_TRAIN_LENGTH_ACK:
        usprintf(buf, "PDI: 0x0109 TrainLengthAck, status=0x%02X\r\n", rx->trainLengthAck.trainLengthInformation);
        UART7Send(buf);
        break;

    case MSG_TSL_ROUTE_REQUEST:
        usprintf(buf, "PDI: 0x010A TslRouteReq, tslRouteId=0x%02X\r\n", rx->tslRouteReq.tslRouteId);
        UART7Send(buf);
        break;

    case MSG_TSL_INFORMATION:
        usprintf(buf, "PDI: 0x010B TslInfo, reply=0x%02X\r\n", rx->tslInfo.tslRouteRequestReply);
        UART7Send(buf);
        break;

    case MSG_FIELD_ELEMENTS_STATUS_REQ:
        usprintf(buf, "PDI: 0x010C FieldElemStatusReq, seq=%u\r\n", rx->fieldElemStatusReq.seqNumber);
        UART7Send(buf);
        break;

    case MSG_FIELD_ELEMENTS_STATUS:
        usprintf(buf, "PDI: 0x010D FieldElemStatus, totalElems=%u, dataLen=%lu\r\n", rx->fieldElemStatus.totalFieldElements);
        UART7Send(buf);
        break;

    case MSG_TRAIN_HANDOVER_CANCEL_ACK:
        usprintf(buf, "PDI: 0x010E TrainHandoverCancelAck, onboardId=%lu\r\n", (unsigned long)rx->trainHandoverCancelAck.onboardKavachId);
        UART7Send(buf);
        break;

    default:
        UART7Send("PDI: unhandled message type in HandleParsedPdiMessage\r\n");
        break;
    }
}
PDI_Message_t rxMsg;
PDI_Header_t hdrMsg;

static bool NMS_ProcessAckBytes(const uint8_t *data, uint16_t len)
{
    uint16_t msg_len;
    uint16_t frame_len;
    uint32_t received_crc;
    uint32_t calculated_crc;

    /** Append incoming TCP bytes to the stream buffer. */
    if((NMS_ack_stream_len + len) > NMS_ACK_MAX_FRAME_SIZE)
    {
        NMS_ack_stream_len = 0U;
        return false;
    }

    memcpy(&NMS_ack_stream_buf[NMS_ack_stream_len], data, len);
    NMS_ack_stream_len += len;

    /** Need at least:
     * SOF         = 2 bytes
     * Message Type= 1 byte
     * Length      = 2 bytes */

    if(NMS_ack_stream_len < 5U)
    {
        return false;
    }

    /* Wait until SOF is found. Accept BBBB or AAAA as specified for the two channels. */

    if(!(((NMS_ack_stream_buf[0] == 0xAAU) && (NMS_ack_stream_buf[1] == 0xAAU))
            || ((NMS_ack_stream_buf[0] == 0xBBU) && (NMS_ack_stream_buf[1] == 0xBBU))))
    {
        /* Discard one byte and try again */
        memmove(NMS_ack_stream_buf, &NMS_ack_stream_buf[1], NMS_ack_stream_len - 1U);
        NMS_ack_stream_len--;
        return false;
    }

    /* Check ACK message type. This is the only protocol field we identify; no other ACK fields are parsed. */
    if(NMS_ack_stream_buf[2] != NMS_ACK_MSG_TYPE)
    {
        NMS_ack_stream_len = 0U;
        return false;
    }

    /* Message Length is measured from Message Type through CRC inclusive. */
    msg_len = (uint16_t)ReadBE(&NMS_ack_stream_buf[3], 2U);

    /* Minimum valid message: Message Type + Length + Sequence + System ID + Subsystem ID + Subsystem Type + CRC */
    if(msg_len < 15U)
    {
        NMS_ack_stream_len = 0U;
        return false;
    }

    /* Complete frame: SOF + Message Length */
    frame_len = 2U + msg_len;

    if(frame_len > NMS_ACK_MAX_FRAME_SIZE)
    {
        NMS_ack_stream_len = 0U;
        return false;
    }

    /* TCP may deliver only part of the ACK. */
    if(NMS_ack_stream_len < frame_len)
    {
        return false;
    }

    /* CRC occupies the last 4 bytes. */
    received_crc = ReadBE(&NMS_ack_stream_buf[frame_len - 4U], 4U);

    /* CRC excludes SOF. Start at Message Type [offset 2]. End immediately before CRC. */
    calculated_crc = CRC32_CCITT(&NMS_ack_stream_buf[2], msg_len - 4U);

    if(received_crc != calculated_crc)
    {
        UART7Send("NMS ACK: CRC ERROR\r\n");
        NMS_ack_stream_len = 0U;
        return false;
    }

    UART7Send("NMS ACK: CRC OK\r\n");

    /* Copy everything EXCEPT the 4-byte CRC.
     * Result:
     *   SOF
     *   Message Type
     *   Message Length
     *   Message Sequence
     *   NMS System ID
     *   KAVACH Subsystem ID
     *   KAVACH Subsystem Type */
    NMS_ack_payload_len = frame_len - 4U;

    memcpy(NMS_ack_payload, NMS_ack_stream_buf, NMS_ack_payload_len);

    /* Mark ACK ready for CAN transmission. */
    NMS_ack_ready = 1U;

    /* Clear processed frame. */
    if(NMS_ack_stream_len > frame_len)
    {
        memmove(NMS_ack_stream_buf, &NMS_ack_stream_buf[frame_len], NMS_ack_stream_len - frame_len);
        NMS_ack_stream_len -= frame_len;
    }
    else
    {
        NMS_ack_stream_len = 0U;
    }

    return true;
}

static bool NMS_SendAckOverCAN(const uint8_t *payload, uint16_t payload_len)
{
    uint8_t total_fragments;
    uint8_t seq_index;
    uint16_t offset;
    uint8_t data_len;

    if(payload_len == 0U)
    {
        return false;
    }

    total_fragments = (uint8_t)((payload_len + NMS_FRAGMENT_SIZE - 1U) /NMS_FRAGMENT_SIZE);
    if(total_fragments > 63U)
    {
        return false;
    }

    for(seq_index = 0U; seq_index < total_fragments; seq_index++)
    {
        memset(can_data, 0, sizeof(can_data));
        can_data[0] = (uint8_t)((NMS_PKT_TYPE & 0x0FU) | ((total_fragments & 0x0FU) << 4U));
        can_data[1] = (uint8_t)(((total_fragments >> 4U) & 0x03U) | ((seq_index & 0x3FU) << 2U));
        offset = (uint16_t)seq_index * NMS_FRAGMENT_SIZE;
        data_len = ((payload_len - offset) >= NMS_FRAGMENT_SIZE) ? NMS_FRAGMENT_SIZE : (uint8_t)(payload_len - offset);
        memcpy(&can_data[2], &payload[offset], data_len);

        /* TX object was configured in CAN_Init(). This call sends the current contents of can_data. */
        CANMessageSet(CAN0_BASE, NMS_CAN_TX_MSG_OBJ, &txMsg, MSG_OBJ_TYPE_TX);
    }
    return true;
}

err_t NMS_Ack_Recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err)
{
    uint8_t temp_buf[256];
    uint16_t copy_len;

    LWIP_UNUSED_ARG(arg);

    if(p == NULL)
    {
        UART7Send("NMS ACK: Peer disconnected\r\n");
        g_pClientPCB  = NULL;
        g_bConnected  = 0U;
        g_bConnecting = 0U;
        return ERR_OK;
    }

    if(err != ERR_OK)
    {
        pbuf_free(p);
        return err;
    }

    /* Inform TCP that data has been consumed. */
    tcp_recved(pcb, p->tot_len);
    copy_len = (p->tot_len > sizeof(temp_buf)) ? sizeof(temp_buf) : (uint16_t)p->tot_len;
    pbuf_copy_partial(p, temp_buf, copy_len, 0);

    /* CRC-check and strip CRC. */
    NMS_ProcessAckBytes(temp_buf, copy_len);
    pbuf_free(p);
    return ERR_OK;
}

//Receive Data Function
static err_t echo_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err)
{
    LWIP_UNUSED_ARG(arg);

    if(p == NULL)
    {
        UART7Send("RX: peer disconnected.\n");
        g_pActivePCB = NULL;
        tcp_close(pcb);
        return ERR_OK;
    }

    if(err != ERR_OK)
    {
        pbuf_free(p);
        return err;
    }

    tcp_recved(pcb, p->tot_len);

    char     *pcpayLoad = (char *)p->payload;
    uint32_t  ui32len    = p->tot_len;
    uint32_t  i;

    for(i = 0; i < ui32len && g_RecvBufLen < sizeof(g_RecvBuf) - 1; i++)
        g_RecvBuf[g_RecvBufLen++] = pcpayLoad[i];
    g_RecvBuf[g_RecvBufLen] = '\0';

    char buf[40];
    usprintf(buf, "RX: Received %d bytes.\n", ui32len);
    UART7Send(buf);

    if(ParsePdiMessage(g_RecvBuf, g_RecvBufLen, &rxMsg, &hdrMsg))
    {
        HandleParsedPdiMessage(&rxMsg);
    }

    // reset log so it doesn't overflow on long sessions
    g_RecvBufLen = 0;

    // Optional: echo back what was received
    uint32_t sendLen = (ui32len > tcp_sndbuf(pcb)) ? tcp_sndbuf(pcb) : ui32len;
    memcpy(g_pctcpBuffer, pcpayLoad, sendLen);

    pbuf_free(p);

    tcp_write(pcb, g_pctcpBuffer, sendLen, TCP_WRITE_FLAG_COPY);
    tcp_output(pcb);
    tcp_sent(pcb, echo_sent);

    return ERR_OK;
}

//When its get connected to the other side
static err_t echo_accept(void *arg, struct tcp_pcb *pcb, err_t err)
{
    LWIP_UNUSED_ARG(arg);
    LWIP_UNUSED_ARG(err);

    UART7Send("RX: Peer connected (inbound)!\n");

    g_pActivePCB = pcb;

    tcp_setprio(pcb, TCP_PRIO_MIN);
    tcp_recv(pcb, echo_recv);
    tcp_err(pcb, server_err_cb);

    return ERR_OK;
}

//Creates TCP Server
void echo_init(void)
{
    struct tcp_pcb *pcb = tcp_new();
    tcp_bind(pcb, IP_ADDR_ANY, TCP_PORT);
    pcb = tcp_listen(pcb);
    tcp_accept(pcb, echo_accept);
}

// UART7 init
void uart7_init(void)
{
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOC);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOC));

    SysCtlPeripheralEnable(SYSCTL_PERIPH_UART7);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_UART7));

    GPIOPinConfigure(GPIO_PC4_U7RX);
    GPIOPinConfigure(GPIO_PC5_U7TX);
    GPIOPinTypeUART(GPIO_PORTC_BASE, GPIO_PIN_4 | GPIO_PIN_5);

    UARTConfigSetExpClk(UART7_BASE, g_ui32SysClock, 115200, (UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE));
}

void PDI_InitMessages(void)
{
    // PDI Version Check Command (0x0101)
    memset(&PDI_Message.versionCheckCmd, 0, sizeof(PDI_Message.versionCheckCmd));

    PDI_Message.versionCheckCmd.hdr.specificProtocol = 0xF0;
    PDI_Message.versionCheckCmd.hdr.messageType = MSG_CMD_PDI_VERSION_CHECK;

    memcpy(PDI_Message.versionCheckCmd.hdr.senderId, "IN486__STCAS37##0005", PDI_SENDER_ID_LEN);
    memcpy(PDI_Message.versionCheckCmd.hdr.receiverId, "IN497__STCAS18##0008", PDI_RECEIVER_ID_LEN);

    PDI_Message.versionCheckCmd.hdr.messageLength = 0x0200;
    PDI_Message.versionCheckCmd.pdiVersionPrimary = 0x02;
    PDI_Message.versionCheckCmd.primaryRandomNumberRp = 0x1234;

    // PDI_VERSION_CHECK_MESSAGE
    memset(& PDI_Message.versionCheck,0,sizeof( PDI_Message.versionCheck));

    PDI_Message.versionCheck.hdr.specificProtocol      = 0xF0;
    PDI_Message.versionCheck.hdr.messageType   = MSG_PDI_VERSION_CHECK;

    memcpy(PDI_Message.versionCheck.hdr.senderId, "IN409__STCAS88##0015", PDI_SENDER_ID_LEN);
    memcpy(PDI_Message.versionCheck.hdr.receiverId, "IN123__STCAS93##0018", PDI_RECEIVER_ID_LEN);

    PDI_Message.versionCheck.hdr.messageLength = 0x0200;
    PDI_Message.versionCheck.pdiVersionSecondary = 0x02;
    PDI_Message.versionCheck.secondaryRandomNumberRs  = 0x2319;

    memcpy(PDI_Message.versionCheck.macCode, "1234", PDI_MAC_CODE_LEN);

    // Heart-beat (0x0103)
    memset(&PDI_Message.heartBeat, 0, sizeof(PDI_Message.heartBeat));

    PDI_Message.heartBeat.hdr.specificProtocol = 0xF0;
    PDI_Message.heartBeat.hdr.messageType = MSG_HEART_BEAT;

    memcpy(PDI_Message.heartBeat.hdr.senderId, "IN486__STCAS37##0005", PDI_SENDER_ID_LEN);
    memcpy(PDI_Message.heartBeat.hdr.receiverId, "IN497__STCAS18##0008", PDI_RECEIVER_ID_LEN);

    PDI_Message.heartBeat.hdr.messageLength = 0x0200;
    PDI_Message.heartBeat.frameNumber = 0x010203;
    PDI_Message.heartBeat.seqNumber = 0x0102;

    memcpy(PDI_Message.heartBeat.macCode, "1234", PDI_MAC_CODE_LEN);

    // Train Hand-over Request (0x0104)
    memset(&PDI_Message.trainHandoverReq, 0, sizeof(PDI_Message.trainHandoverReq));

    PDI_Message.trainHandoverReq.hdr.specificProtocol = 0xF0;
    PDI_Message.trainHandoverReq.hdr.messageType = MSG_TRAIN_HANDOVER_REQUEST;

    memcpy(PDI_Message.trainHandoverReq.hdr.senderId, "RADHA__STCAS37##0005", PDI_SENDER_ID_LEN);
    memcpy(PDI_Message.trainHandoverReq.hdr.receiverId, "KISHAN_STCAS18##0008", PDI_RECEIVER_ID_LEN);

    PDI_Message.trainHandoverReq.hdr.messageLength = 0x0200;
    PDI_Message.trainHandoverReq.frameNumber = 0x010205;
    PDI_Message.trainHandoverReq.seqNumber = 0x0109;
    PDI_Message.trainHandoverReq.borderRfidTag = 0xA1B1;
    PDI_Message.trainHandoverReq.maFromBorderTagSections = 0x05;
    PDI_Message.trainHandoverReq.distToBorderTag = 0x0486;

    memcpy(PDI_Message.trainHandoverReq.locoToStationPacket, "RADHAKISHANSHARMA1234", PDI_LOCO_TO_STN_PKT_LEN);
    memcpy(PDI_Message.trainHandoverReq.macCode, "1234", PDI_MAC_CODE_LEN);

    // Train RRI (0x0105)
    memset(&PDI_Message.trainRRI, 0, sizeof(PDI_Message.trainRRI));

    PDI_Message.trainRRI.hdr.specificProtocol = 0xF0;
    PDI_Message.trainRRI.hdr.messageType = MSG_TRAIN_RRI;

    memcpy(PDI_Message.trainRRI.hdr.senderId, "RADHA__STCAS37##0005", PDI_SENDER_ID_LEN);
    memcpy(PDI_Message.trainRRI.hdr.receiverId, "KISHAN_STCAS18##0008", PDI_RECEIVER_ID_LEN);

    PDI_Message.trainRRI.hdr.messageLength = 0x0200;
    PDI_Message.trainRRI.frameNumber = 0x010205;
    PDI_Message.trainRRI.seqNumber = 0x0109;
    PDI_Message.trainRRI.borderRfid = 0xA1B1;
    PDI_Message.trainRRI.refProfileId = 0x05;
    PDI_Message.trainRRI.onboardKavachId = 0x048667;

    /* Build a full RRI payload covering all 8 sub-packet types, so the
     * parser side (PDI_ParseRriPayload) has real MA/SSP/Gradient/LC/
     * Turnout/Tag-Linking/Track-Condition/TSR data to decode. In real
     * operation, only sub-packets that changed since the last MA are sent
     * (MA every cycle; others only when MA is extended/modified) - this is
     * just test/demo data exercising every type at once. */
//    PDI_RRI_Decoded_t rriTemplate;
//    memset(&rriTemplate, 0, sizeof(rriTemplate));
//    rriTemplate.count = 8;
//
//    /* 0: Movement Authority */
//    rriTemplate.subPackets[0].kind = PDI_RRI_DECODED_MA;
//    PDI_RRI_MovementAuthority_t *ma = &rriTemplate.subPackets[0].u.ma;
//    ma->frameOffset      = 0x3;
//    ma->destLocoSos       = 0x0;
//    ma->trainSectionType  = 0x1;
//    ma->curSigInfo        = 0x1A2B;
//    ma->curSigAspect      = 0x0B;
//    ma->nextSigAspect     = 0x0B;
//    ma->apprSigDist       = 500;
//    ma->authorityType     = 0x2;
//    ma->maWrtSig           = 2000;
//    ma->reqShortenMa      = 0;
//    ma->trnLenInfoSts     = 1;
//    ma->trnLenInfoType    = 0;
//    ma->refFrameNumTlm    = 12345;
//    ma->refOffsetIntTlm   = 42;
//    ma->nextStnComm       = 1;
//    ma->apprStnIlcIbsId   = 514;
//
//    /* 1: Static Speed Profile */
//    rriTemplate.subPackets[1].kind = PDI_RRI_DECODED_SSP;
//    PDI_RRI_StaticSpeedProfile_t *ssp = &rriTemplate.subPackets[1].u.ssp;
//    ssp->entryCount = 2;
//    ssp->entries[0].distance       = 100;
//    ssp->entries[0].speedClass     = 0;
//    ssp->entries[0].speedUniversal = 40;
//    ssp->entries[1].distance       = 500;
//    ssp->entries[1].speedClass     = 1;
//    ssp->entries[1].speedClassA    = 30;
//    ssp->entries[1].speedClassB    = 25;
//    ssp->entries[1].speedClassC    = 20;
//
//    /* 2: Gradient Profile */
//    rriTemplate.subPackets[2].kind = PDI_RRI_DECODED_GRAD;
//    PDI_RRI_GradientProfile_t *grad = &rriTemplate.subPackets[2].u.grad;
//    grad->entryCount = 2;
//    grad->entries[0].distance      = 200;
//    grad->entries[0].gdir          = 1;
//    grad->entries[0].gradientValue = 5;
//    grad->entries[1].distance      = 800;
//    grad->entries[1].gdir          = 0;
//    grad->entries[1].gradientValue = 3;
//
//    /* 3: LC Gate Profile */
//    rriTemplate.subPackets[3].kind = PDI_RRI_DECODED_LC;
//    PDI_RRI_LCGateProfile_t *lc = &rriTemplate.subPackets[3].u.lc;
//    lc->entryCount = 1;
//    lc->entries[0].distance       = 300;
//    lc->entries[0].idNumeric       = 45;
//    lc->entries[0].idAlphaSuffix   = 0;
//    lc->entries[0].manningType     = 0;
//    lc->entries[0].lcClass         = 1;
//    lc->entries[0].autoWhistleEn   = 1;
//    lc->entries[0].autoWhistleType = 0;
//
//    /* 4: Turnout Speed Profile */
//    rriTemplate.subPackets[4].kind = PDI_RRI_DECODED_TSP;
//    PDI_RRI_TurnoutSpeedProfile_t *tsp = &rriTemplate.subPackets[4].u.tsp;
//    tsp->toCount = 1;
//    tsp->entries[0].speed      = 6;      /* upto 30 kmph */
//    tsp->entries[0].diffDistTo = 150;
//    tsp->entries[0].lDist      = 50;
//
//    /* 5: Tag Linking Information */
//    rriTemplate.subPackets[5].kind = PDI_RRI_DECODED_TLI;
//    PDI_RRI_TagLinkingInfo_t *tli = &rriTemplate.subPackets[5].u.tli;
//    tli->distDupTag   = 2;
//    tli->routeRfidCnt = 2;
//    tli->routeEntries[0].distNxtRfid  = 100;
//    tli->routeEntries[0].nxtRfidTagId = 55;
//    tli->routeEntries[0].dupTagDir    = 0;
//    tli->routeEntries[1].distNxtRfid  = 200;
//    tli->routeEntries[1].nxtRfidTagId = 56;
//    tli->routeEntries[1].dupTagDir    = 1;
//    tli->absLocReset = 0;
//    tli->adjLineCnt  = 1;
//    tli->lineTin[0]  = 10;
//    tli->lineTin[1]  = 20;
//
//    /* 6: Track Condition Data */
//    rriTemplate.subPackets[6].kind = PDI_RRI_DECODED_TCD;
//    PDI_RRI_TrackConditionData_t *tcd = &rriTemplate.subPackets[6].u.tcd;
//    tcd->entryCount = 1;
//    tcd->entries[0].trackCondType = 0x6;   /* Sound horn */
//    tcd->entries[0].startDist     = 400;
//    tcd->entries[0].length        = 50;
//
//    /* 7: TSR Profile */
//    rriTemplate.subPackets[7].kind = PDI_RRI_DECODED_TSR;
//    PDI_RRI_TSRProfile_t *tsr = &rriTemplate.subPackets[7].u.tsr;
//    tsr->tsrStatus  = 2;   /* latest info */
//    tsr->entryCount = 1;
//    tsr->entries[0].tsrId          = 7;
//    tsr->entries[0].distance       = 600;
//    tsr->entries[0].length         = 100;
//    tsr->entries[0].tsrClass       = 0;
//    tsr->entries[0].universalSpeed = 4;    /* 5*4 = 20 kmph */
//    tsr->entries[0].whistle        = 1;

//    PDI_Message.trainRRI.payloadLen = PDI_BuildRriPayload(PDI_Message.trainRRI.payload, PDI_RRI_MAX_PAYLOAD, &rriTemplate);

    memcpy(PDI_Message.trainRRI.macCode, "1234", PDI_MAC_CODE_LEN);

    // Train Taken Over (0x0106)
    memset(&PDI_Message.trainTakenOver, 0, sizeof(PDI_Message.trainTakenOver));

    PDI_Message.trainTakenOver.hdr.specificProtocol = 0xF0;
    PDI_Message.trainTakenOver.hdr.messageType = MSG_TRAIN_TAKEN_OVER;

    memcpy(PDI_Message.trainTakenOver.hdr.senderId, "RADHA__STCAS37##0005", PDI_SENDER_ID_LEN);
    memcpy(PDI_Message.trainTakenOver.hdr.receiverId, "KISHAN_STCAS18##0008", PDI_RECEIVER_ID_LEN);

    PDI_Message.trainTakenOver.hdr.messageLength = 0x0200;
    PDI_Message.trainTakenOver.frameNumber = 0x010205;
    PDI_Message.trainTakenOver.seqNumber = 0x0109;
    PDI_Message.trainTakenOver.borderRfid = 0xA1B1;
    PDI_Message.trainTakenOver.onboardKavachId = 0x052345;

    memcpy(PDI_Message.trainTakenOver.macCode, "1234", PDI_MAC_CODE_LEN);

    // Train Handover Cancellation (0x0107)
    memset(&PDI_Message.trainHandoverCancel, 0, sizeof(PDI_Message.trainHandoverCancel));

    PDI_Message.trainHandoverCancel.hdr.specificProtocol = 0xF0;
    PDI_Message.trainHandoverCancel.hdr.messageType = MSG_TRAIN_HANDOVER_CANCELLATION;

    memcpy(PDI_Message.trainHandoverCancel.hdr.senderId, "RADHA__STCAS37##0005", PDI_SENDER_ID_LEN);
    memcpy(PDI_Message.trainHandoverCancel.hdr.receiverId, "KISHAN_STCAS18##0008", PDI_RECEIVER_ID_LEN);

    PDI_Message.trainHandoverCancel.hdr.messageLength = 0x0200;
    PDI_Message.trainHandoverCancel.frameNumber = 0x010205;
    PDI_Message.trainHandoverCancel.seqNumber = 0x0109;
    PDI_Message.trainHandoverCancel.borderRfidTag = 0xA1B1;
    PDI_Message.trainHandoverCancel.onboardKavachId = 0x053456;

    memcpy(PDI_Message.trainHandoverCancel.macCode, "1234", PDI_MAC_CODE_LEN);

    // Train Length Info (0x0108)
    memset(&PDI_Message.trainLengthInfo, 0, sizeof(PDI_Message.trainLengthInfo));

    PDI_Message.trainLengthInfo.hdr.specificProtocol = 0xF0;
    PDI_Message.trainLengthInfo.hdr.messageType = MSG_TRAIN_LENGTH_INFORMATION;

    memcpy(PDI_Message.trainLengthInfo.hdr.senderId, "RADHA__STCAS37##0005", PDI_SENDER_ID_LEN);
    memcpy(PDI_Message.trainLengthInfo.hdr.receiverId, "KISHAN_STCAS18##0008", PDI_RECEIVER_ID_LEN);

    PDI_Message.trainLengthInfo.hdr.messageLength = 0x0200;
    PDI_Message.trainLengthInfo.frameNumber = 0x010205;
    PDI_Message.trainLengthInfo.seqNumber = 0x0109;
    PDI_Message.trainLengthInfo.borderRfidTag = 0xA1B1;
    PDI_Message.trainLengthInfo.onboardKavachId = 0x051254;
    PDI_Message.trainLengthInfo.trainLengthInfoStatus = 0x04;
    PDI_Message.trainLengthInfo.trainLengthMeasurementFrame = 0x048612;
    PDI_Message.trainLengthInfo.trainLengthMeasurementFrameOffset = 0x32;

    memcpy(PDI_Message.trainLengthInfo.macCode, "1234", PDI_MAC_CODE_LEN);

    // Train Length Ack (0x0109)
    memset(&PDI_Message.trainLengthAck, 0, sizeof(PDI_Message.trainLengthAck));

    PDI_Message.trainLengthAck.hdr.specificProtocol = 0xF0;
    PDI_Message.trainLengthAck.hdr.messageType = MSG_TRAIN_LENGTH_ACK;

    memcpy(PDI_Message.trainLengthAck.hdr.senderId, "RADHA__STCAS37##0005", PDI_SENDER_ID_LEN);
    memcpy(PDI_Message.trainLengthAck.hdr.receiverId, "KISHAN_STCAS18##0008", PDI_RECEIVER_ID_LEN);

    PDI_Message.trainLengthAck.hdr.messageLength = 0x0200;
    PDI_Message.trainLengthAck.frameNumber = 0x010205;
    PDI_Message.trainLengthAck.seqNumber = 0x0109;
    PDI_Message.trainLengthAck.borderRfidTag = 0xA1B1;
    PDI_Message.trainLengthAck.onboardKavachId = 0x0534233;
    PDI_Message.trainLengthAck.trainLengthInformation = 0x11;

    memcpy(PDI_Message.trainLengthAck.macCode, "1234", PDI_MAC_CODE_LEN);

    // TSL Route Request (0x010A)
    memset(&PDI_Message.tslRouteReq, 0, sizeof(PDI_Message.tslRouteReq));

    PDI_Message.tslRouteReq.hdr.specificProtocol = 0xF0;
    PDI_Message.tslRouteReq.hdr.messageType = MSG_TSL_ROUTE_REQUEST;

    memcpy(PDI_Message.tslRouteReq.hdr.senderId, "RADHA__STCAS37##0005", PDI_SENDER_ID_LEN);
    memcpy(PDI_Message.tslRouteReq.hdr.receiverId, "KISHAN_STCAS18##0008", PDI_RECEIVER_ID_LEN);

    PDI_Message.tslRouteReq.hdr.messageLength = 0x0200;
    PDI_Message.tslRouteReq.frameNumber = 0x010205;
    PDI_Message.tslRouteReq.seqNumber = 0x0109;
    PDI_Message.tslRouteReq.borderRfidTag = 0xA1B1;
    PDI_Message.tslRouteReq.onboardKavachId = 0x152312;
    PDI_Message.tslRouteReq.tslRouteId = 0x0486;

    memcpy(PDI_Message.tslRouteReq.macCode, "1234", PDI_MAC_CODE_LEN);

    // TSL Info (0x010B)
    memset(&PDI_Message.tslInfo, 0, sizeof(PDI_Message.tslInfo));

    PDI_Message.tslInfo.hdr.specificProtocol = 0xF0;
    PDI_Message.tslInfo.hdr.messageType = MSG_TSL_INFORMATION;

    memcpy(PDI_Message.tslInfo.hdr.senderId, "RADHA__STCAS37##0005", PDI_SENDER_ID_LEN);
    memcpy(PDI_Message.tslInfo.hdr.receiverId, "KISHAN_STCAS18##0008", PDI_RECEIVER_ID_LEN);

    PDI_Message.tslInfo.hdr.messageLength = 0x0200;
    PDI_Message.tslInfo.frameNumber = 0x010205;
    PDI_Message.tslInfo.seqNumber = 0x0109;
    PDI_Message.tslInfo.borderRfidTag = 0xA1B1;
    PDI_Message.tslInfo.onboardKavachId = 0x051234;
    PDI_Message.tslInfo.tslRouteRequestReply = 0x06;

    memcpy(PDI_Message.tslInfo.macCode, "1234", PDI_MAC_CODE_LEN);

    // Field Element Status Req(0x010C)
    memset(&PDI_Message.fieldElemStatusReq, 0, sizeof(PDI_Message.trainHandoverReq));

    PDI_Message.fieldElemStatusReq.hdr.specificProtocol = 0xF0;
    PDI_Message.fieldElemStatusReq.hdr.messageType = MSG_FIELD_ELEMENTS_STATUS_REQ;

    memcpy(PDI_Message.fieldElemStatusReq.hdr.senderId, "RADHA__STCAS37##0005", PDI_SENDER_ID_LEN);
    memcpy(PDI_Message.fieldElemStatusReq.hdr.receiverId, "KISHAN_STCAS18##0008", PDI_RECEIVER_ID_LEN);

    PDI_Message.fieldElemStatusReq.hdr.messageLength = 0x0200;
    PDI_Message.fieldElemStatusReq.frameNumber = 0x010205;
    PDI_Message.fieldElemStatusReq.seqNumber = 0x0109;

    memcpy(PDI_Message.fieldElemStatusReq.macCode, "1234", PDI_MAC_CODE_LEN);

    // Field Element Status (0x010D)
    memset(&PDI_Message.fieldElemStatus, 0, sizeof(PDI_Message.trainHandoverReq));

    PDI_Message.fieldElemStatus.hdr.specificProtocol = 0xF0;
    PDI_Message.fieldElemStatus.hdr.messageType = MSG_FIELD_ELEMENTS_STATUS;

    memcpy(PDI_Message.fieldElemStatus.hdr.senderId, "RADHA__STCAS37##0005", PDI_SENDER_ID_LEN);
    memcpy(PDI_Message.fieldElemStatus.hdr.receiverId, "KISHAN_STCAS18##0008", PDI_RECEIVER_ID_LEN);

    PDI_Message.fieldElemStatus.hdr.messageLength = 0x0200;
    PDI_Message.fieldElemStatus.frameNumber = 0x010205;
    PDI_Message.fieldElemStatus.seqNumber = 0x0109;
    PDI_Message.fieldElemStatus.totalFieldElements = 0xA1B1;

    memcpy(PDI_Message.fieldElemStatus.fieldElementsData, "KISHAN_STCAS18##0008", 21);      //need to know this
    memcpy(PDI_Message.fieldElemStatus.macCode, "1234", PDI_MAC_CODE_LEN);

    // Train Handover Cancel Ack (0x010E)
    memset(&PDI_Message.trainHandoverCancelAck, 0, sizeof(PDI_Message.trainHandoverCancelAck));

    PDI_Message.trainHandoverCancelAck.hdr.specificProtocol = 0xF0;
    PDI_Message.trainHandoverCancelAck.hdr.messageType = MSG_TRAIN_HANDOVER_CANCEL_ACK;

    memcpy(PDI_Message.trainHandoverCancelAck.hdr.senderId, "RADHA__STCAS37##0005", PDI_SENDER_ID_LEN);
    memcpy(PDI_Message.trainHandoverCancelAck.hdr.receiverId, "KISHAN_STCAS18##0008", PDI_RECEIVER_ID_LEN);

    PDI_Message.trainHandoverCancelAck.hdr.messageLength = 0x0200;
    PDI_Message.trainHandoverCancelAck.frameNumber = 0x010205;
    PDI_Message.trainHandoverCancelAck.seqNumber = 0x0109;
    PDI_Message.trainHandoverCancelAck.borderRfidTag = 0xA1B1;
    PDI_Message.trainHandoverCancelAck.onboardKavachId = 0x05;

    memcpy(PDI_Message.trainHandoverCancelAck.macCode, "1234", PDI_MAC_CODE_LEN);
}


void NMS_CAN_ProcessFrame(uint8_t *data)
{
    uint8_t pkt_type;
    uint8_t seq_total;
    uint8_t seq_index;
    uint16_t offset;
    uint8_t i;

    /* Byte 0:
     * Bits 3:0 = PKT_TYPE
     * Bits 7:4 = SEQ_TOTAL[3:0] */
    pkt_type = data[0] & 0x0FU;

    /* Byte 1:
     * Bits 1:0 = SEQ_TOTAL[5:4]
     * Bits 7:2 = SEQ_INDEX */
    seq_total = ((data[0] >> 4U) & 0x0FU) | ((data[1] & 0x03U) << 4U);
    seq_index = (data[1] >> 2U) & 0x3FU;

    /* Check packet type */
    if(pkt_type != NMS_PKT_TYPE)
    {
        return;
    }

    /* Valid fragment index = 0,1,2, ... 63 */
    if((seq_total == 0U) || (seq_index >= NMS_TOTAL_FRAGMENTS) || (seq_index >= seq_total))
    {
        return;
    }

    /* Frame 0 starts a new packet */
    if(seq_index == 0U)
    {
        NMS_received_mask = 0U;
        NMS_rx_active = 1U;
    }

    /* If packet isn't active, reject frame. */
    if(!NMS_rx_active)
    {
        return;
    }

    /* Ignore duplicate frame */
    if(NMS_received_mask & (1ULL << seq_index))
    {
        return;
    }

    /* Determine payload offset:
     * Frame 0 -> 0
     * Frame 1 -> 6
     * Frame 2 -> 12
     * .... etc*/
    offset = seq_index * NMS_FRAGMENT_SIZE;

    /* Copy bytes 2-7 */
    for(i = 0U; i < NMS_FRAGMENT_SIZE; i++)
    {
        NMS_payload[offset + i] = data[2U + i];
    }

    /* Mark fragment received */
    NMS_received_mask |= (1ULL << seq_index);

    /* Check all three frames */
    if(NMS_received_mask == ((1ULL << seq_total) - 1))
    {
        NMS_rx_active = 0U;
        NMS_payload_len = (uint16_t)seq_total * NMS_FRAGMENT_SIZE;
        NMS_packet_count++;
        NMS_packet_ready = 1U;
    }
}

/* ============================================================
 * CAN RX INTERRUPT HANDLER
 * ============================================================ */

void CAN0IntHandler(void)
{
    uint32_t cause;
    /*Determine interrupt source */
    cause = CANIntStatus(CAN0_BASE, CAN_INT_STS_CAUSE);

    /** --------------------------------------------------------
     * CAN CONTROLLER STATUS INTERRUPT
     * --------------------------------------------------------*/\

     if(cause == CAN_INT_INTID_STATUS)
     {
         volatile uint32_t status;
         status = CANStatusGet(CAN0_BASE, CAN_STS_CONTROL);
         /** Store/debug status if required. */
         (void)status;
     }

     /** --------------------------------------------------------
      * SMOCIP MESSAGE OBJECT 21
      * --------------------------------------------------------*/
     else if(cause == NMS_CAN_MSG_OBJ)
     {
         //        tCANMsgObject NMS_CAN_rxMsg;
         memset(&NMS_CAN_rxMsg, 0, sizeof(NMS_CAN_rxMsg));
         /** Receive buffer */
         NMS_CAN_rxMsg.pui8MsgData = NMS_can_rx_data;

         /** Get received CAN message */
         CANMessageGet(CAN0_BASE, NMS_CAN_MSG_OBJ, &NMS_CAN_rxMsg, true);

         /** Count received CAN frame */
         NMS_can_frame_count++;

         /** Process SMOCIP frame */
         NMS_CAN_ProcessFrame(NMS_can_rx_data);

         CANIntClear(CAN0_BASE, NMS_CAN_MSG_OBJ);
     }
}

void CAN_Init(uint32_t sysClock)
{
    /** Enable peripherals   */
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOA);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_CAN0);

    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOA));
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_CAN0));

    /** CAN0:
     * PA0 = CAN0RX
     * PA1 = CAN0TX */
    GPIOPinConfigure(GPIO_PA0_CAN0RX);
    GPIOPinConfigure(GPIO_PA1_CAN0TX);
    GPIOPinTypeCAN(GPIO_PORTA_BASE, GPIO_PIN_0 | GPIO_PIN_1);

    /** Initialize CAN */
    CANInit(CAN0_BASE);

    /** 500 kbps */
    CANBitRateSet(CAN0_BASE, sysClock, 500000U);

    /** Register CAN0 ISR */
    CANIntRegister(CAN0_BASE, CAN0IntHandler);
    CANIntEnable(CAN0_BASE, CAN_INT_MASTER | CAN_INT_ERROR | CAN_INT_STATUS);
    IntEnable(INT_CAN0);

    /** Enable CAN controller */
    CANEnable(CAN0_BASE);

    /** Configure Message Object 21
     * Extended CAN ID = 0x220 */

    NMS_CAN_rxMsg.ui32MsgID = NMS_CAN_ID;
    NMS_CAN_rxMsg.ui32MsgIDMask = 0x1FFFFFFFU;
    NMS_CAN_rxMsg.ui32Flags = MSG_OBJ_RX_INT_ENABLE | MSG_OBJ_USE_ID_FILTER | MSG_OBJ_EXTENDED_ID;
    NMS_CAN_rxMsg.ui32MsgLen = 8U;
    NMS_CAN_rxMsg.pui8MsgData = NMS_can_rx_data;

    CANMessageSet(CAN0_BASE, NMS_CAN_MSG_OBJ, &NMS_CAN_rxMsg, MSG_OBJ_TYPE_RX);

    txMsg.ui32MsgID = NMS_CAN_TX_ID;       /* Example CAN TX ID */
    txMsg.ui32MsgIDMask = 0U;
    txMsg.ui32Flags = MSG_OBJ_EXTENDED_ID;
    txMsg.ui32MsgLen = 8U;
    txMsg.pui8MsgData = can_data;

    CANMessageSet(CAN0_BASE, NMS_CAN_TX_MSG_OBJ, &txMsg, MSG_OBJ_TYPE_TX);
}

// Main
int main(void)
{
    g_ui32SysClock = SysCtlClockFreqSet((SYSCTL_XTAL_25MHZ | SYSCTL_OSC_MAIN | SYSCTL_USE_PLL | SYSCTL_CFG_VCO_240), 120000000);
    uart7_init();
    CAN_Init(g_ui32SysClock);
    //    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOA);
    //    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOA));

    // RS485 DE pin (PA5)
    GPIOPinTypeGPIOOutput(GPIO_PORTA_BASE, GPIO_PIN_5);
    GPIOPinWrite(GPIO_PORTA_BASE, GPIO_PIN_5, GPIO_PIN_5);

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

    uint32_t local_ip = (uint32_t)((LOCAL_IP_0 << 24) | (LOCAL_IP_1 << 16) | (LOCAL_IP_2 << 8)  |  LOCAL_IP_3);

    // 255.255.255.0 // no gateway
    lwIPInit(g_ui32SysClock,MAC_Addr, local_ip, 0xFFFFFF00, 0, IPADDR_USE_STATIC);
    delay_ms(1000);

    char buf[50];
    usprintf(buf, "IP = %08X\r\n", g_sNetIF.ip_addr.addr);
    UART7Send(buf);

    // Start the RX server (listen for peer's inbound connection)
    echo_init();

    // Kick off the first TX connection attempt
    tcp_client_connect();
    MAP_IntPrioritySet(INT_EMAC0,     ETHERNET_INT_PRIORITY);
    MAP_IntPrioritySet(FAULT_SYSTICK, SYSTICK_INT_PRIORITY);

    //    uint32_t loopCount = 0;
    PDI_InitMessages();
    while(1)
    {
        /* --------------------------------------------------
         * 1 ms TASK
         * -------------------------------------------------- */
        if(flag_1ms)
        {
            flag_1ms = 0U;
            /* Very fast periodic processing */
        }

        /* --------------------------------------------------
         * 5 ms TASK
         * -------------------------------------------------- */
        if(flag_5ms)
        {
            flag_5ms = 0U;
            // Retry the outbound (TX) connection if it's down
            if(!g_bConnected && !g_bConnecting)
            {
                tcp_client_connect();
            }
            /* 5 ms processing */
        }

        /* --------------------------------------------------
         * 10 ms TASK
         * -------------------------------------------------- */
        if(flag_10ms)
        {
            flag_10ms = 0U;
            if(NMS_packet_ready && g_bConnected)
            {
                uint16_t txLen;
                uint32_t crc;

                /* Copy assembled CAN payload */
                txLen = NMS_payload_len;
                memcpy(txBuf, (const void *)NMS_payload, txLen);

                /* Calculate CRC over payload */
                crc = CRC32_CCITT(txBuf, txLen);

                /* Append CRC - MSB first */
                txBuf[txLen + 0U] = (uint8_t)((crc >> 24U) & 0xFFU);
                txBuf[txLen + 1U] = (uint8_t)((crc >> 16U) & 0xFFU);
                txBuf[txLen + 2U] = (uint8_t)((crc >> 8U) & 0xFFU);
                txBuf[txLen + 3U] = (uint8_t)(crc & 0xFFU);

                /* Total Ethernet payload = CAN payload + 4 CRC bytes */
                txLen += 4U;
                if(TCP_Transmit(txBuf, txLen))
                {
                    NMS_packet_ready = 0U;
                }
            }

            if(NMS_ack_ready)
            {
                if(NMS_SendAckOverCAN(NMS_ack_payload, NMS_ack_payload_len))
                {
                    NMS_ack_ready = 0U;
                }
            }
            /* 10 ms processing */
        }

        /* --------------------------------------------------
         * 100 ms TASK
         * -------------------------------------------------- */
        if(flag_100ms)
        {
            flag_100ms = 0U;
            /* 100 ms processing */
        }

        /* --------------------------------------------------
         * 1 SECOND TASK
         * -------------------------------------------------- */
        if(flag_1sec)
        {
            flag_1sec = 0U;
            /* 1 second processing */
        }

        ////  Transmit periodically once connected
        //if(g_bConnected && pdi_command_message_received == false && versioncheckok == false)
        //{
        //PDI_Message.msgType = MSG_CMD_PDI_VERSION_CHECK;
        //len = BuildPdiMessage(txBuf, &PDI_Message);
        //TCP_Transmit(txBuf, len);
        //}
        //
        //if(g_bConnected && versioncheckok == true )
        //{
        //PDI_Message.msgType = MSG_HEART_BEAT;
        //len = BuildPdiMessage(txBuf, &PDI_Message);
        //TCP_Transmit(txBuf, len);
        //heartbeat_ok = true;
        //}
        //
        //if(g_bConnected && versioncheckok == true && heartbeat_ok == true && train_taken_over_received == false  )
        //{
        //PDI_Message.msgType = MSG_TRAIN_HANDOVER_REQUEST;
        //len = BuildPdiMessage(txBuf, &PDI_Message);
        //TCP_Transmit(txBuf, len);
        //train_taken_over_received  = true;
        //}
        //
        //if(g_bConnected && versioncheckok == true && heartbeat_ok == true && train_taken_over_received == false  )
        //{
        //PDI_Message.msgType = MSG_TRAIN_HANDOVER_REQUEST;
        //len = BuildPdiMessage(txBuf, &PDI_Message);
        //TCP_Transmit(txBuf, len);
        //}

    }
}
