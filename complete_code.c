/* TM4C NMS gateway: CAN packets to Ethernet, Ethernet acknowledgements to CAN. */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "inc/hw_ints.h"
#include "inc/hw_memmap.h"
#include "inc/hw_can.h"
#include "inc/hw_emac.h"
#include "driverlib/flash.h"
#include "driverlib/emac.h"
#include "driverlib/gpio.h"
#include "driverlib/interrupt.h"
#include "driverlib/rom.h"
#include "driverlib/rom_map.h"
#include "driverlib/sysctl.h"
#include "driverlib/systick.h"
#include "driverlib/can.h"
#include "drivers/pinout.h"
#include "lwip/tcp.h"
#include "lwip/ip.h"
#include "utils/lwiplib.h"
#include "utils/ustdlib.h"
#include "driverlib/pin_map.h"
#include "driverlib/uart.h"
#include "lwip/inet.h"
#include "nms_store.h"
#include "peripheral_dedup.h"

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

#define NMS_TCP_PORT 23

//1ms tick
#define SYSTICKHZ               1000
#define SYSTICKMS               (1000 / SYSTICKHZ)

#define SYSTICK_INT_PRIORITY    0x80
#define ETHERNET_INT_PRIORITY   0xC0

#define NMS_CAN_ID_BASE         0x220U
#define NMS_CAN_ID_MASK         0x1FFFFFFCUL
#define NMS_CAN_MSG_OBJ         20U
#define NMS_ACK_ENVELOPE_TYPE  0x01U
#define NMS_TOTAL_FRAGMENTS    64U
#define NMS_PAYLOAD_SIZE       384U
#define NMS_FRAGMENT_SIZE      6U

#define NMS_ACK_MAX_FRAME_SIZE    64U
#define NMS_ACK_STREAM_SIZE       256U
#define NMS_ACK_MSG_TYPE          0x1FU
#define CLIENT_RETRY_DELAY_MS     1000U
#define CLIENT_CONNECT_TIMEOUT_MS 5000U
#define CLIENT_KEEPALIVE_IDLE_MS  5000U
#define CLIENT_KEEPALIVE_INTVL_MS 1000U
#define CLIENT_KEEPALIVE_PROBES   3U
#define NMS_CAN_TX_ID              0x224U
#define NMS_CAN_TX_MSG_OBJ         25U
#define NMS_LOCAL_ACK_MSG_OBJ      24U
#define NMS_LOCAL_ACK_ACTION       0x01U
#define NMS_LOCAL_ACK_STATUS_OK    0x00U
#define NMS_ACK_TIMEOUT_MS          5000U
#define NMS_DEDUP_ENTRY_COUNT       8U
/* A logical message/function identifier.  It deliberately does not contain
 * the CPU CAN ID or CAN-bus number, so all redundant physical paths compare
 * as copies of the same NMS message. */
#define NMS_DEDUP_LOGICAL_KEY       0x4E4D5301UL

/* Test-server compatibility only.  The current bench server always returns
 * ACK sequence 0x0001 instead of echoing the transmitted message sequence.
 * Since this client permits only one message in flight, that fixed ACK can
 * safely retire the current message during bench testing.  Set this to 0U
 * for production so that only an exact sequence match is accepted. */
#define NMS_TEST_FIXED_ACK_ENABLE    1U
#define NMS_TEST_FIXED_ACK_SEQUENCE  0x0001U

uint8_t  NMS_ack_stream_buf[NMS_ACK_STREAM_SIZE];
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

static volatile uint8_t NMS_store_ready = 0U;
static volatile uint8_t NMS_inflight = 0U;
static volatile uint16_t NMS_inflight_timeout_ms = 0U;
static NMSStoreHandle NMS_inflight_handle = NMS_STORE_INVALID_HANDLE;
static uint16_t NMS_inflight_message_sequence = 0U;
static uint8_t NMS_inflight_stored = 0U;
static uint8_t NMS_direct_retry_ready = 0U;
static uint8_t NMS_direct_payload[NMS_PAYLOAD_SIZE];
static uint16_t NMS_direct_payload_len = 0U;
static PeripheralDedupContext NMS_dedup_context;
static PeripheralDedupEntry NMS_dedup_entries[NMS_DEDUP_ENTRY_COUNT];
static uint8_t NMS_dedup_payload_storage[NMS_DEDUP_ENTRY_COUNT]
                                               [NMS_PAYLOAD_SIZE];
static uint8_t NMS_dedup_ready = 0U;
static volatile uint8_t NMS_duplicate_ack_pending = 0U;
static volatile uint8_t NMS_rx_transaction_id = 0U;
static volatile uint8_t NMS_packet_transaction_id = 0U;
static volatile uint8_t NMS_duplicate_transaction_id = 0U;
static volatile uint32_t NMS_rx_source_can_id = NMS_CAN_ID_BASE;
static volatile uint32_t NMS_packet_source_can_id = NMS_CAN_ID_BASE;
static volatile uint32_t NMS_duplicate_source_can_id = NMS_CAN_ID_BASE;

tCANMsgObject NMS_CAN_rxMsg;
tCANMsgObject txMsg;
tCANMsgObject NMS_local_ack_tx_msg;

uint8_t can_data[8];
uint8_t NMS_can_tx_payload[NMS_ACK_MAX_FRAME_SIZE];
volatile uint16_t NMS_can_tx_payload_len = 0U;
volatile uint8_t NMS_can_tx_total_fragments = 0U;
volatile uint8_t NMS_can_tx_next_fragment = 0U;
volatile uint8_t NMS_can_tx_active = 0U;

uint8_t NMS_local_ack_data[8];

uint32_t g_ui32SysClock;
uint32_t IP_Addr = 0;

uint32_t ui32User0, ui32User1;
uint8_t  MAC_Addr[6];

// NMS Ethernet client state
struct tcp_pcb *g_pClientPCB   = NULL;   // PCB used while attempting/holding outbound connection
volatile uint8_t g_bConnected  = 0;
volatile uint8_t g_bConnecting = 0;
volatile uint8_t g_bLinkUp = 0U;
volatile uint16_t g_client_retry_ms = 0U;
volatile uint16_t g_client_connect_timeout_ms = 0U;

// NMS Ethernet transmit buffer
uint8_t txBuf[512];

//volatile uint32_t tick_1ms   = 0U;
volatile uint32_t g_system_ms = 0U;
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
void UART7Send(char *p);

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

static PeripheralDedupResult NMS_ClassifyMessage(uint8_t transaction_id,
                                                 const uint8_t *payload,
                                                 uint16_t payload_len)
{
    if(NMS_dedup_ready == 0U)
    {
        /* De-duplication must not stop delivery if its configuration fails. */
        return PERIPHERAL_DEDUP_NEW;
    }

    return PeripheralDedup_Classify(&NMS_dedup_context,
                                    NMS_DEDUP_LOGICAL_KEY,
                                    transaction_id, payload, payload_len);
}

static void NMS_RecordAcceptedMessage(uint8_t transaction_id,
                                      const uint8_t *payload,
                                      uint16_t payload_len)
{
    if((NMS_dedup_ready != 0U) &&
       !PeripheralDedup_Commit(&NMS_dedup_context,
                               NMS_DEDUP_LOGICAL_KEY,
                               transaction_id, payload, payload_len))
    {
        UART7Send("NMS dedup: commit failed\r\n");
    }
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
    g_system_ms++;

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

static void client_schedule_retry(void)
{
    g_pClientPCB = NULL;
    g_bConnected = 0U;
    g_bConnecting = 0U;
    g_client_connect_timeout_ms = 0U;
    g_client_retry_ms = CLIENT_RETRY_DELAY_MS;
    NMS_ack_stream_len = 0U;
}

static void client_abort_and_retry(struct tcp_pcb *pcb)
{
    if(pcb != NULL)
    {
        tcp_arg(pcb, NULL);
        tcp_recv(pcb, NULL);
        tcp_sent(pcb, NULL);
        tcp_poll(pcb, NULL, 0U);
        tcp_err(pcb, NULL);
        tcp_abort(pcb);
    }

    client_schedule_retry();
}

static bool EthernetLinkIsUp(void)
{
    uint16_t phy_status;

    /* BMSR link status is latched low, so read twice for current state. */
    (void)MAP_EMACPHYRead(EMAC0_BASE, PHY_PHYS_ADDR, EPHY_BMSR);
    phy_status = MAP_EMACPHYRead(EMAC0_BASE, PHY_PHYS_ADDR, EPHY_BMSR);
    return ((phy_status & EPHY_BMSR_LINKSTAT) != 0U);
}

static void client_err_cb(void *arg, err_t err)
{
    LWIP_UNUSED_ARG(arg);
    LWIP_UNUSED_ARG(err);

    // lwIP already freed the pcb when tcp_err fires - never reference it again
    UART7Send("Client TCP error - will retry connect\r\n");

    client_schedule_retry();
}

static err_t client_connected(void *arg, struct tcp_pcb *pcb, err_t err)
{
    LWIP_UNUSED_ARG(arg);

    if(err == ERR_OK)
    {
        UART7Send("Connected to peer (TX link up)\r\n");
        g_pClientPCB = pcb;
        g_bConnected  = 1;
        g_bConnecting = 0;
        g_client_retry_ms = 0U;
        g_client_connect_timeout_ms = 0U;
        /* Receive ACK on same TCP connection */
        tcp_recv(pcb, NMS_Ack_Recv);
        ip_set_option(pcb, SOF_KEEPALIVE);
        pcb->keep_idle = CLIENT_KEEPALIVE_IDLE_MS;
        pcb->keep_intvl = CLIENT_KEEPALIVE_INTVL_MS;
        pcb->keep_cnt = CLIENT_KEEPALIVE_PROBES;
    }
    else
    {
        UART7Send("Connect failed\r\n");
        client_abort_and_retry(pcb);
        return ERR_ABRT;
    }

    return err;
}

static void tcp_client_connect(void)
{
    ip_addr_t peer_ip;
    err_t connect_err;

    if(g_bConnected || g_bConnecting)
        return;   // already connected / already trying

    if(g_bLinkUp == 0U)
        return;

    if(g_client_retry_ms != 0U)
        return;

    IP4_ADDR(&peer_ip, PEER_IP_0, PEER_IP_1, PEER_IP_2, PEER_IP_3);

    g_pClientPCB = tcp_new();
    if(g_pClientPCB == NULL)
    {
        UART7Send("tcp_new (client) failed\r\n");
        g_client_retry_ms = CLIENT_RETRY_DELAY_MS;
        return;
    }

    tcp_err(g_pClientPCB, client_err_cb);

    g_bConnecting = 1;
    g_client_connect_timeout_ms = CLIENT_CONNECT_TIMEOUT_MS;
    UART7Send("Connecting to peer...\r\n");

    connect_err = tcp_connect(g_pClientPCB, &peer_ip, NMS_TCP_PORT, client_connected);
    if(connect_err != ERR_OK)
    {
        UART7Send("tcp_connect call failed\r\n");
        client_abort_and_retry(g_pClientPCB);
    }
}

// NMS Ethernet transmission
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
        if((err != ERR_MEM) && (err != ERR_BUF))
        {
            client_abort_and_retry(g_pClientPCB);
        }
        return false;
    }

    err = tcp_output(g_pClientPCB);

    if(err != ERR_OK)
    {
        UART7Send("TX: tcp_output failed\r\n");
        if((err != ERR_MEM) && (err != ERR_BUF))
        {
            client_abort_and_retry(g_pClientPCB);
        }
        return false;
    }

    UART7Send("TX: Sent\r\n");
    return true;
}

static bool NMS_BuildTcpFrame(const uint8_t *payload, uint16_t payload_len,
                              uint16_t *frame_len)
{
    uint32_t crc;

    if((payload == NULL) || (frame_len == NULL) || (payload_len < 2U) ||
       ((payload_len + 4U) > sizeof(txBuf)))
    {
        return false;
    }

    memcpy(txBuf, payload, payload_len);
    crc = CRC32_CCITT(&txBuf[2], (uint16_t)(payload_len - 2U));
    txBuf[payload_len + 0U] = (uint8_t)((crc >> 24U) & 0xFFU);
    txBuf[payload_len + 1U] = (uint8_t)((crc >> 16U) & 0xFFU);
    txBuf[payload_len + 2U] = (uint8_t)((crc >> 8U) & 0xFFU);
    txBuf[payload_len + 3U] = (uint8_t)(crc & 0xFFU);
    *frame_len = payload_len + 4U;
    return true;
}

// NMS acknowledgement handling
static bool NMS_ProcessAckBytes(const uint8_t *data, uint16_t len)
{
    uint16_t msg_len;
    uint16_t frame_len;
    uint16_t ack_sequence;
    uint32_t received_crc;
    uint32_t calculated_crc;
    bool sequence_matches;
    bool frame_ready = false;

    /* Append incoming bytes. A zero-length call only drains buffered frames. */
    if(len != 0U)
    {
        if((data == NULL) || ((NMS_ack_stream_len + len) > NMS_ACK_STREAM_SIZE))
        {
            UART7Send("NMS ACK: stream overflow\r\n");
            NMS_ack_stream_len = 0U;
            return false;
        }

        memcpy(&NMS_ack_stream_buf[NMS_ack_stream_len], data, len);
        NMS_ack_stream_len += len;
    }

    /* Preserve additional complete frames until the current ACK is accepted
     * by the CAN transmitter. */
    while((NMS_ack_stream_len >= 2U) && (NMS_ack_ready == 0U))
    {
        /* Accept either channel SOF and discard noise until one is found. */
        if(!(((NMS_ack_stream_buf[0] == 0xAAU) && (NMS_ack_stream_buf[1] == 0xAAU))
                || ((NMS_ack_stream_buf[0] == 0xBBU) && (NMS_ack_stream_buf[1] == 0xBBU))))
        {
            memmove(NMS_ack_stream_buf, &NMS_ack_stream_buf[1], NMS_ack_stream_len - 1U);
            NMS_ack_stream_len--;
            continue;
        }

        if(NMS_ack_stream_len < 5U)
        {
            break;
        }

        if(NMS_ack_stream_buf[2] != NMS_ACK_MSG_TYPE)
        {
            memmove(NMS_ack_stream_buf, &NMS_ack_stream_buf[1], NMS_ack_stream_len - 1U);
            NMS_ack_stream_len--;
            continue;
        }

        msg_len = (uint16_t)ReadBE(&NMS_ack_stream_buf[3], 2U);
        frame_len = 2U + msg_len;

        if((msg_len < 15U) || (frame_len > NMS_ACK_MAX_FRAME_SIZE))
        {
            memmove(NMS_ack_stream_buf, &NMS_ack_stream_buf[1], NMS_ack_stream_len - 1U);
            NMS_ack_stream_len--;
            continue;
        }

        if(NMS_ack_stream_len < frame_len)
        {
            break;
        }

        received_crc = ReadBE(&NMS_ack_stream_buf[frame_len - 4U], 4U);
        calculated_crc = CRC32_CCITT(&NMS_ack_stream_buf[2], msg_len - 4U);

        if(received_crc != calculated_crc)
        {
            UART7Send("NMS ACK: CRC ERROR\r\n");
            memmove(NMS_ack_stream_buf, &NMS_ack_stream_buf[1], NMS_ack_stream_len - 1U);
            NMS_ack_stream_len--;
            continue;
        }

        UART7Send("NMS ACK: CRC OK\r\n");
        ack_sequence = (uint16_t)ReadBE(&NMS_ack_stream_buf[5], 2U);
        NMS_ack_msg_sequence = ack_sequence;

        sequence_matches =
            (ack_sequence == NMS_inflight_message_sequence) ||
            ((NMS_TEST_FIXED_ACK_ENABLE != 0U) &&
             (ack_sequence == NMS_TEST_FIXED_ACK_SEQUENCE));

        /* Only a validated central-NMS acknowledgement retires a record.
         * If the one-way delivered marker cannot be programmed, leave the
         * record pending so it is safely retransmitted. */
        if((NMS_inflight == 0U) ||
           !sequence_matches)
        {
            UART7Send("NMS ACK: sequence mismatch - ignored\r\n");
        }
        else if((NMS_inflight_stored == 0U) ||
                NMSStore_MarkDelivered(NMS_inflight_handle))
        {
            NMS_ack_payload_len = frame_len - 4U;
            memcpy(NMS_ack_payload, NMS_ack_stream_buf,
                   NMS_ack_payload_len);
            NMS_inflight = 0U;
            NMS_inflight_timeout_ms = 0U;
            NMS_inflight_handle = NMS_STORE_INVALID_HANDLE;
            NMS_inflight_message_sequence = 0U;
            NMS_inflight_stored = 0U;
            NMS_direct_retry_ready = 0U;
            NMS_direct_payload_len = 0U;
            NMS_ack_ready = 1U;
            frame_ready = true;
        }
        else
        {
            UART7Send("NMS store: delivery marker failed\r\n");
        }

        if(NMS_ack_stream_len > frame_len)
        {
            memmove(NMS_ack_stream_buf, &NMS_ack_stream_buf[frame_len], NMS_ack_stream_len - frame_len);
            NMS_ack_stream_len -= frame_len;
        }
        else
        {
            NMS_ack_stream_len = 0U;
        }

    }

    return frame_ready;
}

static void NMS_CAN_SendFragment(uint8_t seq_index)
{
    uint16_t offset;
    uint8_t data_len;

    memset(can_data, 0, sizeof(can_data));
    can_data[0] = (uint8_t)((NMS_ACK_ENVELOPE_TYPE & 0x0FU)
            | ((NMS_can_tx_total_fragments & 0x0FU) << 4U));
    can_data[1] = (uint8_t)(((NMS_can_tx_total_fragments >> 4U) & 0x03U)
            | ((seq_index & 0x3FU) << 2U));

    offset = (uint16_t)seq_index * NMS_FRAGMENT_SIZE;
    data_len = ((NMS_can_tx_payload_len - offset) >= NMS_FRAGMENT_SIZE) ? NMS_FRAGMENT_SIZE : (uint8_t)(NMS_can_tx_payload_len - offset);
    memcpy(&can_data[2], &NMS_can_tx_payload[offset], data_len);

    CANMessageSet(CAN0_BASE, NMS_CAN_TX_MSG_OBJ, &txMsg, MSG_OBJ_TYPE_TX);
}

static bool NMS_SendAckOverCAN(const uint8_t *payload, uint16_t payload_len)
{
    uint8_t total_fragments;

    if((payload == NULL) || (payload_len == 0U)
            || (payload_len > NMS_ACK_MAX_FRAME_SIZE) || (NMS_can_tx_active != 0U))
    {
        return false;
    }

    total_fragments = (uint8_t)((payload_len + NMS_FRAGMENT_SIZE - 1U) / NMS_FRAGMENT_SIZE);
    if(total_fragments > 63U)
    {
        return false;
    }

    memcpy(NMS_can_tx_payload, payload, payload_len);
    NMS_can_tx_payload_len = payload_len;
    NMS_can_tx_total_fragments = total_fragments;
    NMS_can_tx_next_fragment = 0U;
    NMS_can_tx_active = 1U;
    NMS_CAN_SendFragment(0U);
    return true;
}

/* Send the Tiva-generated universal ACK after a complete NMS CAN message.
 * This is independent of the Annexure-G ACK received over Ethernet. */
static void NMS_SendLocalAck(uint32_t acknowledged_can_id,
                             uint8_t transaction_id)
{
    acknowledged_can_id &= 0x7FFU;
    NMS_local_ack_data[0] =
        (uint8_t)((acknowledged_can_id >> 8U) & 0xFFU);
    NMS_local_ack_data[1] = (uint8_t)(acknowledged_can_id & 0xFFU);
    NMS_local_ack_data[4] = transaction_id & 0x0FU;
    CANMessageSet(CAN0_BASE, NMS_LOCAL_ACK_MSG_OBJ,
                  &NMS_local_ack_tx_msg, MSG_OBJ_TYPE_TX);
}

err_t NMS_Ack_Recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err)
{
    uint8_t temp_buf[NMS_ACK_MAX_FRAME_SIZE];
    uint16_t copy_len;
    uint16_t offset;
    uint16_t remaining;

    LWIP_UNUSED_ARG(arg);

    if(p == NULL)
    {
        err_t close_err;

        UART7Send("NMS ACK: Peer disconnected\r\n");

        tcp_arg(pcb, NULL);
        tcp_recv(pcb, NULL);
        tcp_sent(pcb, NULL);
        tcp_poll(pcb, NULL, 0U);
        tcp_err(pcb, NULL);
        close_err = tcp_close(pcb);
        if(close_err != ERR_OK)
        {
            tcp_abort(pcb);
            client_schedule_retry();
            return ERR_ABRT;
        }
        client_schedule_retry();
        return ERR_OK;
    }

    if(err != ERR_OK)
    {
        pbuf_free(p);
        UART7Send("NMS ACK: TCP receive error\r\n");
        client_abort_and_retry(pcb);
        return ERR_ABRT;
    }

    offset = 0U;
    remaining = p->tot_len;
    while(remaining != 0U)
    {
        copy_len = (remaining > sizeof(temp_buf)) ? sizeof(temp_buf) : remaining;
        if(pbuf_copy_partial(p, temp_buf, copy_len, offset) != copy_len)
        {
            UART7Send("NMS ACK: pbuf copy failed\r\n");
            tcp_recved(pcb, p->tot_len);
            pbuf_free(p);
            return ERR_OK;
        }

        NMS_ProcessAckBytes(temp_buf, copy_len);
        offset += copy_len;
        remaining -= copy_len;
    }

    tcp_recved(pcb, p->tot_len);
    pbuf_free(p);
    return ERR_OK;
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

void NMS_CAN_ProcessFrame(uint8_t *data, uint32_t source_can_id)
{
    PeripheralDedupResult dedup_result;
    uint8_t transaction_id;
    uint8_t seq_total;
    uint8_t seq_index;
    uint16_t offset;
    uint16_t assembled_len;
    uint16_t message_len;
    uint16_t payload_len;
    uint8_t i;

    /* Byte 0:
     * Bits 3:0 = TRANSACTION_ID
     * Bits 7:4 = SEQ_TOTAL[3:0] */
    transaction_id = data[0] & 0x0FU;

    /* Byte 1:
     * Bits 1:0 = SEQ_TOTAL[5:4]
     * Bits 7:2 = SEQ_INDEX */
    seq_total = ((data[0] >> 4U) & 0x0FU) | ((data[1] & 0x03U) << 4U);
    seq_index = (data[1] >> 2U) & 0x3FU;

    /* A six-bit zero cannot distinguish 64 fragments from zero, so the
     * usable fragment count is 1..63 and the largest index is 62. */
    if((seq_total == 0U) || (seq_total >= NMS_TOTAL_FRAGMENTS) ||
       (seq_index >= NMS_TOTAL_FRAGMENTS) || (seq_index >= seq_total))
    {
        return;
    }

    /* Frame 0 starts a new packet */
    if(seq_index == 0U)
    {
        /* Do not overwrite a packet awaiting direct send or outage storage. */
        if(NMS_packet_ready != 0U)
        {
            return;
        }
        NMS_received_mask = 0U;
        NMS_rx_source_can_id = source_can_id;
        NMS_rx_transaction_id = transaction_id;
        NMS_seq_total = seq_total;
        NMS_rx_active = 1U;
    }

    /* If packet isn't active, reject frame. */
    if(!NMS_rx_active)
    {
        return;
    }

    /* Never combine fragments from different CPU channels. */
    if((source_can_id != NMS_rx_source_can_id) ||
       (transaction_id != NMS_rx_transaction_id) ||
       (seq_total != NMS_seq_total))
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

        /* The final CAN fragment is zero padded.  Annexure-G Message
         * Length includes CRC but excludes SOF, while the TMS570 payload
         * contains SOF and does not yet contain CRC. */
        assembled_len = (uint16_t)seq_total * NMS_FRAGMENT_SIZE;
        if((assembled_len < 5U) ||
           (!(((NMS_payload[0] == 0xAAU) && (NMS_payload[1] == 0xAAU)) ||
              ((NMS_payload[0] == 0xBBU) && (NMS_payload[1] == 0xBBU)))))
        {
            return;
        }

        message_len = (uint16_t)(((uint16_t)NMS_payload[3] << 8U) |
                                 NMS_payload[4]);
        if(message_len < 7U)
        {
            return;
        }

        payload_len = (uint16_t)(message_len - 2U);
        if(payload_len > assembled_len)
        {
            return;
        }

        NMS_payload_len = payload_len;
        NMS_packet_source_can_id = NMS_rx_source_can_id;
        NMS_packet_transaction_id = NMS_rx_transaction_id;
        dedup_result = NMS_ClassifyMessage(NMS_packet_transaction_id,
                                          (const uint8_t *)NMS_payload,
                                          NMS_payload_len);
        if(dedup_result == PERIPHERAL_DEDUP_DUPLICATE)
        {
            /* The CPU may repeat a packet until it sees the local ACK.  Do
             * not enqueue or store the same accepted content twice. */
            NMS_duplicate_source_can_id = NMS_packet_source_can_id;
            NMS_duplicate_transaction_id = NMS_packet_transaction_id;
            NMS_duplicate_ack_pending = 1U;
            return;
        }
        if(dedup_result != PERIPHERAL_DEDUP_NEW)
        {
            if(dedup_result == PERIPHERAL_DEDUP_CONFLICT)
            {
                UART7Send("NMS dedup: transaction conflict\r\n");
            }
            else if(dedup_result == PERIPHERAL_DEDUP_STALE)
            {
                UART7Send("NMS dedup: stale transaction\r\n");
            }
            return;
        }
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
      * NMS receive message object: extended IDs 0x220 through 0x223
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

         /** Process the NMS frame with its actual source CAN ID. */
         NMS_CAN_ProcessFrame(NMS_can_rx_data,
                              NMS_CAN_rxMsg.ui32MsgID & 0x1FFFFFFFUL);

         CANIntClear(CAN0_BASE, NMS_CAN_MSG_OBJ);
     }
     else if(cause == NMS_CAN_TX_MSG_OBJ)
     {
         CANIntClear(CAN0_BASE, NMS_CAN_TX_MSG_OBJ);

         if(NMS_can_tx_active != 0U)
         {
             NMS_can_tx_next_fragment++;
             if(NMS_can_tx_next_fragment < NMS_can_tx_total_fragments)
             {
                 NMS_CAN_SendFragment(NMS_can_tx_next_fragment);
             }
             else
             {
                 NMS_can_tx_active = 0U;
             }
         }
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

    /** CPU MB20 transmits extended IDs 0x220 through 0x223. */

    NMS_CAN_rxMsg.ui32MsgID = NMS_CAN_ID_BASE;
    NMS_CAN_rxMsg.ui32MsgIDMask = NMS_CAN_ID_MASK;
    NMS_CAN_rxMsg.ui32Flags = MSG_OBJ_RX_INT_ENABLE |
                              MSG_OBJ_USE_ID_FILTER |
                              MSG_OBJ_EXTENDED_ID;
    NMS_CAN_rxMsg.ui32MsgLen = 8U;
    NMS_CAN_rxMsg.pui8MsgData = NMS_can_rx_data;

    CANMessageSet(CAN0_BASE, NMS_CAN_MSG_OBJ, &NMS_CAN_rxMsg, MSG_OBJ_TYPE_RX);

    /* CPU MB25 has the DCAN XTD bit set, so ACK 0x224 is an extended
     * frame despite its 11-bit numeric value. */
    txMsg.ui32MsgID = NMS_CAN_TX_ID;
    txMsg.ui32MsgIDMask = 0U;
    txMsg.ui32Flags = MSG_OBJ_TX_INT_ENABLE | MSG_OBJ_EXTENDED_ID;
    txMsg.ui32MsgLen = 8U;
    txMsg.pui8MsgData = can_data;

    /* Local universal ACK: acknowledged CAN ID, action, status, reserved. */
    NMS_local_ack_data[0] = (uint8_t)((NMS_CAN_ID_BASE >> 8U) & 0xFFU);
    NMS_local_ack_data[1] = (uint8_t)(NMS_CAN_ID_BASE & 0xFFU);
    NMS_local_ack_data[2] = NMS_LOCAL_ACK_ACTION;
    NMS_local_ack_data[3] = NMS_LOCAL_ACK_STATUS_OK;
    NMS_local_ack_data[4] = 0U;
    NMS_local_ack_data[5] = 0U;
    NMS_local_ack_data[6] = 0U;
    NMS_local_ack_data[7] = 0U;

    NMS_local_ack_tx_msg.ui32MsgID = NMS_CAN_TX_ID;
    NMS_local_ack_tx_msg.ui32MsgIDMask = 0U;
    NMS_local_ack_tx_msg.ui32Flags = MSG_OBJ_EXTENDED_ID;
    NMS_local_ack_tx_msg.ui32MsgLen = sizeof(NMS_local_ack_data);
    NMS_local_ack_tx_msg.pui8MsgData = NMS_local_ack_data;
}

// Main
int main(void)
{
    g_ui32SysClock = SysCtlClockFreqSet((SYSCTL_XTAL_25MHZ | SYSCTL_OSC_MAIN | SYSCTL_USE_PLL | SYSCTL_CFG_VCO_240), 120000000);
    uart7_init();
    NMS_dedup_ready = PeripheralDedup_Init(
        &NMS_dedup_context, NMS_dedup_entries, NMS_DEDUP_ENTRY_COUNT,
        &NMS_dedup_payload_storage[0][0], NMS_PAYLOAD_SIZE) ? 1U : 0U;
    if(NMS_dedup_ready == 0U)
    {
        UART7Send("NMS dedup: unavailable; redundant copies may pass\r\n");
    }
    NMS_store_ready = NMSStore_Init(g_ui32SysClock) ? 1U : 0U;
    if(NMS_store_ready != 0U)
    {
        UART7Send("NMS store: SPI NOR journal ready\r\n");
    }
    else
    {
        UART7Send("NMS store: unavailable; CAN packets will not be acknowledged\r\n");
    }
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

    g_bLinkUp = EthernetLinkIsUp() ? 1U : 0U;

    char buf[50];
    usprintf(buf, "IP = %08X\r\n", lwIPLocalIPAddrGet());
    UART7Send(buf);

    // Kick off the first TX connection attempt
    tcp_client_connect();
    MAP_IntPrioritySet(INT_EMAC0,     ETHERNET_INT_PRIORITY);
    MAP_IntPrioritySet(FAULT_SYSTICK, SYSTICK_INT_PRIORITY);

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

            if(g_client_retry_ms > 5U)
            {
                g_client_retry_ms -= 5U;
            }
            else
            {
                g_client_retry_ms = 0U;
            }

            if(g_bConnecting != 0U)
            {
                if(g_client_connect_timeout_ms > 5U)
                {
                    g_client_connect_timeout_ms -= 5U;
                }
                else
                {
                    UART7Send("TCP connect timeout - retrying\r\n");
                    client_abort_and_retry(g_pClientPCB);
                }
            }

            // Retry the outbound (TX) connection if it's down
            if(!g_bConnected && !g_bConnecting && (g_client_retry_ms == 0U))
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
            NMSStoreHandle selected_handle;
            uint16_t txLen;

            flag_10ms = 0U;
            NMSStore_Service();

            if(NMS_duplicate_ack_pending != 0U)
            {
                NMS_duplicate_ack_pending = 0U;
                NMS_SendLocalAck(NMS_duplicate_source_can_id,
                                 NMS_duplicate_transaction_id);
            }

            if(g_bConnected == 0U)
            {
                NMSStoreHandle stored_handle;

                /* A direct packet is kept in RAM while awaiting the central
                 * ACK.  If the link fails, persist it before releasing RAM. */
                if((((NMS_inflight != 0U) && (NMS_inflight_stored == 0U)) ||
                    (NMS_direct_retry_ready != 0U)) &&
                   (NMS_direct_payload_len != 0U) &&
                   (NMS_store_ready != 0U))
                {
                    if(NMSStore_Append(NMS_direct_payload,
                                       NMS_direct_payload_len,
                                       &stored_handle))
                    {
                        NMS_inflight = 0U;
                        NMS_inflight_timeout_ms = 0U;
                        NMS_inflight_handle = NMS_STORE_INVALID_HANDLE;
                        NMS_inflight_message_sequence = 0U;
                        NMS_inflight_stored = 0U;
                        NMS_direct_retry_ready = 0U;
                        NMS_direct_payload_len = 0U;
                    }
                    else
                    {
                        UART7Send("NMS store: direct fallback failed\r\n");
                    }
                }
                else if((NMS_inflight != 0U) &&
                        (NMS_inflight_stored != 0U))
                {
                    /* The flash record already remains pending. */
                    NMS_inflight = 0U;
                    NMS_inflight_timeout_ms = 0U;
                    NMS_inflight_handle = NMS_STORE_INVALID_HANDLE;
                    NMS_inflight_message_sequence = 0U;
                    NMS_inflight_stored = 0U;
                }

                /* Packets received while Ethernet is down enter the FIFO and
                 * are acknowledged to the CPU only after flash commit. */
                if((NMS_packet_ready != 0U) && (NMS_store_ready != 0U) &&
                   !(((NMS_inflight != 0U) &&
                      (NMS_inflight_stored == 0U)) ||
                     (NMS_direct_retry_ready != 0U)))
                {
                    if(NMSStore_Append((const uint8_t *)NMS_payload,
                                       NMS_payload_len, &stored_handle))
                    {
                        NMS_RecordAcceptedMessage(NMS_packet_transaction_id,
                            (const uint8_t *)NMS_payload, NMS_payload_len);
                        NMS_packet_ready = 0U;
                        NMS_packet_count++;
                        NMS_SendLocalAck(NMS_packet_source_can_id,
                                         NMS_packet_transaction_id);
                    }
                    else
                    {
                        UART7Send("NMS store: append failed\r\n");
                    }
                }
            }

            if((NMS_inflight != 0U) && (g_bConnected != 0U))
            {
                if(NMS_inflight_timeout_ms > 10U)
                {
                    NMS_inflight_timeout_ms -= 10U;
                }
                else
                {
                    if(NMS_inflight_stored == 0U)
                    {
                        NMS_direct_retry_ready = 1U;
                    }
                    NMS_inflight = 0U;
                    NMS_inflight_timeout_ms = 0U;
                    NMS_inflight_handle = NMS_STORE_INVALID_HANDLE;
                    NMS_inflight_message_sequence = 0U;
                    NMS_inflight_stored = 0U;
                    UART7Send("NMS ACK timeout; transmission will retry\r\n");
                }
            }

            /* One packet may await a central ACK.  Direct CPU traffic always
             * runs before the historical flash FIFO. */
            if((NMS_inflight == 0U) && (g_bConnected != 0U))
            {
                if(NMS_direct_retry_ready != 0U)
                {
                    if(NMS_BuildTcpFrame(NMS_direct_payload,
                                         NMS_direct_payload_len, &txLen) &&
                       TCP_Transmit(txBuf, txLen))
                    {
                        NMS_inflight = 1U;
                        NMS_inflight_stored = 0U;
                        NMS_inflight_message_sequence =
                            (uint16_t)ReadBE(&txBuf[5], 2U);
                        NMS_inflight_timeout_ms = NMS_ACK_TIMEOUT_MS;
                        NMS_direct_retry_ready = 0U;
                    }
                }
                else if(NMS_packet_ready != 0U)
                {
                    if(NMS_BuildTcpFrame((const uint8_t *)NMS_payload,
                                         NMS_payload_len, &txLen) &&
                       TCP_Transmit(txBuf, txLen))
                    {
                        NMS_RecordAcceptedMessage(NMS_packet_transaction_id,
                            (const uint8_t *)NMS_payload, NMS_payload_len);
                        memcpy(NMS_direct_payload,
                               (const void *)NMS_payload, NMS_payload_len);
                        NMS_direct_payload_len = NMS_payload_len;
                        NMS_inflight = 1U;
                        NMS_inflight_stored = 0U;
                        NMS_inflight_handle = NMS_STORE_INVALID_HANDLE;
                        NMS_inflight_message_sequence =
                            (uint16_t)ReadBE(&txBuf[5], 2U);
                        NMS_inflight_timeout_ms = NMS_ACK_TIMEOUT_MS;
                        NMS_packet_ready = 0U;
                        NMS_packet_count++;
                        NMS_SendLocalAck(NMS_packet_source_can_id,
                                         NMS_packet_transaction_id);
                    }
                }
                else if((NMS_store_ready != 0U) &&
                        NMSStore_GetOldest(&selected_handle) &&
                        NMSStore_Read(selected_handle, txBuf,
                                      NMS_STORE_MAX_PAYLOAD, &txLen))
                {
                    if(NMS_BuildTcpFrame(txBuf, txLen, &txLen) &&
                       TCP_Transmit(txBuf, txLen))
                    {
                        NMS_inflight = 1U;
                        NMS_inflight_stored = 1U;
                        NMS_inflight_handle = selected_handle;
                        NMS_inflight_message_sequence =
                            (uint16_t)ReadBE(&txBuf[5], 2U);
                        NMS_inflight_timeout_ms = NMS_ACK_TIMEOUT_MS;
                    }
                }
            }

            /* Drain an ACK already buffered behind the previous CAN transfer. */
            NMS_ProcessAckBytes(NULL, 0U);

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
            uint8_t link_is_up;

            flag_100ms = 0U;
            link_is_up = EthernetLinkIsUp() ? 1U : 0U;
            if(link_is_up != g_bLinkUp)
            {
                g_bLinkUp = link_is_up;
                if(g_bLinkUp == 0U)
                {
                    UART7Send("Ethernet link down - reconnect pending\r\n");
                    client_abort_and_retry(g_pClientPCB);
                }
                else
                {
                    UART7Send("Ethernet link restored - reconnecting\r\n");
                    g_client_retry_ms = 0U;
                }
            }
        }

        /* --------------------------------------------------
         * 1 SECOND TASK
         * -------------------------------------------------- */
        if(flag_1sec)
        {
            flag_1sec = 0U;
            /* 1 second processing */
        }

    }
}
