#ifndef PDI_MESSAGES_H
#define PDI_MESSAGES_H

#include <stdint.h>
#include <stdbool.h>
#include "pdi_rri_payload.h"   /* add near the top, alongside your other includes */

/*==============================================================================
 * KAVACH S-KAVACH <-> S-KAVACH PDI Message Definitions
 * Source: Annexure-P, Amdt-4, Sections 3.5 - 3.21
 *
 * Byte order: LITTLE-ENDIAN for all multi-byte fields (confirmed pg 18, Section 3.6.1 note)
 * Common telegram header: Byte 00-44 (see PDI_Header_t)
 *============================================================================*/

#define PDI_MAX_TELEGRAM_LEN     1024u   /* Section 3.5: byte 45..1023, max payload 979 bytes */
#define PDI_HEADER_LEN           45u     /* Bytes 0..44 common to every message */

#define PDI_SENDER_ID_LEN        20u
#define PDI_RECEIVER_ID_LEN      20u
#define PDI_MAC_CODE_LEN         4u

#define PDI_LOCO_TO_STN_PKT_LEN  21u     /* Section 3.11, byte 55..75 */

/* Reasonable working buffer sizes for the two variable-length messages.
 * Actual max is constrained by total telegram size (1023 bytes) minus header/MAC.
 * Adjust these based on your real max section/element counts. */
#define PDI_RRI_MAX_PAYLOAD      900u    /* Section 3.12, byte 56..a (MA + profile packets) */
#define PDI_FIELD_ELEM_MAX_BYTES 128u    /* Section 3.20, byte 52..m (bit-packed field elements) */

/*------------------------------------------------------------------------------
 * Message type values (Section 3.7)
 *----------------------------------------------------------------------------*/
#pragma pack(push,1)
typedef enum
{
    MSG_CMD_PDI_VERSION_CHECK        = 0x0101,  /* 3.8  */
    MSG_PDI_VERSION_CHECK            = 0x0102,  /* 3.9  */
    MSG_HEART_BEAT                   = 0x0103,  /* 3.10 */
    MSG_TRAIN_HANDOVER_REQUEST       = 0x0104,  /* 3.11 */
    MSG_TRAIN_RRI                    = 0x0105,  /* 3.12 */
    MSG_TRAIN_TAKEN_OVER             = 0x0106,  /* 3.13 */
    MSG_TRAIN_HANDOVER_CANCELLATION  = 0x0107,  /* 3.14 */
    MSG_TRAIN_LENGTH_INFORMATION     = 0x0108,  /* 3.15 */
    MSG_TRAIN_LENGTH_ACK             = 0x0109,  /* 3.16 */
    MSG_TSL_ROUTE_REQUEST            = 0x010A,  /* 3.17 */
    MSG_TSL_INFORMATION              = 0x010B,  /* 3.18 */
    MSG_FIELD_ELEMENTS_STATUS_REQ    = 0x010C,  /* 3.19 */
    MSG_FIELD_ELEMENTS_STATUS        = 0x010D,  /* 3.20 */
    MSG_TRAIN_HANDOVER_CANCEL_ACK    = 0x010E   /* 3.21 */
} PDI_MessageType_t;

/*------------------------------------------------------------------------------
 * Common telegram header - Byte 00..44 (Section 3.5)
 *----------------------------------------------------------------------------*/
typedef struct
{
    uint8_t  specificProtocol;                  /* Byte 00      -> 0xF0 */
    uint16_t messageType;                       /* Byte 01-02   -> little-endian */
    uint8_t  senderId[PDI_SENDER_ID_LEN];        /* Byte 03-22 */
    uint8_t  receiverId[PDI_RECEIVER_ID_LEN];    /* Byte 23-42 */
    uint16_t messageLength;                      /* Byte 43-44   -> little-endian */
} PDI_Header_t;

extern PDI_Header_t PDI_Header;

/*==============================================================================
 * 3.8  Command "PDI-Version check" (Primary -> Secondary)   Type 0x0101
 *============================================================================*/
typedef struct
{
    PDI_Header_t hdr;
    uint8_t  pdiVersionPrimary;     /* Byte 45 */
    uint16_t primaryRandomNumberRp; /* Byte 46-47 */
} PDI_VersionCheckCmd_t;
#define PDI_VERSION_CHECK_CMD_LEN   48u

/*==============================================================================
 * 3.9  Message "PDI-Version check" (Secondary -> Primary)   Type 0x0102
 *============================================================================*/
typedef struct
{
    PDI_Header_t hdr;
    uint8_t  resultPdiVersionCheck;   /* Byte 45 : 0x01 Not OK / 0x02 OK */
    uint8_t  pdiVersionSecondary;     /* Byte 46 */
    uint16_t secondaryRandomNumberRs; /* Byte 47-48 */
    uint8_t  macCode[PDI_MAC_CODE_LEN]; /* Byte 49-52 */
} PDI_VersionCheck_t;
#define PDI_VERSION_CHECK_LEN   53u

/*==============================================================================
 * 3.10  Message "Heart Beat"                                Type 0x0103
 *============================================================================*/
typedef struct
{
    PDI_Header_t hdr;
    uint32_t frameNumber;    /* Byte 45-47, 3-byte value stored in uint32_t */
    uint16_t seqNumber;      /* Byte 48-49 */
    uint8_t  macCode[PDI_MAC_CODE_LEN]; /* Byte 50-53 */
} PDI_HeartBeat_t;
#define PDI_HEART_BEAT_LEN   54u

/*==============================================================================
 * 3.11  Message "Train Handover Request"                    Type 0x0104
 *============================================================================*/
typedef struct
{
    PDI_Header_t hdr;
    uint32_t frameNumber;               /* Byte 45-47 */
    uint16_t seqNumber;                 /* Byte 48-49 */
    uint16_t borderRfidTag;             /* Byte 50-51 */
    uint8_t  maFromBorderTagSections;   /* Byte 52 : 0x01=1 section, 0x02=2 sections... */
    uint16_t distToBorderTag;           /* Byte 53-54 */
    uint8_t  locoToStationPacket[PDI_LOCO_TO_STN_PKT_LEN]; /* Byte 55-75, opaque per C5.3 */
    uint8_t  macCode[PDI_MAC_CODE_LEN]; /* Byte 76-79 */
} PDI_TrainHandoverReq_t;
#define PDI_TRAIN_HANDOVER_REQ_LEN   80u

/*==============================================================================
 * 3.12  Message "Train RRI Information"                     Type 0x0105
 * Variable length: byte 56..a is a run of sub-packets (MA + profile packets)
 *============================================================================*/
typedef struct
{
    PDI_Header_t hdr;
    uint32_t frameNumber;      /* Byte 45-47 */
    uint16_t seqNumber;        /* Byte 48-49 */
    uint16_t borderRfid;       /* Byte 50-51 */
    uint8_t  refProfileId;     /* Byte 52 */
    uint32_t onboardKavachId;  /* Byte 53-55, 3-byte value stored in uint32_t */
    uint8_t  payload[PDI_RRI_MAX_PAYLOAD]; /* Byte 56..a : MA/profile sub-packets, opaque */
    uint32_t payloadLen;
    uint8_t  macCode[PDI_MAC_CODE_LEN]; /* last 4 bytes of message */
    PDI_RRI_Decoded_t rriDecoded;   /* ADDED: decoded MA/SSP/Grad/LC/TSP/TLI/TCD/TSR */

} PDI_TrainRRI_t;
#define PDI_TRAIN_RRI_FIXED_LEN   60u  /* header(45) + frame(3) + seq(2) + borderRfid(2) + refProfileId(1) + onboardId(3) + mac(4) = 60, plus variable payload in between */

/*==============================================================================
 * 3.13  Message "Train Taken Over"                          Type 0x0106
 *============================================================================*/
typedef struct
{
    PDI_Header_t hdr;
    uint32_t frameNumber;      /* Byte 45-47 */
    uint16_t seqNumber;        /* Byte 48-49 */
    uint16_t borderRfid;    /* Byte 50-51 */
    uint32_t onboardKavachId;  /* Byte 52-54, 3-byte value */
    uint8_t  macCode[PDI_MAC_CODE_LEN]; /* Byte 55-58 */
} PDI_TrainTakenOver_t;
#define PDI_TRAIN_TAKEN_OVER_LEN   59u

/*==============================================================================
 * 3.14  Message "Train Hand Over Cancellation"               Type 0x0107
 * (identical layout to 3.13, different message type)
 *============================================================================*/
typedef struct
{
    PDI_Header_t hdr;
    uint32_t frameNumber;      /* Byte 45-47 */
    uint16_t seqNumber;        /* Byte 48-49 */
    uint16_t borderRfidTag;    /* Byte 50-51 */
    uint32_t onboardKavachId;  /* Byte 52-54 */
    uint8_t  macCode[PDI_MAC_CODE_LEN]; /* Byte 55-58 */
} PDI_TrainHandoverCancel_t;
#define PDI_TRAIN_HANDOVER_CANCEL_LEN   59u

/*==============================================================================
 * 3.15  Message "Train Length Information"                   Type 0x0108
 *============================================================================*/
typedef struct
{
    PDI_Header_t hdr;
    uint32_t frameNumber;                 /* Byte 45-47 */
    uint16_t seqNumber;                   /* Byte 48-49 */
    uint16_t borderRfidTag;               /* Byte 50-51 */
    uint32_t onboardKavachId;             /* Byte 52-54 */
    uint8_t  trainLengthInfoStatus;       /* Byte 55 : 0x00 none / 0x01 start frame / 0x02 end frame */
    uint32_t trainLengthMeasurementFrame; /* Byte 56-58, 3-byte value */
    uint8_t  trainLengthMeasurementFrameOffset; /* Byte 59 : 0-200 (10ms resolution) */
    uint8_t  macCode[PDI_MAC_CODE_LEN];   /* Byte 60-63 */
} PDI_TrainLengthInfo_t;
#define PDI_TRAIN_LENGTH_INFO_LEN   64u

/*==============================================================================
 * 3.16  Message "Train Length Acknowledgement"                Type 0x0109
 *============================================================================*/
typedef struct
{
    PDI_Header_t hdr;
    uint32_t frameNumber;         /* Byte 45-47 */
    uint16_t seqNumber;           /* Byte 48-49 */
    uint16_t borderRfidTag;       /* Byte 50-51 */
    uint32_t onboardKavachId;     /* Byte 52-54 */
    uint8_t  trainLengthInformation; /* Byte 55 : 0x00 none / 0x01 start / 0x02 end */
    uint8_t  macCode[PDI_MAC_CODE_LEN]; /* Byte 56-59 */
} PDI_TrainLengthAck_t;
#define PDI_TRAIN_LENGTH_ACK_LEN   60u

/*==============================================================================
 * 3.17  Message "TSL Request"                                 Type 0x010A
 *
 * NOTE: Table states TSL Route Id as "(2 Byte binary)" at byte "55" only (not 55..56),
 * and the MAC-CODE row as "56..58" for a stated 4-byte field (off by one).
 * Implemented here as: TSL Route Id = 1 byte @55, MAC-CODE = 4 bytes @56..59,
 * matching the worked sample data in the doc. Verify against your peer's actual
 * implementation before relying on this.
 *============================================================================*/
typedef struct
{
    PDI_Header_t hdr;
    uint32_t frameNumber;      /* Byte 45-47 */
    uint16_t seqNumber;        /* Byte 48-49 */
    uint16_t borderRfidTag;    /* Byte 50-51 */
    uint32_t onboardKavachId;  /* Byte 52-54 */
    uint16_t  tslRouteId;       /* Byte 55 -- see NOTE above re: doc size mismatch */
    uint8_t  macCode[PDI_MAC_CODE_LEN]; /* Byte 56-59 -- see NOTE above */
} PDI_TslRouteReq_t;
#define PDI_TSL_ROUTE_REQ_LEN   60u

/*==============================================================================
 * 3.18  Message "TSL Authority"                               Type 0x010B
 *============================================================================*/
typedef struct
{
    PDI_Header_t hdr;
    uint32_t frameNumber;         /* Byte 45-47 */
    uint16_t seqNumber;           /* Byte 48-49 */
    uint16_t borderRfidTag;       /* Byte 50-51 */
    uint32_t onboardKavachId;     /* Byte 52-54 */
    uint8_t  tslRouteRequestReply;/* Byte 55 : 0x00 not authorised / 0x01 authorised */
    uint8_t  macCode[PDI_MAC_CODE_LEN]; /* Byte 56-59 */
} PDI_TslInfo_t;
#define PDI_TSL_INFO_LEN   60u

/*==============================================================================
 * 3.19  Message "Field Elements Status Request"               Type 0x010C
 * (No border tag / onboard ID in this one - confirmed by sample data)
 *============================================================================*/
typedef struct
{
    PDI_Header_t hdr;
    uint32_t frameNumber;   /* Byte 45-47 */
    uint16_t seqNumber;     /* Byte 48-49 */
    uint8_t  macCode[PDI_MAC_CODE_LEN]; /* Byte 50-53 */
} PDI_FieldElemStatusReq_t;
#define PDI_FIELD_ELEM_STATUS_REQ_LEN   54u

/*==============================================================================
 * 3.20  Message "Field Elements Status"                       Type 0x010D
 * Variable length: byte 52..m is bit-packed field element status
 * (bit position = element address, bit value: 0=picked up, 1=dropped)
 *============================================================================*/
typedef struct
{
    PDI_Header_t hdr;
    uint32_t frameNumber;          /* Byte 45-47 */
    uint16_t seqNumber;            /* Byte 48-49 */
    uint16_t totalFieldElements;   /* Byte 50-51 : count of configured elements (f) */
    uint8_t  fieldElementsData[PDI_FIELD_ELEM_MAX_BYTES]; /* Byte 52..m, m = roundoff(f/8) */
    uint32_t fieldElementsDataLen; /* actual bytes filled = roundoff(f/8) */
    uint8_t  macCode[PDI_MAC_CODE_LEN]; /* last 4 bytes of message */
} PDI_FieldElemStatus_t;
#define PDI_FIELD_ELEM_STATUS_FIXED_LEN   56u /* header(45)+frame(3)+seq(2)+totalElems(2)+mac(4)=56, plus variable data in between */

/*==============================================================================
 * 3.21  Message "Train Hand Over Cancellation Acknowledgement" Type 0x010E
 *============================================================================*/
typedef struct
{
    PDI_Header_t hdr;
    uint32_t frameNumber;      /* Byte 45-47 */
    uint16_t seqNumber;        /* Byte 48-49 */
    uint16_t borderRfidTag;    /* Byte 50-51 */
    uint32_t onboardKavachId;  /* Byte 52-54 */
    uint8_t  macCode[PDI_MAC_CODE_LEN]; /* Byte 55-58 */
} PDI_TrainHandoverCancelAck_t;
#define PDI_TRAIN_HANDOVER_CANCEL_ACK_LEN   59u

/*==============================================================================
 * Container: one message at a time, tagged union to save RAM
 *============================================================================*/
typedef struct
{
    PDI_MessageType_t msgType;

        PDI_VersionCheckCmd_t         versionCheckCmd;      /* 0x0101 */
        PDI_VersionCheck_t            versionCheck;          /* 0x0102 */
        PDI_HeartBeat_t                heartBeat;             /* 0x0103 */
        PDI_TrainHandoverReq_t         trainHandoverReq;      /* 0x0104 */
        PDI_TrainRRI_t                  trainRRI;              /* 0x0105 */
        PDI_TrainTakenOver_t            trainTakenOver;        /* 0x0106 */
        PDI_TrainHandoverCancel_t       trainHandoverCancel;   /* 0x0107 */
        PDI_TrainLengthInfo_t           trainLengthInfo;       /* 0x0108 */
        PDI_TrainLengthAck_t            trainLengthAck;        /* 0x0109 */
        PDI_TslRouteReq_t               tslRouteReq;           /* 0x010A */
        PDI_TslInfo_t                    tslInfo;               /* 0x010B */
        PDI_FieldElemStatusReq_t        fieldElemStatusReq;    /* 0x010C */
        PDI_FieldElemStatus_t           fieldElemStatus;       /* 0x010D */
        PDI_TrainHandoverCancelAck_t    trainHandoverCancelAck;/* 0x010E */


} PDI_Message_t;


extern PDI_Message_t PDI_Message;

/*==============================================================================
 * API
 *============================================================================*/

/* Parses buf/len into out, based on messageType found at byte 1-2 (little-endian).
 * Returns true on success (recognized type + sufficient length + valid header).
 * On failure, sends a diagnostic string via UART7Send() (declared externally). */
#pragma pack(pop)
bool ParsePdiMessage(const char *buf, uint32_t len, PDI_Message_t *out, PDI_Header_t *out2);



#endif /* KAVACH_PDI_MESSAGES_H */
