#include "pdi_messages.h"
#include <string.h>
#include <stdio.h>
#include <stdint.h>
#include <inc/hw_ints.h>
#include <inc/hw_memmap.h>
#include "pdi_rri_payload.h"

extern void UART7Send(char *p);
extern bool pdi_command_message_received;
extern bool versioncheckok;
extern bool train_taken_over_received;

// Little-endian byte readers
static inline uint16_t ReadU16_LE(const uint8_t *b)
{
    return (uint16_t)(b[0] | ((uint16_t)b[1] << 8));
}

/* 3-byte little-endian value (frame numbers, onboard KAVACH IDs, etc.) */
static inline uint32_t ReadU24_LE(const uint8_t *b)
{
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16);
}

static inline void WriteU8_LE(uint8_t *b, uint16_t value)
{
    b[0] = (uint8_t)value;
}

static inline void WriteU16_LE(uint8_t *b, uint16_t value)
{
    b[0] = (uint8_t)value;
    b[1] = (uint8_t)(value >> 8);
}

static inline void WriteU24_LE(uint8_t *b, uint32_t value)
{
    b[0] = (uint8_t)value;
    b[1] = (uint8_t)(value >> 8);
    b[2] = (uint8_t)(value >> 16);
}

static uint32_t BuildCommonHeader(uint8_t *b,
                                  const PDI_Header_t *hdr)
{
    uint32_t idx = 0;

    b[idx++] = hdr->specificProtocol;

    WriteU16_LE(&b[idx], hdr->messageType);
    idx += 2;

    memcpy(&b[idx], hdr->senderId, PDI_SENDER_ID_LEN);
    idx += PDI_SENDER_ID_LEN;

    memcpy(&b[idx], hdr->receiverId, PDI_RECEIVER_ID_LEN);
    idx += PDI_RECEIVER_ID_LEN;

    WriteU16_LE(&b[idx], hdr->messageLength);
    idx += 2;

    return idx;
}

static uint32_t Build_0101_PDIVersionCheckCmd(uint8_t *b,
                                              const PDI_VersionCheckCmd_t *m)
{
    uint32_t idx;

    idx = BuildCommonHeader(b, &m->hdr);

    // PDI Version Primary
    b[idx++] = m->pdiVersionPrimary;

    // Primary Random Number Rp
    WriteU16_LE(&b[idx], m->primaryRandomNumberRp);
    idx += 2;

    return idx;
}

static uint32_t Build_0102_PDIVersionCheckMessage(uint8_t *b,
                                                  const PDI_VersionCheck_t *m)
{
    uint32_t idx;

    idx = BuildCommonHeader(b, &m->hdr);

    WriteU8_LE(&b[idx], m->resultPdiVersionCheck);
    idx += 1;

    WriteU8_LE(&b[idx], m->pdiVersionSecondary);
    idx += 1;

    WriteU24_LE(&b[idx], m->secondaryRandomNumberRs);
    idx += 2;

    memcpy(&b[idx], m->macCode, PDI_MAC_CODE_LEN);
    idx += PDI_MAC_CODE_LEN;

    return idx;
}

static uint32_t Build_0103_HeartBeat(uint8_t *b,
                                     const PDI_HeartBeat_t *m)
{
    uint32_t idx;

    idx = BuildCommonHeader(b, &m->hdr);

    WriteU24_LE(&b[idx], m->frameNumber);
    idx += 3;

    WriteU16_LE(&b[idx], m->seqNumber);
    idx += 2;

    memcpy(&b[idx], m->macCode, PDI_MAC_CODE_LEN);
    idx += PDI_MAC_CODE_LEN;

    return idx;
}

static uint32_t Build_0104_TrainHandoverReq(uint8_t *b,
                                            const PDI_TrainHandoverReq_t *m)
{
    uint32_t idx;

    idx = BuildCommonHeader(b, &m->hdr);

    WriteU24_LE(&b[idx], m->frameNumber);
    idx += 3;

    WriteU16_LE(&b[idx], m->seqNumber);
    idx += 2;

    WriteU16_LE(&b[idx], m->borderRfidTag);
    idx += 2;

    WriteU8_LE(&b[idx], m->maFromBorderTagSections);
    idx += 1;

    WriteU16_LE(&b[idx], m->distToBorderTag);
    idx += 2;

    memcpy(&b[idx], m->locoToStationPacket, PDI_LOCO_TO_STN_PKT_LEN);
    idx += PDI_LOCO_TO_STN_PKT_LEN;

    memcpy(&b[idx], m->macCode, PDI_MAC_CODE_LEN);
    idx += PDI_MAC_CODE_LEN;

    return idx;
}

static uint32_t Build_0105_TrainRRI(uint8_t *b,
                                    const PDI_TrainRRI_t *m)
{
    uint32_t idx;

    idx = BuildCommonHeader(b, &m->hdr);

    WriteU24_LE(&b[idx], m->frameNumber);
    idx += 3;

    WriteU16_LE(&b[idx], m->seqNumber);
    idx += 2;

    WriteU16_LE(&b[idx], m->borderRfid);
    idx += 2;

    WriteU8_LE(&b[idx], m->refProfileId);
    idx += 1;

    WriteU24_LE(&b[idx], m->onboardKavachId);
    idx += 3;

    memcpy(&b[idx], m->payload, m->payloadLen);   /* FIXED: use the real variable length */
    idx += m->payloadLen;

    memcpy(&b[idx], m->macCode, PDI_MAC_CODE_LEN);
    idx += PDI_MAC_CODE_LEN;

    return idx;
}

static uint32_t Build_0106_TrainTakenOver(uint8_t *b,
                                          const PDI_TrainTakenOver_t *m)
{
    uint32_t idx;

    idx = BuildCommonHeader(b, &m->hdr);

    WriteU24_LE(&b[idx], m->frameNumber);
    idx += 3;

    WriteU16_LE(&b[idx], m->seqNumber);
    idx += 2;

    WriteU16_LE(&b[idx], m->borderRfid);
    idx += 2;

    WriteU24_LE(&b[idx], m->onboardKavachId);
    idx += 3;

    memcpy(&b[idx], m->macCode, PDI_MAC_CODE_LEN);
    idx += PDI_MAC_CODE_LEN;

    return idx;
}

static uint32_t Build_0107_TrainHandoverCancel(uint8_t *b,
                                               const PDI_TrainHandoverCancel_t *m)
{
    uint32_t idx;

    idx = BuildCommonHeader(b, &m->hdr);

    WriteU24_LE(&b[idx], m->frameNumber);
    idx += 3;

    WriteU16_LE(&b[idx], m->seqNumber);
    idx += 2;

    WriteU16_LE(&b[idx], m->borderRfidTag);
    idx += 2;

    WriteU24_LE(&b[idx], m->onboardKavachId);
    idx += 3;

    memcpy(&b[idx], m->macCode, PDI_MAC_CODE_LEN);
    idx += PDI_MAC_CODE_LEN;

    return idx;
}

static uint32_t Build_0108_TrainLengthInfo(uint8_t *b,
                                           const PDI_TrainLengthInfo_t *m)
{
    uint32_t idx;

    idx = BuildCommonHeader(b, &m->hdr);

    WriteU24_LE(&b[idx], m->frameNumber);
    idx += 3;

    WriteU16_LE(&b[idx], m->seqNumber);
    idx += 2;

    WriteU16_LE(&b[idx], m->borderRfidTag);
    idx += 2;

    WriteU24_LE(&b[idx], m->onboardKavachId);
    idx += 3;

    WriteU8_LE(&b[idx], m->trainLengthInfoStatus);
    idx += 1;

    WriteU24_LE(&b[idx], m->trainLengthMeasurementFrame);
    idx += 3;

    WriteU8_LE(&b[idx], m->trainLengthMeasurementFrameOffset);
    idx += 1;

    memcpy(&b[idx], m->macCode, PDI_MAC_CODE_LEN);
    idx += PDI_MAC_CODE_LEN;

    return idx;
}

static uint32_t Build_0109_TrainLengthAck(uint8_t *b,
                                          const PDI_TrainLengthAck_t *m)
{
    uint32_t idx;

    idx = BuildCommonHeader(b, &m->hdr);

    WriteU24_LE(&b[idx], m->frameNumber);
    idx += 3;

    WriteU16_LE(&b[idx], m->seqNumber);
    idx += 2;

    WriteU16_LE(&b[idx], m->borderRfidTag);
    idx += 2;

    WriteU24_LE(&b[idx], m->onboardKavachId);
    idx += 3;

    WriteU8_LE(&b[idx], m->trainLengthInformation);
    idx += 1;

    memcpy(&b[idx], m->macCode, PDI_MAC_CODE_LEN);
    idx += PDI_MAC_CODE_LEN;

    return idx;
}

static uint32_t Build_010A_TslRouteReq(uint8_t *b,
                                       const PDI_TslRouteReq_t *m)
{
    uint32_t idx;

    idx = BuildCommonHeader(b, &m->hdr);

    WriteU24_LE(&b[idx], m->frameNumber);
    idx += 3;

    WriteU16_LE(&b[idx], m->seqNumber);
    idx += 2;

    WriteU16_LE(&b[idx], m->borderRfidTag);
    idx += 2;

    WriteU24_LE(&b[idx], m->onboardKavachId);
    idx += 3;

    WriteU16_LE(&b[idx], m->tslRouteId);
    idx += 2;

    memcpy(&b[idx], m->macCode, PDI_MAC_CODE_LEN);
    idx += PDI_MAC_CODE_LEN;

    return idx;
}

static uint32_t Build_010B_TslInfo(uint8_t *b,
                                   const PDI_TslInfo_t *m)
{
    uint32_t idx;

    idx = BuildCommonHeader(b, &m->hdr);

    WriteU24_LE(&b[idx], m->frameNumber);
    idx += 3;

    WriteU16_LE(&b[idx], m->seqNumber);
    idx += 2;

    WriteU16_LE(&b[idx], m->borderRfidTag);
    idx += 2;

    WriteU24_LE(&b[idx], m->onboardKavachId);
    idx += 3;

    WriteU8_LE(&b[idx], m->tslRouteRequestReply);
    idx += 1;

    memcpy(&b[idx], m->macCode, PDI_MAC_CODE_LEN);
    idx += PDI_MAC_CODE_LEN;

    return idx;
}

static uint32_t Build_010C_FieldElemStatusReq(uint8_t *b,
                                              const PDI_FieldElemStatusReq_t *m)
{
    uint32_t idx;

    idx = BuildCommonHeader(b, &m->hdr);

    WriteU24_LE(&b[idx], m->frameNumber);
    idx += 3;

    WriteU16_LE(&b[idx], m->seqNumber);
    idx += 2;

    memcpy(&b[idx], m->macCode, PDI_MAC_CODE_LEN);
    idx += PDI_MAC_CODE_LEN;

    return idx;
}

static uint32_t Build_010D_FieldElemStatus(uint8_t *b,
                                           const PDI_FieldElemStatus_t *m)
{
    uint32_t idx;

    idx = BuildCommonHeader(b, &m->hdr);

    WriteU24_LE(&b[idx], m->frameNumber);
    idx += 3;

    WriteU16_LE(&b[idx], m->seqNumber);
    idx += 2;

    WriteU16_LE(&b[idx], m->totalFieldElements);
    idx += 2;

    memcpy(&b[idx], m->fieldElementsData, 21);
    idx += 21;

    memcpy(&b[idx], m->macCode, PDI_MAC_CODE_LEN);
    idx += PDI_MAC_CODE_LEN;

    return idx;
}

static uint32_t Build_010E_TrainHandoverCancelAck(uint8_t *b,
                                                  const PDI_TrainHandoverCancelAck_t *m)
{
    uint32_t idx;

    idx = BuildCommonHeader(b, &m->hdr);

    WriteU24_LE(&b[idx], m->frameNumber);
    idx += 3;

    WriteU16_LE(&b[idx], m->seqNumber);
    idx += 2;

    WriteU16_LE(&b[idx], m->borderRfidTag);
    idx += 2;

    WriteU24_LE(&b[idx], m->onboardKavachId);
    idx += 3;

    memcpy(&b[idx], m->macCode, PDI_MAC_CODE_LEN);
    idx += PDI_MAC_CODE_LEN;

    return idx;
}

uint32_t BuildPdiMessage(uint8_t *tx,
                         const PDI_Message_t *msg)
{
    switch(msg->msgType)
    {
    case MSG_CMD_PDI_VERSION_CHECK:
        return Build_0101_PDIVersionCheckCmd(tx,
                                             &msg ->versionCheckCmd);
    case MSG_PDI_VERSION_CHECK:
        return Build_0102_PDIVersionCheckMessage(tx,
                                                 &msg->versionCheck);

    case MSG_HEART_BEAT:
        return Build_0103_HeartBeat(tx,
                                    &msg->heartBeat);

    case MSG_TRAIN_HANDOVER_REQUEST:
        return Build_0104_TrainHandoverReq(tx,
                                           &msg->trainHandoverReq);

    case MSG_TRAIN_RRI:
        return Build_0105_TrainRRI(tx,
                                   &msg->trainRRI);

    case MSG_TRAIN_TAKEN_OVER:
        return Build_0106_TrainTakenOver(tx,
                                         &msg->trainTakenOver);

    case MSG_TRAIN_HANDOVER_CANCELLATION:
        return Build_0107_TrainHandoverCancel(tx,
                                              &msg->trainHandoverCancel);

    case MSG_TRAIN_LENGTH_INFORMATION:
        return Build_0108_TrainLengthInfo(tx,
                                          &msg->trainLengthInfo);

    case MSG_TRAIN_LENGTH_ACK:
        return Build_0109_TrainLengthAck(tx,
                                         &msg->trainLengthAck);

    case MSG_TSL_ROUTE_REQUEST:
        return Build_010A_TslRouteReq(tx,
                                      &msg->tslRouteReq);

    case MSG_TSL_INFORMATION:
        return Build_010B_TslInfo(tx,
                                  &msg->tslInfo);

    case MSG_FIELD_ELEMENTS_STATUS_REQ:
        return Build_010C_FieldElemStatusReq(tx,
                                             &msg->fieldElemStatusReq);

    case MSG_FIELD_ELEMENTS_STATUS:
        return Build_010D_FieldElemStatus(tx,
                                          &msg->fieldElemStatus);

    case MSG_TRAIN_HANDOVER_CANCEL_ACK:
        return Build_010E_TrainHandoverCancelAck(tx,
                                                 &msg->trainHandoverCancelAck);

    default:
        return 0;
    }
}

// Common header parser - fills hdr from bytes 0..44, validates protocol byte
static bool ParseCommonHeader(const uint8_t *b, uint32_t len, PDI_Header_t *hdr)
{
    if(len < PDI_HEADER_LEN)
    {
        UART7Send("PDI parse: buffer too short for header\r\n");
        return false;
    }

    if(b[0] != 0xF0)
    {
        UART7Send("PDI parse: bad protocol byte\r\n");
        return false;
    }

    uint32_t idx = 0;

    hdr->specificProtocol = b[idx++];
    hdr->messageType      = ReadU16_LE(&b[idx]); idx += 2;

    memcpy(hdr->senderId,   &b[idx], PDI_SENDER_ID_LEN);   idx += PDI_SENDER_ID_LEN;
    memcpy(hdr->receiverId, &b[idx], PDI_RECEIVER_ID_LEN); idx += PDI_RECEIVER_ID_LEN;

    hdr->messageLength = ReadU16_LE(&b[idx]); idx += 2;

    return true;
}

//Parsing Different Messages

bool Parse_0101_VersionCheckCmd(const uint8_t *b, uint32_t len,const PDI_Header_t *hdr, PDI_VersionCheckCmd_t *m)
{
    if(len < PDI_VERSION_CHECK_CMD_LEN) { UART7Send("PDI: 0x0101 too short\r\n"); return false; }
    m->hdr = *hdr;
    uint32_t idx = PDI_HEADER_LEN;
    m->pdiVersionPrimary     = b[idx++];
    m->primaryRandomNumberRp = ReadU16_LE(&b[idx]); idx += 2;

    if(m->pdiVersionPrimary==PDI_Message.versionCheck.pdiVersionSecondary)
    {
        PDI_Message.versionCheck.resultPdiVersionCheck = 0x02;   //OK
    }
    else
    {
        PDI_Message.versionCheck.resultPdiVersionCheck = 0x01;  //Not OK
    }
    pdi_command_message_received = true;
    return true;

}

static bool Parse_0102_VersionCheck(const uint8_t *b, uint32_t len,const PDI_Header_t *hdr, PDI_VersionCheck_t *m)
{
    if(len < PDI_VERSION_CHECK_LEN) { UART7Send("PDI: 0x0102 too short\r\n"); return false; }
    m->hdr = *hdr;
    uint32_t idx = PDI_HEADER_LEN;
    m->resultPdiVersionCheck   = b[idx++];
    m->pdiVersionSecondary     = b[idx++];
    m->secondaryRandomNumberRs = ReadU16_LE(&b[idx]); idx += 2;
    memcpy(m->macCode, &b[idx], PDI_MAC_CODE_LEN); idx += PDI_MAC_CODE_LEN;

    if(m->resultPdiVersionCheck == 0x02)
    {
        versioncheckok = true;
    }
    return true;
}

static bool Parse_0103_HeartBeat(const uint8_t *b, uint32_t len,const PDI_Header_t *hdr, PDI_HeartBeat_t *m)
{
    if(len < PDI_HEART_BEAT_LEN) { UART7Send("PDI: 0x0103 too short\r\n"); return false; }
    m->hdr = *hdr;
    uint32_t idx = PDI_HEADER_LEN;
    m->frameNumber = ReadU24_LE(&b[idx]); idx += 3;
    m->seqNumber   = ReadU16_LE(&b[idx]); idx += 2;
    memcpy(m->macCode, &b[idx], PDI_MAC_CODE_LEN); idx += PDI_MAC_CODE_LEN;
    return true;
}

static bool Parse_0104_TrainHandoverReq(const uint8_t *b, uint32_t len,const PDI_Header_t *hdr, PDI_TrainHandoverReq_t *m)
{
    if(len < PDI_TRAIN_HANDOVER_REQ_LEN) { UART7Send("PDI: 0x0104 too short\r\n"); return false; }
    m->hdr = *hdr;
    uint32_t idx = PDI_HEADER_LEN;
    m->frameNumber             = ReadU24_LE(&b[idx]); idx += 3;
    m->seqNumber                = ReadU16_LE(&b[idx]); idx += 2;
    m->borderRfidTag            = ReadU16_LE(&b[idx]); idx += 2;
    m->maFromBorderTagSections  = b[idx++];
    m->distToBorderTag          = ReadU16_LE(&b[idx]); idx += 2;
    memcpy(m->locoToStationPacket, &b[idx], PDI_LOCO_TO_STN_PKT_LEN); idx += PDI_LOCO_TO_STN_PKT_LEN;
    memcpy(m->macCode, &b[idx], PDI_MAC_CODE_LEN); idx += PDI_MAC_CODE_LEN;
    return true;
}

static bool Parse_0105_TrainRRI(const uint8_t *b, uint32_t len,const PDI_Header_t *hdr, PDI_TrainRRI_t *m)
{
    /* Minimum length = fixed fields before payload + fixed fields after (MAC) */
    const uint32_t fixedBeforePayload = PDI_HEADER_LEN + 3 + 2 + 2 + 1 + 3; /* = 56 */
    if(len < fixedBeforePayload + PDI_MAC_CODE_LEN)
    {
        UART7Send("PDI: 0x0105 too short\r\n");
        return false;
    }
    m->hdr = *hdr;
    uint32_t idx = PDI_HEADER_LEN;
    m->frameNumber     = ReadU24_LE(&b[idx]); idx += 3;
    m->seqNumber       = ReadU16_LE(&b[idx]); idx += 2;
    m->borderRfid       = ReadU16_LE(&b[idx]); idx += 2;
    m->refProfileId      = b[idx++];
    m->onboardKavachId   = ReadU24_LE(&b[idx]); idx += 3;   /* idx == 56 here */

    /* Everything between here and the trailing 4-byte MAC is the variable payload */
    uint32_t payloadLen = len - idx - PDI_MAC_CODE_LEN;
    if(payloadLen > PDI_RRI_MAX_PAYLOAD)
    {
        UART7Send("PDI: 0x0105 payload exceeds buffer, truncating\r\n");
        payloadLen = PDI_RRI_MAX_PAYLOAD;
    }
    memcpy(m->payload, &b[idx], payloadLen);
    idx += payloadLen;

    memcpy(m->macCode, &b[idx], PDI_MAC_CODE_LEN);
    if(!PDI_ParseRriPayload(m->payload, payloadLen, &m->rriDecoded))
    {
        UART7Send("PDI: 0x0105 sub-packet decode failed\r\n");
        /* Not returning false here - header/MAC fields above are still valid
         * even if a sub-packet failed to decode. Change this to `return false;`
         * if you'd rather treat a bad sub-packet as a fatal parse error. */
    }
    return true;
}

static bool Parse_0106_TrainTakenOver(const uint8_t *b, uint32_t len,const PDI_Header_t *hdr, PDI_TrainTakenOver_t *m)
{
    if(len < PDI_TRAIN_TAKEN_OVER_LEN) { UART7Send("PDI: 0x0106 too short\r\n"); return false; }
    m->hdr = *hdr;
    uint32_t idx = PDI_HEADER_LEN;
    m->frameNumber     = ReadU24_LE(&b[idx]); idx += 3;
    m->seqNumber       = ReadU16_LE(&b[idx]); idx += 2;
    m->borderRfid    = ReadU16_LE(&b[idx]); idx += 2;
    m->onboardKavachId  = ReadU24_LE(&b[idx]); idx += 3;
    memcpy(m->macCode, &b[idx], PDI_MAC_CODE_LEN); idx += PDI_MAC_CODE_LEN;
    train_taken_over_received = true;
    return true;
}

static bool Parse_0107_TrainHandoverCancel(const uint8_t *b, uint32_t len,const PDI_Header_t *hdr, PDI_TrainHandoverCancel_t *m)
{
    if(len < PDI_TRAIN_HANDOVER_CANCEL_LEN) { UART7Send("PDI: 0x0107 too short\r\n"); return false; }
    m->hdr = *hdr;
    uint32_t idx = PDI_HEADER_LEN;
    m->frameNumber     = ReadU24_LE(&b[idx]); idx += 3;
    m->seqNumber       = ReadU16_LE(&b[idx]); idx += 2;
    m->borderRfidTag    = ReadU16_LE(&b[idx]); idx += 2;
    m->onboardKavachId  = ReadU24_LE(&b[idx]); idx += 3;
    memcpy(m->macCode, &b[idx], PDI_MAC_CODE_LEN); idx += PDI_MAC_CODE_LEN;
    return true;
}

static bool Parse_0108_TrainLengthInfo(const uint8_t *b, uint32_t len,const PDI_Header_t *hdr, PDI_TrainLengthInfo_t *m)
{
    if(len < PDI_TRAIN_LENGTH_INFO_LEN) { UART7Send("PDI: 0x0108 too short\r\n"); return false; }
    m->hdr = *hdr;
    uint32_t idx = PDI_HEADER_LEN;
    m->frameNumber                       = ReadU24_LE(&b[idx]); idx += 3;
    m->seqNumber                         = ReadU16_LE(&b[idx]); idx += 2;
    m->borderRfidTag                      = ReadU16_LE(&b[idx]); idx += 2;
    m->onboardKavachId                    = ReadU24_LE(&b[idx]); idx += 3;
    m->trainLengthInfoStatus              = b[idx++];
    m->trainLengthMeasurementFrame        = ReadU24_LE(&b[idx]); idx += 3;
    m->trainLengthMeasurementFrameOffset  = b[idx++];
    memcpy(m->macCode, &b[idx], PDI_MAC_CODE_LEN); idx += PDI_MAC_CODE_LEN;
    return true;
}

static bool Parse_0109_TrainLengthAck(const uint8_t *b, uint32_t len,const PDI_Header_t *hdr, PDI_TrainLengthAck_t *m)
{
    if(len < PDI_TRAIN_LENGTH_ACK_LEN) { UART7Send("PDI: 0x0109 too short\r\n"); return false; }
    m->hdr = *hdr;
    uint32_t idx = PDI_HEADER_LEN;
    m->frameNumber          = ReadU24_LE(&b[idx]); idx += 3;
    m->seqNumber            = ReadU16_LE(&b[idx]); idx += 2;
    m->borderRfidTag         = ReadU16_LE(&b[idx]); idx += 2;
    m->onboardKavachId       = ReadU24_LE(&b[idx]); idx += 3;
    m->trainLengthInformation = b[idx++];
    memcpy(m->macCode, &b[idx], PDI_MAC_CODE_LEN); idx += PDI_MAC_CODE_LEN;
    return true;
}

static bool Parse_010A_TslRouteReq(const uint8_t *b, uint32_t len,const PDI_Header_t *hdr, PDI_TslRouteReq_t *m)
{
    if(len < PDI_TSL_ROUTE_REQ_LEN) { UART7Send("PDI: 0x010A too short\r\n"); return false; }
    m->hdr = *hdr;
    uint32_t idx = PDI_HEADER_LEN;
    m->frameNumber     = ReadU24_LE(&b[idx]); idx += 3;
    m->seqNumber       = ReadU16_LE(&b[idx]); idx += 2;
    m->borderRfidTag    = ReadU16_LE(&b[idx]); idx += 2;
    m->onboardKavachId  = ReadU24_LE(&b[idx]); idx += 3;
    m->tslRouteId        = ReadU16_LE(&b[idx]); idx += 2;  /* see header NOTE re: doc size mismatch */
    memcpy(m->macCode, &b[idx], PDI_MAC_CODE_LEN); idx += PDI_MAC_CODE_LEN;
    return true;
}

static bool Parse_010B_TslInfo(const uint8_t *b, uint32_t len,const PDI_Header_t *hdr, PDI_TslInfo_t *m)
{
    if(len < PDI_TSL_INFO_LEN) { UART7Send("PDI: 0x010B too short\r\n"); return false; }
    m->hdr = *hdr;
    uint32_t idx = PDI_HEADER_LEN;
    m->frameNumber          = ReadU24_LE(&b[idx]); idx += 3;
    m->seqNumber            = ReadU16_LE(&b[idx]); idx += 2;
    m->borderRfidTag         = ReadU16_LE(&b[idx]); idx += 2;
    m->onboardKavachId       = ReadU24_LE(&b[idx]); idx += 3;
    m->tslRouteRequestReply   = b[idx++];
    memcpy(m->macCode, &b[idx], PDI_MAC_CODE_LEN); idx += PDI_MAC_CODE_LEN;
    return true;
}

static bool Parse_010C_FieldElemStatusReq(const uint8_t *b, uint32_t len,const PDI_Header_t *hdr, PDI_FieldElemStatusReq_t *m)
{
    if(len < PDI_FIELD_ELEM_STATUS_REQ_LEN) { UART7Send("PDI: 0x010C too short\r\n"); return false; }
    m->hdr = *hdr;
    uint32_t idx = PDI_HEADER_LEN;
    m->frameNumber = ReadU24_LE(&b[idx]); idx += 3;
    m->seqNumber   = ReadU16_LE(&b[idx]); idx += 2;
    memcpy(m->macCode, &b[idx], PDI_MAC_CODE_LEN); idx += PDI_MAC_CODE_LEN;
    return true;
}

static bool Parse_010D_FieldElemStatus(const uint8_t *b, uint32_t len,const PDI_Header_t *hdr, PDI_FieldElemStatus_t *m)
{
    const uint32_t fixedBeforeData = PDI_HEADER_LEN + 3 + 2 + 2; /* = 52 */
    if(len < fixedBeforeData + PDI_MAC_CODE_LEN)
    {
        UART7Send("PDI: 0x010D too short\r\n");
        return false;
    }
    m->hdr = *hdr;
    uint32_t idx = PDI_HEADER_LEN;
    m->frameNumber        = ReadU24_LE(&b[idx]); idx += 3;
    m->seqNumber          = ReadU16_LE(&b[idx]); idx += 2;
    m->totalFieldElements  = ReadU16_LE(&b[idx]); idx += 2;   /* idx == 52 here */

    uint32_t dataLen = len - idx - PDI_MAC_CODE_LEN;
    if(dataLen > PDI_FIELD_ELEM_MAX_BYTES)
    {
        UART7Send("PDI: 0x010D field element data exceeds buffer, truncating\r\n");
        dataLen = PDI_FIELD_ELEM_MAX_BYTES;
    }
    memcpy(m->fieldElementsData, &b[idx], dataLen);
    idx += dataLen;

    memcpy(m->macCode, &b[idx], PDI_MAC_CODE_LEN);
    return true;
}

static bool Parse_010E_TrainHandoverCancelAck(const uint8_t *b, uint32_t len,const PDI_Header_t *hdr, PDI_TrainHandoverCancelAck_t *m)
{
    if(len < PDI_TRAIN_HANDOVER_CANCEL_ACK_LEN) { UART7Send("PDI: 0x010E too short\r\n"); return false; }
    m->hdr = *hdr;
    uint32_t idx = PDI_HEADER_LEN;
    m->frameNumber     = ReadU24_LE(&b[idx]); idx += 3;
    m->seqNumber       = ReadU16_LE(&b[idx]); idx += 2;
    m->borderRfidTag    = ReadU16_LE(&b[idx]); idx += 2;
    m->onboardKavachId  = ReadU24_LE(&b[idx]); idx += 3;
    memcpy(m->macCode, &b[idx], PDI_MAC_CODE_LEN); idx += PDI_MAC_CODE_LEN;
    return true;
}

/*==============================================================================
 * Dispatcher - peeks message type at bytes 1-2
 *============================================================================*/
bool ParsePdiMessage(const char *buf, uint32_t len, PDI_Message_t *out , PDI_Header_t *out2)
{
    if(buf == NULL || out == NULL)
    {
        UART7Send("PDI parse: NULL argument\r\n");
        return false;
    }

    const uint8_t *b = (const uint8_t *)buf;

    if(!ParseCommonHeader(b, len, out2))
        return false;

    uint16_t msgType = out2->messageType;
    out->msgType = (PDI_MessageType_t)msgType;

    switch(msgType)
    {
    case MSG_CMD_PDI_VERSION_CHECK:       return Parse_0101_VersionCheckCmd(b, len,out2, &out->versionCheckCmd);
    case MSG_PDI_VERSION_CHECK:           return Parse_0102_VersionCheck(b, len,out2, &out->versionCheck);
    case MSG_HEART_BEAT:                  return Parse_0103_HeartBeat(b, len,out2, &out->heartBeat);
    case MSG_TRAIN_HANDOVER_REQUEST:      return Parse_0104_TrainHandoverReq(b, len,out2, &out->trainHandoverReq);
    case MSG_TRAIN_RRI:                   return Parse_0105_TrainRRI(b, len,out2, &out->trainRRI);
    case MSG_TRAIN_TAKEN_OVER:            return Parse_0106_TrainTakenOver(b, len,out2, &out->trainTakenOver);
    case MSG_TRAIN_HANDOVER_CANCELLATION: return Parse_0107_TrainHandoverCancel(b, len,out2, &out->trainHandoverCancel);
    case MSG_TRAIN_LENGTH_INFORMATION:    return Parse_0108_TrainLengthInfo(b, len,out2, &out->trainLengthInfo);
    case MSG_TRAIN_LENGTH_ACK:            return Parse_0109_TrainLengthAck(b, len,out2, &out->trainLengthAck);
    case MSG_TSL_ROUTE_REQUEST:           return Parse_010A_TslRouteReq(b, len,out2, &out->tslRouteReq);
    case MSG_TSL_INFORMATION:             return Parse_010B_TslInfo(b, len,out2, &out->tslInfo);
    case MSG_FIELD_ELEMENTS_STATUS_REQ:   return Parse_010C_FieldElemStatusReq(b, len,out2, &out->fieldElemStatusReq);
    case MSG_FIELD_ELEMENTS_STATUS:       return Parse_010D_FieldElemStatus(b, len,out2, &out->fieldElemStatus);
    case MSG_TRAIN_HANDOVER_CANCEL_ACK:   return Parse_010E_TrainHandoverCancelAck(b, len,out2, &out->trainHandoverCancelAck);

    default:
        UART7Send("PDI parse: unknown message type\r\n");
        return false;
    }
}
