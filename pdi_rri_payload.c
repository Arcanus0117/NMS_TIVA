#include "pdi_rri_payload.h"
#include <string.h>

extern void UART7Send(char *p);

/*==============================================================================
 * Bit reader
 *
 * bitIndex counts bits from the start of `buf`, byte 0 bit 0 = the very first
 * bit of the payload.
 *
 * MSB-first-within-byte is assumed here - see the big comment block in
 * pdi_rri_payload.h before changing this. To switch to LSB-first (i.e. match
 * radio_parse_reg_type1's get_bits() convention exactly), change:
 *     uint8_t bitInByte = 7 - ((*bitIndex) % 8);
 * to:
 *     uint8_t bitInByte = (*bitIndex) % 8;
 * Nothing else in this file needs to change.
 *============================================================================*/
static uint32_t PDI_RRI_GetBits(const uint8_t *buf, uint32_t *bitIndex, uint8_t numBits)
{
    uint32_t value = 0;
    uint8_t i;
    for ( i = 0; i < numBits; i++)
    {
        uint32_t byteIdx    = (*bitIndex) / 8;
        uint8_t  bitInByte  = 7 - (uint8_t)((*bitIndex) % 8);   /* MSB-first */
        uint8_t  bit        = (buf[byteIdx] >> bitInByte) & 0x01;

        value = (value << 1) | bit;
        (*bitIndex)++;
    }

    return value;
}

/*==============================================================================
 * Bit writer - mirror of PDI_RRI_GetBits(). Same MSB-first-within-byte
 * assumption; flip in lockstep with PDI_RRI_GetBits() if that ever changes.
 * Explicitly sets AND clears each bit (not just OR) so that patching a
 * field already written (see PDI_RRI_PatchBits below) is safe even if the
 * new value has 0 bits where a previous write left 1s.
 *============================================================================*/
static void PDI_RRI_SetBits(uint8_t *buf, uint32_t *bitIndex, uint8_t numBits, uint32_t value)
{
    int8_t i;
    for ( i = (int8_t)numBits - 1; i >= 0; i--)
    {
        uint32_t byteIdx   = (*bitIndex) / 8;
        uint8_t  bitInByte = 7 - (uint8_t)((*bitIndex) % 8);
        uint8_t  bit       = (uint8_t)((value >> i) & 0x01);

        if (bit)
        {
            buf[byteIdx] |= (uint8_t)(1u << bitInByte);
        }
        else
        {
            buf[byteIdx] &= (uint8_t)~(1u << bitInByte);
        }

        (*bitIndex)++;
    }
}

/* Writes `numBits` at an absolute bit offset without disturbing the caller's
 * running bitIndex - used to go back and fill in a SUB_PKT_LENGTH field once
 * the sub-packet body length is known. */
static void PDI_RRI_PatchBits(uint8_t *buf, uint32_t bitIndex, uint8_t numBits, uint32_t value)
{
    uint32_t idx = bitIndex;
    PDI_RRI_SetBits(buf, &idx, numBits, value);
}

/*==============================================================================
 * Individual sub-packet decoders.
 *
 * Each takes the buffer, a bitIndex already positioned just AFTER the common
 * SUB_PKT_TYPE + SUB_PKT_LENGTH fields (which the dispatcher reads first),
 * and the already-read subPktType/subPktLength values.
 *============================================================================*/

static void Decode_MovementAuthority(const uint8_t *b, uint32_t *bitIdx,
                                      uint8_t subPktType, uint8_t subPktLength,
                                      PDI_RRI_MovementAuthority_t *m)
{
    m->subPktType   = subPktType;
    m->subPktLength = subPktLength;

    m->frameOffset      = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 4);
    m->destLocoSos      = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 4);
    m->trainSectionType = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 2);
    m->curSigInfo        = PDI_RRI_GetBits(b, bitIdx, 17);
    m->curSigAspect     = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 6);
    m->nextSigAspect    = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 6);
    m->apprSigDist       = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 15);
    m->authorityType    = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 2);

    m->authorizedSpeed = 0;
    if (m->authorityType == 0x1)   /* '01' - OS Authority */
    {
        m->authorizedSpeed = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 6);
    }

    m->maWrtSig     = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 16);
    m->reqShortenMa = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 1);

    m->newMa = 0;
    if (m->reqShortenMa == 1)
    {
        m->newMa = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 16);
    }

    m->trnLenInfoSts = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 1);

    m->trnLenInfoType  = 0;
    m->refFrameNumTlm  = 0;
    m->refOffsetIntTlm = 0;
    if (m->trnLenInfoSts == 1)
    {
        m->trnLenInfoType  = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 1);
        m->refFrameNumTlm  = PDI_RRI_GetBits(b, bitIdx, 17);
        m->refOffsetIntTlm = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 8);
    }

    m->nextStnComm = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 1);

    m->apprStnIlcIbsId = 0;
    if (m->nextStnComm == 1)
    {
        m->apprStnIlcIbsId = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 16);
    }

    /* Remaining padding bits (if any) are skipped by the dispatcher, which
     * jumps to subPktStartBit + subPktLength*8 regardless of how many bits
     * we consumed here - see PDI_ParseRriPayload(). */
}

static void Decode_StaticSpeedProfile(const uint8_t *b, uint32_t *bitIdx,
                                       uint8_t subPktType, uint8_t subPktLength,
                                       PDI_RRI_StaticSpeedProfile_t *m)
{
    m->subPktType   = subPktType;
    m->subPktLength = subPktLength;

    m->entryCount = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 5);
    if (m->entryCount > PDI_RRI_MAX_SSP_ENTRIES)
    {
        UART7Send("PDI RRI: SSP entryCount clamped\r\n");
        m->entryCount = PDI_RRI_MAX_SSP_ENTRIES;
    }
    uint8_t i;
    for ( i = 0; i < m->entryCount; i++)
    {
        PDI_RRI_SSPEntry_t *e = &m->entries[i];

        e->distance   = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 15);
        e->speedClass = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 1);

        e->speedUniversal = 0;
        e->speedClassA = 0;
        e->speedClassB = 0;
        e->speedClassC = 0;

        if (e->speedClass == 0)
        {
            e->speedUniversal = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 6);
        }
        else
        {
            e->speedClassA = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 6);
            e->speedClassB = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 6);
            e->speedClassC = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 6);
        }
    }
}

static void Decode_GradientProfile(const uint8_t *b, uint32_t *bitIdx,
                                    uint8_t subPktType, uint8_t subPktLength,
                                    PDI_RRI_GradientProfile_t *m)
{
    m->subPktType   = subPktType;
    m->subPktLength = subPktLength;

    m->entryCount = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 5);
    if (m->entryCount > PDI_RRI_MAX_GRAD_ENTRIES)
    {
        UART7Send("PDI RRI: Gradient entryCount clamped\r\n");
        m->entryCount = PDI_RRI_MAX_GRAD_ENTRIES;
    }
    uint8_t i;
    for ( i = 0; i < m->entryCount; i++)
    {
        PDI_RRI_GradEntry_t *e = &m->entries[i];

        e->distance      = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 15);
        e->gdir          = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 1);
        e->gradientValue = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 5);
    }
}

static void Decode_LCGateProfile(const uint8_t *b, uint32_t *bitIdx,
                                  uint8_t subPktType, uint8_t subPktLength,
                                  PDI_RRI_LCGateProfile_t *m)
{
    m->subPktType   = subPktType;
    m->subPktLength = subPktLength;

    m->entryCount = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 5);
    if (m->entryCount > PDI_RRI_MAX_LC_ENTRIES)
    {
        UART7Send("PDI RRI: LC entryCount clamped\r\n");
        m->entryCount = PDI_RRI_MAX_LC_ENTRIES;
    }
    uint8_t i;
    for ( i = 0; i < m->entryCount; i++)
    {
        PDI_RRI_LCEntry_t *e = &m->entries[i];

        e->distance        = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 15);
        e->idNumeric        = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 10);
        e->idAlphaSuffix    = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 3);
        e->manningType      = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 1);
        e->lcClass          = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 3);
        e->autoWhistleEn    = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 1);

        e->autoWhistleType = 0;
        if (e->autoWhistleEn == 1)
        {
            e->autoWhistleType = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 2);
        }
    }
}

static void Decode_TurnoutSpeedProfile(const uint8_t *b, uint32_t *bitIdx,
                                       uint8_t subPktType, uint8_t subPktLength,
                                       PDI_RRI_TurnoutSpeedProfile_t *m)
{
    m->subPktType   = subPktType;
    m->subPktLength = subPktLength;

    m->toCount = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 2);
    if (m->toCount > PDI_RRI_MAX_TO_ENTRIES)
    {
        UART7Send("PDI RRI: Turnout toCount clamped\r\n");
        m->toCount = PDI_RRI_MAX_TO_ENTRIES;
    }
    uint8_t i;
    for ( i = 0; i < m->toCount; i++)
    {
        PDI_RRI_TurnoutEntry_t *e = &m->entries[i];

        e->speed = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 5);

        e->diffDistTo = 0;
        e->lDist      = 0;

        /* "restricted" = has a real speed value: not 0 (not used) and not
         * 0x1F/31 (unrestricted). Reserved codes 0x13-0x1E are not expected
         * on the wire but are treated the same as "no distance follows". */
        if (e->speed != 0x00 && e->speed != 0x1F)
        {
            e->diffDistTo = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 15);
            e->lDist      = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 12);
        }
    }
}

static void Decode_TagLinkingInfo(const uint8_t *b, uint32_t *bitIdx,
                                   uint8_t subPktType, uint8_t subPktLength,
                                   PDI_RRI_TagLinkingInfo_t *m)
{
    m->subPktType   = subPktType;
    m->subPktLength = subPktLength;

    m->distDupTag   = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 4);
    m->routeRfidCnt = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 6);

    uint8_t rfidCnt = m->routeRfidCnt;
    if (rfidCnt > PDI_RRI_MAX_TLI_ENTRIES)
    {
        UART7Send("PDI RRI: TLI routeRfidCnt clamped\r\n");
        rfidCnt = PDI_RRI_MAX_TLI_ENTRIES;
    }

    /* routeRfidCnt == 63 is "reserved for future" -> no route entries follow */
    if (m->routeRfidCnt >= 1 && m->routeRfidCnt <= 62)
    {
        uint8_t i;
        for ( i = 0; i < rfidCnt; i++)
        {
            PDI_RRI_TLIRouteEntry_t *e = &m->routeEntries[i];

            e->distNxtRfid  = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 11);
            e->nxtRfidTagId = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 10);
            e->dupTagDir    = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 1);
        }
    }

    m->absLocReset = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 1);

    m->startDistToLocReset = 0;
    m->adjLocoDir          = 0;
    m->absLocCorrection    = 0;

    if (m->absLocReset > 0)
    {
        m->startDistToLocReset = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 15);
        m->adjLocoDir          = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 2);
        m->absLocCorrection    = PDI_RRI_GetBits(b, bitIdx, 23);
    }

    m->adjLineCnt = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 3);

    memset(m->lineTin, 0, sizeof(m->lineTin));
    if (m->adjLineCnt <= 5)   /* 6=reserved, 7=unknown -> no LINE_TIN follows */
    {
        uint8_t i;
        for ( i = 0; i <= m->adjLineCnt && i < PDI_RRI_MAX_TIN_ENTRIES; i++)
        {
            m->lineTin[i] = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 9);
        }
    }
}

static void Decode_TrackConditionData(const uint8_t *b, uint32_t *bitIdx,
                                       uint8_t subPktType, uint8_t subPktLength,
                                       PDI_RRI_TrackConditionData_t *m)
{
    m->subPktType   = subPktType;
    m->subPktLength = subPktLength;

    m->entryCount = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 4);
    if (m->entryCount > PDI_RRI_MAX_TC_ENTRIES)
    {
        UART7Send("PDI RRI: TrackCond entryCount clamped\r\n");
        m->entryCount = PDI_RRI_MAX_TC_ENTRIES;
    }
    uint8_t i;
    for ( i = 0; i < m->entryCount; i++)
    {
        PDI_RRI_TrackCondEntry_t *e = &m->entries[i];

        e->trackCondType = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 4);
        e->startDist     = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 15);
        e->length        = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 15);
    }
}

static void Decode_TSRProfile(const uint8_t *b, uint32_t *bitIdx,
                               uint8_t subPktType, uint8_t subPktLength,
                               PDI_RRI_TSRProfile_t *m)
{
    m->subPktType   = subPktType;
    m->subPktLength = subPktLength;

    m->tsrStatus  = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 2);
    m->entryCount = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 5);

    if (m->entryCount > PDI_RRI_MAX_TSR_ENTRIES)
    {
        UART7Send("PDI RRI: TSR entryCount clamped\r\n");
        m->entryCount = PDI_RRI_MAX_TSR_ENTRIES;
    }
    uint8_t i;
    for ( i = 0; i < m->entryCount; i++)
    {
        PDI_RRI_TSREntry_t *e = &m->entries[i];

        e->tsrId    = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 8);
        e->distance = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 15);
        e->length   = (uint16_t)PDI_RRI_GetBits(b, bitIdx, 15);
        e->tsrClass = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 1);

        e->universalSpeed = 0;
        e->classASpeed = 0;
        e->classBSpeed = 0;
        e->classCSpeed = 0;

        if (e->tsrClass == 0)
        {
            e->universalSpeed = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 6);
        }
        else
        {
            e->classASpeed = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 6);
            e->classBSpeed = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 6);
            e->classCSpeed = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 6);
        }

        e->whistle = (uint8_t)PDI_RRI_GetBits(b, bitIdx, 2);
    }
}

/*==============================================================================
 * Individual sub-packet encoders - mirror of the decoders above, same field
 * order, same conditional-field rules. Each writes only the BODY (the caller
 * / dispatcher writes SUB_PKT_TYPE + SUB_PKT_LENGTH around it).
 *============================================================================*/

static void Encode_MovementAuthority(uint8_t *b, uint32_t *bitIdx, const PDI_RRI_MovementAuthority_t *m)
{
    PDI_RRI_SetBits(b, bitIdx, 4, m->frameOffset);
    PDI_RRI_SetBits(b, bitIdx, 4, m->destLocoSos);
    PDI_RRI_SetBits(b, bitIdx, 2, m->trainSectionType);
    PDI_RRI_SetBits(b, bitIdx, 17, m->curSigInfo);
    PDI_RRI_SetBits(b, bitIdx, 6, m->curSigAspect);
    PDI_RRI_SetBits(b, bitIdx, 6, m->nextSigAspect);
    PDI_RRI_SetBits(b, bitIdx, 15, m->apprSigDist);
    PDI_RRI_SetBits(b, bitIdx, 2, m->authorityType);

    if (m->authorityType == 0x1)
    {
        PDI_RRI_SetBits(b, bitIdx, 6, m->authorizedSpeed);
    }

    PDI_RRI_SetBits(b, bitIdx, 16, m->maWrtSig);
    PDI_RRI_SetBits(b, bitIdx, 1, m->reqShortenMa);

    if (m->reqShortenMa == 1)
    {
        PDI_RRI_SetBits(b, bitIdx, 16, m->newMa);
    }

    PDI_RRI_SetBits(b, bitIdx, 1, m->trnLenInfoSts);

    if (m->trnLenInfoSts == 1)
    {
        PDI_RRI_SetBits(b, bitIdx, 1, m->trnLenInfoType);
        PDI_RRI_SetBits(b, bitIdx, 17, m->refFrameNumTlm);
        PDI_RRI_SetBits(b, bitIdx, 8, m->refOffsetIntTlm);
    }

    PDI_RRI_SetBits(b, bitIdx, 1, m->nextStnComm);

    if (m->nextStnComm == 1)
    {
        PDI_RRI_SetBits(b, bitIdx, 16, m->apprStnIlcIbsId);
    }
}

static void Encode_StaticSpeedProfile(uint8_t *b, uint32_t *bitIdx, const PDI_RRI_StaticSpeedProfile_t *m)
{
    PDI_RRI_SetBits(b, bitIdx, 5, m->entryCount);
    uint8_t i;
    for ( i = 0; i < m->entryCount && i < PDI_RRI_MAX_SSP_ENTRIES; i++)
    {
        const PDI_RRI_SSPEntry_t *e = &m->entries[i];

        PDI_RRI_SetBits(b, bitIdx, 15, e->distance);
        PDI_RRI_SetBits(b, bitIdx, 1, e->speedClass);

        if (e->speedClass == 0)
        {
            PDI_RRI_SetBits(b, bitIdx, 6, e->speedUniversal);
        }
        else
        {
            PDI_RRI_SetBits(b, bitIdx, 6, e->speedClassA);
            PDI_RRI_SetBits(b, bitIdx, 6, e->speedClassB);
            PDI_RRI_SetBits(b, bitIdx, 6, e->speedClassC);
        }
    }
}

static void Encode_GradientProfile(uint8_t *b, uint32_t *bitIdx, const PDI_RRI_GradientProfile_t *m)
{
    PDI_RRI_SetBits(b, bitIdx, 5, m->entryCount);
    uint8_t i;
    for ( i = 0; i < m->entryCount && i < PDI_RRI_MAX_GRAD_ENTRIES; i++)
    {
        const PDI_RRI_GradEntry_t *e = &m->entries[i];

        PDI_RRI_SetBits(b, bitIdx, 15, e->distance);
        PDI_RRI_SetBits(b, bitIdx, 1, e->gdir);
        PDI_RRI_SetBits(b, bitIdx, 5, e->gradientValue);
    }
}

static void Encode_LCGateProfile(uint8_t *b, uint32_t *bitIdx, const PDI_RRI_LCGateProfile_t *m)
{
    PDI_RRI_SetBits(b, bitIdx, 5, m->entryCount);
    uint8_t i;
    for ( i = 0; i < m->entryCount && i < PDI_RRI_MAX_LC_ENTRIES; i++)
    {
        const PDI_RRI_LCEntry_t *e = &m->entries[i];

        PDI_RRI_SetBits(b, bitIdx, 15, e->distance);
        PDI_RRI_SetBits(b, bitIdx, 10, e->idNumeric);
        PDI_RRI_SetBits(b, bitIdx, 3, e->idAlphaSuffix);
        PDI_RRI_SetBits(b, bitIdx, 1, e->manningType);
        PDI_RRI_SetBits(b, bitIdx, 3, e->lcClass);
        PDI_RRI_SetBits(b, bitIdx, 1, e->autoWhistleEn);

        if (e->autoWhistleEn == 1)
        {
            PDI_RRI_SetBits(b, bitIdx, 2, e->autoWhistleType);
        }
    }
}

static void Encode_TurnoutSpeedProfile(uint8_t *b, uint32_t *bitIdx, const PDI_RRI_TurnoutSpeedProfile_t *m)
{
    PDI_RRI_SetBits(b, bitIdx, 2, m->toCount);
    uint8_t i;
    for ( i = 0; i < m->toCount && i < PDI_RRI_MAX_TO_ENTRIES; i++)
    {
        const PDI_RRI_TurnoutEntry_t *e = &m->entries[i];

        PDI_RRI_SetBits(b, bitIdx, 5, e->speed);

        if (e->speed != 0x00 && e->speed != 0x1F)
        {
            PDI_RRI_SetBits(b, bitIdx, 15, e->diffDistTo);
            PDI_RRI_SetBits(b, bitIdx, 12, e->lDist);
        }
    }
}

static void Encode_TagLinkingInfo(uint8_t *b, uint32_t *bitIdx, const PDI_RRI_TagLinkingInfo_t *m)
{
    PDI_RRI_SetBits(b, bitIdx, 4, m->distDupTag);
    PDI_RRI_SetBits(b, bitIdx, 6, m->routeRfidCnt);

    if (m->routeRfidCnt >= 1 && m->routeRfidCnt <= 62)
    {
        uint8_t i;
        for ( i = 0; i < m->routeRfidCnt && i < PDI_RRI_MAX_TLI_ENTRIES; i++)
        {
            const PDI_RRI_TLIRouteEntry_t *e = &m->routeEntries[i];

            PDI_RRI_SetBits(b, bitIdx, 11, e->distNxtRfid);
            PDI_RRI_SetBits(b, bitIdx, 10, e->nxtRfidTagId);
            PDI_RRI_SetBits(b, bitIdx, 1, e->dupTagDir);
        }
    }

    PDI_RRI_SetBits(b, bitIdx, 1, m->absLocReset);

    if (m->absLocReset > 0)
    {
        PDI_RRI_SetBits(b, bitIdx, 15, m->startDistToLocReset);
        PDI_RRI_SetBits(b, bitIdx, 2, m->adjLocoDir);
        PDI_RRI_SetBits(b, bitIdx, 23, m->absLocCorrection);
    }

    PDI_RRI_SetBits(b, bitIdx, 3, m->adjLineCnt);

    if (m->adjLineCnt <= 5)
    {
        uint8_t i;
        for ( i = 0; i <= m->adjLineCnt && i < PDI_RRI_MAX_TIN_ENTRIES; i++)
        {
            PDI_RRI_SetBits(b, bitIdx, 9, m->lineTin[i]);
        }
    }
}

static void Encode_TrackConditionData(uint8_t *b, uint32_t *bitIdx, const PDI_RRI_TrackConditionData_t *m)
{
    PDI_RRI_SetBits(b, bitIdx, 4, m->entryCount);
    uint8_t i;
    for ( i = 0; i < m->entryCount && i < PDI_RRI_MAX_TC_ENTRIES; i++)
    {
        const PDI_RRI_TrackCondEntry_t *e = &m->entries[i];

        PDI_RRI_SetBits(b, bitIdx, 4, e->trackCondType);
        PDI_RRI_SetBits(b, bitIdx, 15, e->startDist);
        PDI_RRI_SetBits(b, bitIdx, 15, e->length);
    }
}

static void Encode_TSRProfile(uint8_t *b, uint32_t *bitIdx, const PDI_RRI_TSRProfile_t *m)
{
    PDI_RRI_SetBits(b, bitIdx, 2, m->tsrStatus);
    PDI_RRI_SetBits(b, bitIdx, 5, m->entryCount);
    uint8_t i;
    for ( i = 0; i < m->entryCount && i < PDI_RRI_MAX_TSR_ENTRIES; i++)
    {
        const PDI_RRI_TSREntry_t *e = &m->entries[i];

        PDI_RRI_SetBits(b, bitIdx, 8, e->tsrId);
        PDI_RRI_SetBits(b, bitIdx, 15, e->distance);
        PDI_RRI_SetBits(b, bitIdx, 15, e->length);
        PDI_RRI_SetBits(b, bitIdx, 1, e->tsrClass);

        if (e->tsrClass == 0)
        {
            PDI_RRI_SetBits(b, bitIdx, 6, e->universalSpeed);
        }
        else
        {
            PDI_RRI_SetBits(b, bitIdx, 6, e->classASpeed);
            PDI_RRI_SetBits(b, bitIdx, 6, e->classBSpeed);
            PDI_RRI_SetBits(b, bitIdx, 6, e->classCSpeed);
        }

        PDI_RRI_SetBits(b, bitIdx, 2, e->whistle);
    }
}

/* Maps a decoded-kind tag back to its on-wire SUB_PKT_TYPE nibble. Returns
 * false for PDI_RRI_DECODED_NONE / unrecognized kinds. */
static bool KindToSubPktType(PDI_RRI_DecodedKind_t kind, uint8_t *outType)
{
    switch (kind)
    {
    case PDI_RRI_DECODED_MA:   *outType = PDI_RRI_SUBPKT_MOVEMENT_AUTHORITY;   return true;
    case PDI_RRI_DECODED_SSP:  *outType = PDI_RRI_SUBPKT_STATIC_SPEED_PROFILE; return true;
    case PDI_RRI_DECODED_GRAD: *outType = PDI_RRI_SUBPKT_GRADIENT_PROFILE;     return true;
    case PDI_RRI_DECODED_LC:   *outType = PDI_RRI_SUBPKT_LC_GATE_PROFILE;      return true;
    case PDI_RRI_DECODED_TSP:  *outType = PDI_RRI_SUBPKT_TURNOUT_SPEED;        return true;
    case PDI_RRI_DECODED_TLI:  *outType = PDI_RRI_SUBPKT_TAG_LINKING;          return true;
    case PDI_RRI_DECODED_TCD:  *outType = PDI_RRI_SUBPKT_TRACK_CONDITION;      return true;
    case PDI_RRI_DECODED_TSR:  *outType = PDI_RRI_SUBPKT_TSR_PROFILE;          return true;
    default:                   return false;
    }
}

uint32_t PDI_BuildRriPayload(uint8_t *payload, uint32_t payloadMaxBytes, const PDI_RRI_Decoded_t *in)
{
    if (payload == NULL || in == NULL)
    {
        UART7Send("PDI RRI build: NULL argument\r\n");
        return 0;
    }

    memset(payload, 0, payloadMaxBytes);

    uint32_t bitIdx  = 0;
    uint32_t maxBits = payloadMaxBytes * 8;
    uint8_t i;
    for ( i = 0; i < in->count && i < PDI_RRI_MAX_SUBPACKETS; i++)
    {
        const PDI_RRI_SubPacket_t *sp = &in->subPackets[i];
        uint8_t subPktType;

        if (!KindToSubPktType(sp->kind, &subPktType))
        {
            UART7Send("PDI RRI build: skipping sub-packet with unknown kind\r\n");
            continue;
        }

        if (bitIdx + 11 > maxBits)
        {
            UART7Send("PDI RRI build: out of buffer space for sub-packet header\r\n");
            break;
        }

        PDI_RRI_SetBits(payload, &bitIdx, 4, subPktType);

        uint32_t lengthFieldBit = bitIdx;         /* patched once body length is known */
        PDI_RRI_SetBits(payload, &bitIdx, 7, 0);  /* placeholder */

        switch (sp->kind)
        {
        case PDI_RRI_DECODED_MA:   Encode_MovementAuthority(payload, &bitIdx, &sp->u.ma);     break;
        case PDI_RRI_DECODED_SSP:  Encode_StaticSpeedProfile(payload, &bitIdx, &sp->u.ssp);   break;
        case PDI_RRI_DECODED_GRAD: Encode_GradientProfile(payload, &bitIdx, &sp->u.grad);     break;
        case PDI_RRI_DECODED_LC:   Encode_LCGateProfile(payload, &bitIdx, &sp->u.lc);         break;
        case PDI_RRI_DECODED_TSP:  Encode_TurnoutSpeedProfile(payload, &bitIdx, &sp->u.tsp);  break;
        case PDI_RRI_DECODED_TLI:  Encode_TagLinkingInfo(payload, &bitIdx, &sp->u.tli);       break;
        case PDI_RRI_DECODED_TCD:  Encode_TrackConditionData(payload, &bitIdx, &sp->u.tcd);   break;
        case PDI_RRI_DECODED_TSR:  Encode_TSRProfile(payload, &bitIdx, &sp->u.tsr);           break;
        default: break;
        }

        /* Byte-align: SUB_PKT_LENGTH is defined in bytes, and the decoder's
         * dispatcher jumps to (start + length*8) regardless of body bit
         * count, so padding here is what actually enforces that alignment. */
        if (bitIdx % 8 != 0)
        {
            bitIdx += 8 - (bitIdx % 8);
        }

        /* lengthFieldBit sits right after the 4-bit SUB_PKT_TYPE, so the true
         * sub-packet start (SUB_PKT_TYPE's first bit) is lengthFieldBit - 4. */
        uint32_t subPktLenBytes = (bitIdx - (lengthFieldBit - 4)) / 8;

        if (subPktLenBytes > 127)
        {
            UART7Send("PDI RRI build: sub-packet exceeds 127 bytes, clamped\r\n");
            subPktLenBytes = 127;
        }

        PDI_RRI_PatchBits(payload, lengthFieldBit, 7, subPktLenBytes);
    }

    return (bitIdx + 7) / 8;   /* bytes actually used, rounded up */
}

/*==============================================================================
 * Dispatcher
 *
 * Each sub-packet is self-describing: 4-bit SUB_PKT_TYPE + 7-bit
 * SUB_PKT_LENGTH (bytes). We read those two fields, decode the body with the
 * matching decoder, and THEN unconditionally jump bitIdx to
 * (subPktStartBit + subPktLength*8) to move to the next sub-packet. This
 * makes the walk robust to any padding-bit miscounts inside a decoder - the
 * declared length is authoritative, same spirit as the length checks already
 * used in Parse_0105_TrainRRI() for the outer PDI framing.
 *============================================================================*/
bool PDI_ParseRriPayload(const uint8_t *payload, uint32_t payloadLenBytes, PDI_RRI_Decoded_t *out)
{
    if (payload == NULL || out == NULL)
    {
        UART7Send("PDI RRI: NULL argument\r\n");
        return false;
    }

    memset(out, 0, sizeof(*out));

    uint32_t bitIdx    = 0;
    uint32_t totalBits = payloadLenBytes * 8;

    /* Need at least 11 bits (4 + 7) for one more sub-packet header */
    while (bitIdx + 11 <= totalBits && out->count < PDI_RRI_MAX_SUBPACKETS)
    {
        uint32_t subPktStartBit = bitIdx;

        uint8_t subPktType   = (uint8_t)PDI_RRI_GetBits(payload, &bitIdx, 4);
        uint8_t subPktLength = (uint8_t)PDI_RRI_GetBits(payload, &bitIdx, 7);

        if (subPktLength == 0)
        {
            UART7Send("PDI RRI: sub-packet length 0, stopping\r\n");
            break;
        }

        uint32_t subPktEndBit = subPktStartBit + ((uint32_t)subPktLength * 8);
        if (subPktEndBit > totalBits)
        {
            UART7Send("PDI RRI: sub-packet length exceeds payload, stopping\r\n");
            break;
        }

        PDI_RRI_SubPacket_t *slot = &out->subPackets[out->count];

        switch ((PDI_RRI_SubPktType_t)subPktType)
        {
        case PDI_RRI_SUBPKT_MOVEMENT_AUTHORITY:
            slot->kind = PDI_RRI_DECODED_MA;
            Decode_MovementAuthority(payload, &bitIdx, subPktType, subPktLength, &slot->u.ma);
            break;

        case PDI_RRI_SUBPKT_STATIC_SPEED_PROFILE:
            slot->kind = PDI_RRI_DECODED_SSP;
            Decode_StaticSpeedProfile(payload, &bitIdx, subPktType, subPktLength, &slot->u.ssp);
            break;

        case PDI_RRI_SUBPKT_GRADIENT_PROFILE:
            slot->kind = PDI_RRI_DECODED_GRAD;
            Decode_GradientProfile(payload, &bitIdx, subPktType, subPktLength, &slot->u.grad);
            break;

        case PDI_RRI_SUBPKT_LC_GATE_PROFILE:
            slot->kind = PDI_RRI_DECODED_LC;
            Decode_LCGateProfile(payload, &bitIdx, subPktType, subPktLength, &slot->u.lc);
            break;

        case PDI_RRI_SUBPKT_TURNOUT_SPEED:
            slot->kind = PDI_RRI_DECODED_TSP;
            Decode_TurnoutSpeedProfile(payload, &bitIdx, subPktType, subPktLength, &slot->u.tsp);
            break;

        case PDI_RRI_SUBPKT_TAG_LINKING:
            slot->kind = PDI_RRI_DECODED_TLI;
            Decode_TagLinkingInfo(payload, &bitIdx, subPktType, subPktLength, &slot->u.tli);
            break;

        case PDI_RRI_SUBPKT_TRACK_CONDITION:
            slot->kind = PDI_RRI_DECODED_TCD;
            Decode_TrackConditionData(payload, &bitIdx, subPktType, subPktLength, &slot->u.tcd);
            break;

        case PDI_RRI_SUBPKT_TSR_PROFILE:
            slot->kind = PDI_RRI_DECODED_TSR;
            Decode_TSRProfile(payload, &bitIdx, subPktType, subPktLength, &slot->u.tsr);
            break;

        default:
            UART7Send("PDI RRI: unknown sub-packet type\r\n");
            slot->kind = PDI_RRI_DECODED_NONE;
            break;
        }

        out->count++;

        /* Authoritative resync to the declared sub-packet boundary, absorbing
         * any padding bits regardless of how many bits the decoder consumed. */
        bitIdx = subPktEndBit;
    }

    return true;
}
