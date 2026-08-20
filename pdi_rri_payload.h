#ifndef PDI_RRI_PAYLOAD_H
#define PDI_RRI_PAYLOAD_H

#include <stdint.h>
#include <stdbool.h>

/*==============================================================================
 * PDI TrainRRI (0x0105) payload decoder
 *
 * The `payload[]` field inside PDI_TrainRRI_t (see pdi_messages.c) carries the
 * same sub-packet content that STCAS sends Station->Onboard as the "Regular
 * Packet" over radio (Annexure-C, Clause C.4.2), just relayed over the PDI/TCP
 * link between S-KAVACH systems (Annexure-P). The sub-packets present are, in
 * the order the spec lists them:
 *
 *   0000 - Movement Authority
 *   0001 - Static Speed Profile
 *   0010 - Gradient Profile
 *   0011 - LC Gate Profile
 *   0100 - Turnout Speed Profile
 *   0101 - Tag Linking Information
 *   0110 - Track Condition Data
 *   0111 - Temporary Speed Restrictions (TSR) Profile
 *
 * Each sub-packet starts with SUB_PKT_TYPE (4 bits) + SUB_PKT_LENGTH (7 bits,
 * length of that sub-packet in BYTES). Only sub-packets that changed since the
 * last MA are sent (Annexure-C C.4.1 note: only MA is sent every cycle; SSP
 * and others are sent when MA is extended/modified).
 *
 * IMPORTANT ASSUMPTION - BIT ORDER:
 * Annexure-C clause C.3.1.12 ("In the bit-stream Over-The-Air, LSB shall be
 * transmitted first") applies to the RADIO link. It is not established here
 * that the PDI/TCP link between S-KAVACH systems (Annexure-P) uses the same
 * convention. This decoder reads bits MSB-first within each byte, matching
 * how fields such as CUR_SIG_INFO are enumerated in the spec tables
 * (a16 a15 ... a1 a0, MSB listed first). If a real captured PDI frame decodes
 * to garbage/misaligned fields, the first thing to try is flipping
 * PDI_RRI_GetBits() to LSB-first (see comment at its definition) - everything
 * else in this file is agnostic to that choice.
 *============================================================================*/

typedef enum
{
    PDI_RRI_SUBPKT_MOVEMENT_AUTHORITY   = 0x0,
    PDI_RRI_SUBPKT_STATIC_SPEED_PROFILE = 0x1,
    PDI_RRI_SUBPKT_GRADIENT_PROFILE     = 0x2,
    PDI_RRI_SUBPKT_LC_GATE_PROFILE      = 0x3,
    PDI_RRI_SUBPKT_TURNOUT_SPEED        = 0x4,
    PDI_RRI_SUBPKT_TAG_LINKING          = 0x5,
    PDI_RRI_SUBPKT_TRACK_CONDITION      = 0x6,
    PDI_RRI_SUBPKT_TSR_PROFILE          = 0x7
} PDI_RRI_SubPktType_t;

/* Max array counts per spec field widths (worst case, not typical case) */
#define PDI_RRI_MAX_SSP_ENTRIES   31   /* LM_Speed_Info_CNT: 5 bits, 1-31 */
#define PDI_RRI_MAX_GRAD_ENTRIES  31   /* LM_Grad_Info_CNT: 5 bits, 1-31 */
#define PDI_RRI_MAX_LC_ENTRIES    31   /* LM_LC_Info_CNT: 5 bits, 0-31 */
#define PDI_RRI_MAX_TO_ENTRIES    3    /* TO_CNT: 2 bits, 0-3 */
#define PDI_RRI_MAX_TLI_ENTRIES   62   /* ROUTE_RFID_CNT: 6 bits, 1-62 (63=reserved) */
#define PDI_RRI_MAX_TIN_ENTRIES   6    /* ADJ_LINE_CNT: 0-5, loop is i <= cnt -> up to 6 */
#define PDI_RRI_MAX_TC_ENTRIES    15   /* TRACKCOND_CNT: 4 bits, 0-15 */
#define PDI_RRI_MAX_TSR_ENTRIES   31   /* TSR_Info_CNT: 5 bits, 0-31 */

/* ---------------- Movement Authority (SUB_PKT_TYPE 0000) ---------------- */
typedef struct
{
    uint8_t  subPktType;        /* 4 bits, expect 0x0 */
    uint8_t  subPktLength;      /* 7 bits, bytes */
    uint8_t  frameOffset;       /* 4 bits */
    uint8_t  destLocoSos;       /* 4 bits */
    uint8_t  trainSectionType;  /* 2 bits */
    uint32_t curSigInfo;        /* 17 bits */
    uint8_t  curSigAspect;      /* 6 bits */
    uint8_t  nextSigAspect;     /* 6 bits */
    uint16_t apprSigDist;       /* 15 bits */
    uint8_t  authorityType;     /* 2 bits: 00 not used,01 OS,10 FS,11 SR */
    uint8_t  authorizedSpeed;   /* 6 bits - valid only if authorityType == 0x1 */
    uint16_t maWrtSig;          /* 16 bits */
    uint8_t  reqShortenMa;      /* 1 bit */
    uint16_t newMa;             /* 16 bits - valid only if reqShortenMa == 1 */
    uint8_t  trnLenInfoSts;     /* 1 bit */
    uint8_t  trnLenInfoType;    /* 1 bit  - valid only if trnLenInfoSts == 1 */
    uint32_t refFrameNumTlm;    /* 17 bits - valid only if trnLenInfoSts == 1 */
    uint8_t  refOffsetIntTlm;   /* 8 bits  - valid only if trnLenInfoSts == 1 */
    uint8_t  nextStnComm;       /* 1 bit */
    uint16_t apprStnIlcIbsId;   /* 16 bits - valid only if nextStnComm == 1 */
} PDI_RRI_MovementAuthority_t;

/* ---------------- Static Speed Profile (SUB_PKT_TYPE 0001) ---------------- */
typedef struct
{
    uint16_t distance;        /* 15 bits, meters */
    uint8_t  speedClass;      /* 1 bit: 0 = universal speed follows, 1 = classified A/B/C follow */
    uint8_t  speedUniversal;  /* 6 bits - valid if speedClass == 0 */
    uint8_t  speedClassA;     /* 6 bits - valid if speedClass == 1 */
    uint8_t  speedClassB;     /* 6 bits - valid if speedClass == 1 */
    uint8_t  speedClassC;     /* 6 bits - valid if speedClass == 1 */
} PDI_RRI_SSPEntry_t;

typedef struct
{
    uint8_t             subPktType;
    uint8_t             subPktLength;
    uint8_t             entryCount;                          /* 5 bits, 1-31 */
    PDI_RRI_SSPEntry_t  entries[PDI_RRI_MAX_SSP_ENTRIES];
} PDI_RRI_StaticSpeedProfile_t;

/* ---------------- Gradient Profile (SUB_PKT_TYPE 0010) ---------------- */
typedef struct
{
    uint16_t distance;       /* 15 bits, meters */
    uint8_t  gdir;           /* 1 bit: 0 downhill, 1 uphill */
    uint8_t  gradientValue;  /* 5 bits, 0-30 (31 reserved) */
} PDI_RRI_GradEntry_t;

typedef struct
{
    uint8_t              subPktType;
    uint8_t              subPktLength;
    uint8_t              entryCount;                          /* 5 bits, 1-31 */
    PDI_RRI_GradEntry_t  entries[PDI_RRI_MAX_GRAD_ENTRIES];
} PDI_RRI_GradientProfile_t;

/* ---------------- LC Gate Profile (SUB_PKT_TYPE 0011) ---------------- */
typedef struct
{
    uint16_t distance;         /* 15 bits, meters, start distance of LC from ref position */
    uint16_t idNumeric;        /* 10 bits: 0 invalid, 1-1021 gate no, 1022 out-of-range, 1023 spare */
    uint8_t  idAlphaSuffix;    /* 3 bits: suffix a/b/c/d/e etc. */
    uint8_t  manningType;      /* 1 bit: 0 manned, 1 unmanned */
    uint8_t  lcClass;          /* 3 bits: Spl/A/B1/B2/B/C/D/Spare */
    uint8_t  autoWhistleEn;    /* 1 bit */
    uint8_t  autoWhistleType;  /* 2 bits - valid only if autoWhistleEn == 1 */
} PDI_RRI_LCEntry_t;

typedef struct
{
    uint8_t             subPktType;
    uint8_t             subPktLength;
    uint8_t             entryCount;                        /* 5 bits, 0-31 */
    PDI_RRI_LCEntry_t   entries[PDI_RRI_MAX_LC_ENTRIES];
} PDI_RRI_LCGateProfile_t;

/* ---------------- Turnout Speed Profile (SUB_PKT_TYPE 0100) ---------------- */
typedef struct
{
    uint8_t  speed;       /* 5 bits, TO_SPEED code: 0=not used, 1-18=5..90kmph steps of 5, 31=unrestricted */
    uint16_t diffDistTo;  /* 15 bits - valid only if speed is "restricted" (not 0 and not 0x1F) */
    uint16_t lDist;       /* 12 bits (release distance) - valid together with diffDistTo */
} PDI_RRI_TurnoutEntry_t;

typedef struct
{
    uint8_t                 subPktType;
    uint8_t                 subPktLength;
    uint8_t                 toCount;                          /* 2 bits, 0-3 */
    PDI_RRI_TurnoutEntry_t  entries[PDI_RRI_MAX_TO_ENTRIES];
} PDI_RRI_TurnoutSpeedProfile_t;

/* ---------------- Tag Linking Information (SUB_PKT_TYPE 0101) ---------------- */
typedef struct
{
    uint16_t distNxtRfid;   /* 11 bits, distance from previous RFID, meters (first tag from last ref RFID) */
    uint16_t nxtRfidTagId;  /* 10 bits */
    uint8_t  dupTagDir;     /* 1 bit: 0 nominal, 1 reverse */
} PDI_RRI_TLIRouteEntry_t;

typedef struct
{
    uint8_t  subPktType;
    uint8_t  subPktLength;

    uint8_t  distDupTag;    /* 4 bits, distance between main/duplicate tag; 0000 <1m, 1111 invalid */
    uint8_t  routeRfidCnt;  /* 6 bits, 0-62 valid, 63 reserved */
    PDI_RRI_TLIRouteEntry_t routeEntries[PDI_RRI_MAX_TLI_ENTRIES];

    uint8_t  absLocReset;          /* 1 bit: 0 no locational error, 1 location correction follows */
    uint16_t startDistToLocReset;  /* 15 bits - valid only if absLocReset > 0 */
    uint8_t  adjLocoDir;           /* 2 bits  - valid only if absLocReset > 0 */
    uint32_t absLocCorrection;     /* 23 bits - valid only if absLocReset > 0 */

    uint8_t  adjLineCnt;                          /* 3 bits, 0-5 (6=reserved,7=unknown) */
    uint16_t lineTin[PDI_RRI_MAX_TIN_ENTRIES];    /* 9 bits each; (adjLineCnt + 1) entries, valid only if adjLineCnt in 0..5 */
} PDI_RRI_TagLinkingInfo_t;

/* ---------------- Track Condition Data (SUB_PKT_TYPE 0110) ---------------- */
typedef struct
{
    uint8_t  trackCondType;  /* 4 bits: dead stop / radio hole / non-stop area / tunnel / neutral / horn / reversing / fouling mark / territory exit ... */
    uint16_t startDist;      /* 15 bits, meters from reference RFID */
    uint16_t length;         /* 15 bits, meters */
} PDI_RRI_TrackCondEntry_t;

typedef struct
{
    uint8_t                   subPktType;
    uint8_t                   subPktLength;
    uint8_t                   entryCount;                       /* 4 bits, 0-15 */
    PDI_RRI_TrackCondEntry_t  entries[PDI_RRI_MAX_TC_ENTRIES];
} PDI_RRI_TrackConditionData_t;

/* ---------------- TSR Profile (SUB_PKT_TYPE 0111) ---------------- */
typedef struct
{
    uint8_t  tsrId;           /* 8 bits, TSR ID from TSR management system */
    uint16_t distance;        /* 15 bits, meters to TSR start from ref RFID */
    uint16_t length;          /* 15 bits, meters */
    uint8_t  tsrClass;        /* 1 bit: 0 universal, 1 classified */
    uint8_t  universalSpeed;  /* 6 bits - valid if tsrClass == 0 */
    uint8_t  classASpeed;     /* 6 bits - valid if tsrClass == 1 */
    uint8_t  classBSpeed;     /* 6 bits - valid if tsrClass == 1 */
    uint8_t  classCSpeed;     /* 6 bits - valid if tsrClass == 1 */
    uint8_t  whistle;         /* 2 bits: 00 no whistle, 01 whistle blow */
} PDI_RRI_TSREntry_t;

typedef struct
{
    uint8_t              subPktType;
    uint8_t              subPktLength;
    uint8_t              tsrStatus;    /* 2 bits: 00 no TSR applicable,01 no latest info,10 latest info,11 reserved */
    uint8_t              entryCount;   /* 5 bits, 0-31 */
    PDI_RRI_TSREntry_t   entries[PDI_RRI_MAX_TSR_ENTRIES];
} PDI_RRI_TSRProfile_t;

/* ---------------- Tagged container for one decoded sub-packet ---------------- */
typedef enum
{
    PDI_RRI_DECODED_NONE = 0,
    PDI_RRI_DECODED_MA,
    PDI_RRI_DECODED_SSP,
    PDI_RRI_DECODED_GRAD,
    PDI_RRI_DECODED_LC,
    PDI_RRI_DECODED_TSP,
    PDI_RRI_DECODED_TLI,
    PDI_RRI_DECODED_TCD,
    PDI_RRI_DECODED_TSR
} PDI_RRI_DecodedKind_t;

typedef struct
{
    PDI_RRI_DecodedKind_t kind;
    union
    {
        PDI_RRI_MovementAuthority_t   ma;
        PDI_RRI_StaticSpeedProfile_t  ssp;
        PDI_RRI_GradientProfile_t     grad;
        PDI_RRI_LCGateProfile_t       lc;
        PDI_RRI_TurnoutSpeedProfile_t tsp;
        PDI_RRI_TagLinkingInfo_t      tli;
        PDI_RRI_TrackConditionData_t  tcd;
        PDI_RRI_TSRProfile_t          tsr;
    } u;
} PDI_RRI_SubPacket_t;

/* At most one instance of each of the 8 sub-packet types can appear in a
 * single Regular Packet cycle (Annexure-C does not define repeats of the
 * same SUB_PKT_TYPE within one packet). */
#define PDI_RRI_MAX_SUBPACKETS 8

typedef struct
{
    uint8_t              count;
    PDI_RRI_SubPacket_t  subPackets[PDI_RRI_MAX_SUBPACKETS];
} PDI_RRI_Decoded_t;

/* Decodes payload[0 .. payloadLenBytes-1] (the PDI_TrainRRI_t::payload region,
 * i.e. everything between ONBOARD_KAVACH_ID and the trailing MAC code) into
 * `out`. Returns false and leaves `out` partially filled on any framing
 * error (logs the reason via UART7Send in the .c file). */
bool PDI_ParseRriPayload(const uint8_t *payload, uint32_t payloadLenBytes, PDI_RRI_Decoded_t *out);

/* Encodes `in` (the sub-packets marked in in->subPackets[0..in->count-1]) into
 * `payload`, byte-aligning each sub-packet as SUB_PKT_LENGTH requires.
 * `payloadMaxBytes` is the capacity of `payload` (e.g. PDI_RRI_MAX_PAYLOAD).
 * Returns the number of bytes actually written (0 on failure - logs the
 * reason via UART7Send). This is the mirror of PDI_ParseRriPayload(): encode
 * then decode the same buffer should reproduce the same field values. */
uint32_t PDI_BuildRriPayload(uint8_t *payload, uint32_t payloadMaxBytes, const PDI_RRI_Decoded_t *in);

#endif /* PDI_RRI_PAYLOAD_H */
