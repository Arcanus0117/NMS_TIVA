#include "nms_metadata.h"

#include <stddef.h>
#include <string.h>
#include "driverlib/eeprom.h"
#include "driverlib/sysctl.h"

/* The NMS Tiva owns the complete 6 KiB internal EEPROM.  One 64-byte
 * checkpoint is placed in each hardware block before the journal wraps. */
#define NMS_META_MAGIC          0x4E4D4D31UL
#define NMS_META_VERSION        1U
#define NMS_META_VALID          0x56414C44UL
#define NMS_META_INVALID        0x00000000UL
#define NMS_META_BLOCK_BYTES    64U
#define NMS_META_WORD_COUNT     16U
#define NMS_META_BODY_WORDS     8U
#define NMS_META_MAX_BLOCKS     96U
#define NMS_META_FLAG_PENDING   0x00000001UL
#define NMS_META_ERROR_MASK     (EEPROM_RC_WRBUSY | EEPROM_RC_NOPERM | \
                                 EEPROM_RC_WKCOPY | EEPROM_RC_WKERASE)

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t generation;
    uint32_t next_slot;
    uint32_t tail_slot;
    uint32_t next_record_id;
    uint32_t flags;
    uint32_t crc;
    uint32_t reserved[7];
    uint32_t valid;
} NMSMetadataRecord;

typedef enum
{
    NMS_META_IDLE = 0,
    NMS_META_INVALIDATE,
    NMS_META_BODY,
    NMS_META_COMMIT
} NMSMetadataPhase;

static bool g_meta_available;
static bool g_meta_loaded;
static bool g_meta_dirty;
static bool g_meta_waiting;
static uint32_t g_meta_block_count;
static uint32_t g_meta_current_block;
static uint32_t g_meta_generation;
static uint32_t g_meta_word_index;
static NMSMetadataPhase g_meta_phase;
static NMSMetadataState g_meta_requested_state;
static NMSMetadataRecord g_meta_write_record;

static uint32_t NMSMetadata_Crc32(const uint8_t *data, uint32_t length)
{
    uint32_t crc = 0xFFFFFFFFUL;
    uint32_t i;
    uint8_t bit;

    for(i = 0U; i < length; i++)
    {
        crc ^= ((uint32_t)data[i] << 24U);
        for(bit = 0U; bit < 8U; bit++)
        {
            crc = ((crc & 0x80000000UL) != 0U) ?
                  ((crc << 1U) ^ 0x04C11DB7UL) : (crc << 1U);
        }
    }
    return crc;
}

static bool NMSMetadata_RecordValid(const NMSMetadataRecord *record)
{
    return (record->magic == NMS_META_MAGIC) &&
           (record->version == NMS_META_VERSION) &&
           (record->valid == NMS_META_VALID) &&
           (record->crc == NMSMetadata_Crc32((const uint8_t *)record, 28U));
}

static bool NMSMetadata_GenerationNewer(uint32_t candidate, uint32_t current)
{
    return ((int32_t)(candidate - current)) > 0;
}

static void NMSMetadata_PrepareWrite(void)
{
    memset(&g_meta_write_record, 0xFF, sizeof(g_meta_write_record));
    g_meta_write_record.magic = NMS_META_MAGIC;
    g_meta_write_record.version = NMS_META_VERSION;
    g_meta_write_record.generation = g_meta_generation + 1U;
    g_meta_write_record.next_slot = g_meta_requested_state.next_slot;
    g_meta_write_record.tail_slot = g_meta_requested_state.tail_slot;
    g_meta_write_record.next_record_id = g_meta_requested_state.next_record_id;
    g_meta_write_record.flags = g_meta_requested_state.has_pending ?
                                NMS_META_FLAG_PENDING : 0U;
    g_meta_write_record.crc =
        NMSMetadata_Crc32((const uint8_t *)&g_meta_write_record, 28U);
    g_meta_write_record.valid = NMS_META_VALID;

    g_meta_phase = NMS_META_INVALIDATE;
    g_meta_word_index = 0U;
    g_meta_waiting = false;
    g_meta_dirty = false;
}

bool NMSMetadata_Init(void)
{
    NMSMetadataRecord record;
    uint32_t block;

    g_meta_available = false;
    g_meta_loaded = false;
    g_meta_dirty = false;
    g_meta_waiting = false;
    g_meta_phase = NMS_META_IDLE;
    g_meta_generation = 0U;
    g_meta_current_block = NMS_META_MAX_BLOCKS - 1U;

    SysCtlPeripheralEnable(SYSCTL_PERIPH_EEPROM0);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_EEPROM0))
    {
    }
    if(EEPROMInit() != EEPROM_INIT_OK)
    {
        return false;
    }

    g_meta_block_count = EEPROMBlockCountGet();
    if(g_meta_block_count > NMS_META_MAX_BLOCKS)
    {
        g_meta_block_count = NMS_META_MAX_BLOCKS;
    }
    if((g_meta_block_count == 0U) ||
       (EEPROMSizeGet() < (g_meta_block_count * NMS_META_BLOCK_BYTES)) ||
       (sizeof(NMSMetadataRecord) != NMS_META_BLOCK_BYTES))
    {
        return false;
    }

    for(block = 0U; block < g_meta_block_count; block++)
    {
        EEPROMRead((uint32_t *)&record, block * NMS_META_BLOCK_BYTES,
                   sizeof(record));
        if(NMSMetadata_RecordValid(&record) &&
           (!g_meta_loaded ||
            NMSMetadata_GenerationNewer(record.generation,
                                        g_meta_generation)))
        {
            g_meta_loaded = true;
            g_meta_generation = record.generation;
            g_meta_current_block = block;
            g_meta_requested_state.next_slot = record.next_slot;
            g_meta_requested_state.tail_slot = record.tail_slot;
            g_meta_requested_state.next_record_id = record.next_record_id;
            g_meta_requested_state.has_pending =
                (record.flags & NMS_META_FLAG_PENDING) != 0U;
        }
    }

    g_meta_available = true;
    return true;
}

bool NMSMetadata_Load(NMSMetadataState *state)
{
    if(!g_meta_available || !g_meta_loaded || (state == NULL))
    {
        return false;
    }
    *state = g_meta_requested_state;
    return true;
}

void NMSMetadata_Request(const NMSMetadataState *state)
{
    if(!g_meta_available || (state == NULL))
    {
        return;
    }

    g_meta_requested_state = *state;
    g_meta_dirty = true;
    if(g_meta_phase == NMS_META_IDLE)
    {
        NMSMetadata_PrepareWrite();
    }
}

void NMSMetadata_Service(void)
{
    uint32_t status;
    uint32_t address;
    uint32_t data;
    const uint32_t *words = (const uint32_t *)&g_meta_write_record;

    if(!g_meta_available || (g_meta_phase == NMS_META_IDLE))
    {
        return;
    }

    if(g_meta_waiting)
    {
        status = EEPROMStatusGet();
        if((status & EEPROM_RC_WORKING) != 0U)
        {
            return;
        }
        if((status & NMS_META_ERROR_MASK) != 0U)
        {
            g_meta_available = false;
            g_meta_phase = NMS_META_IDLE;
            return;
        }

        g_meta_waiting = false;
        if(g_meta_phase == NMS_META_INVALIDATE)
        {
            g_meta_phase = NMS_META_BODY;
            g_meta_word_index = 0U;
        }
        else if(g_meta_phase == NMS_META_BODY)
        {
            g_meta_word_index++;
            if(g_meta_word_index >= NMS_META_BODY_WORDS)
            {
                g_meta_phase = NMS_META_COMMIT;
            }
        }
        else
        {
            g_meta_generation = g_meta_write_record.generation;
            g_meta_loaded = true;
            if(g_meta_dirty)
            {
                NMSMetadata_PrepareWrite();
            }
            else
            {
                g_meta_phase = NMS_META_IDLE;
            }
            return;
        }
    }

    if(g_meta_phase == NMS_META_INVALIDATE)
    {
        g_meta_current_block =
            (g_meta_current_block + 1U) % g_meta_block_count;
        address = (g_meta_current_block * NMS_META_BLOCK_BYTES) + 60U;
        data = NMS_META_INVALID;
    }
    else if(g_meta_phase == NMS_META_BODY)
    {
        address = (g_meta_current_block * NMS_META_BLOCK_BYTES) +
                  (g_meta_word_index * sizeof(uint32_t));
        data = words[g_meta_word_index];
    }
    else
    {
        address = (g_meta_current_block * NMS_META_BLOCK_BYTES) + 60U;
        data = NMS_META_VALID;
    }

    status = EEPROMProgramNonBlocking(data, address);
    if((status & NMS_META_ERROR_MASK) != 0U)
    {
        g_meta_available = false;
        g_meta_phase = NMS_META_IDLE;
        return;
    }
    g_meta_waiting = true;
}

bool NMSMetadata_IsAvailable(void)
{
    return g_meta_available;
}
