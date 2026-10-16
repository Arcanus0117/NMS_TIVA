#include "nms_store.h"

#include <stddef.h>
#include <string.h>
#include "nms_metadata.h"
#include "w25q512.h"

#define NMS_STORE_SLOT_SIZE        512U
#define NMS_STORE_HEADER_SIZE      32U
#define NMS_STORE_SLOTS_PER_SECTOR (W25Q512_SECTOR_SIZE / NMS_STORE_SLOT_SIZE)
#define NMS_STORE_MAGIC            0x4E4D5331UL
#define NMS_STORE_COMMITTED        0x434F4D4DUL
#define NMS_STORE_DELIVERED        0x444F4E45UL
#define NMS_STORE_EMPTY_WORD       0xFFFFFFFFUL
#define NMS_STORE_META_SECTORS     4U
#define NMS_STORE_META_GROUP_SLOTS (NMS_STORE_SLOTS_PER_SECTOR * \
                                    NMS_STORE_META_SECTORS)

typedef struct
{
    uint32_t magic;
    uint32_t record_id;
    uint16_t payload_length;
    uint16_t reserved;
    uint32_t payload_crc;
    uint32_t header_crc;
    uint32_t committed;
    uint32_t delivered;
    uint32_t reserved2;
} NMSStoreHeader;

static bool g_store_available;
static uint32_t g_slot_count;
static uint32_t g_next_slot;
static uint32_t g_tail_slot;
static uint32_t g_next_record_id;
static bool g_has_pending;
static uint32_t g_checkpoint_head_group;
static uint32_t g_checkpoint_tail_group;

static uint32_t NMSStore_Crc32(const uint8_t *data, uint32_t length)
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

static uint32_t NMSStore_SlotAddress(uint32_t slot)
{
    return slot * NMS_STORE_SLOT_SIZE;
}

static bool NMSStore_ReadHeader(uint32_t slot, NMSStoreHeader *header)
{
    return W25Q512_Read(NMSStore_SlotAddress(slot),
                        (uint8_t *)header, sizeof(*header));
}

static bool NMSStore_HeaderValid(const NMSStoreHeader *header)
{
    uint32_t crc;

    if((header->magic != NMS_STORE_MAGIC) ||
       (header->committed != NMS_STORE_COMMITTED) ||
       (header->payload_length == 0U) ||
       (header->payload_length > NMS_STORE_MAX_PAYLOAD))
    {
        return false;
    }
    crc = NMSStore_Crc32((const uint8_t *)header, 16U);
    return crc == header->header_crc;
}

static bool NMSStore_HeaderErased(const NMSStoreHeader *header)
{
    return (header->magic == NMS_STORE_EMPTY_WORD) &&
           (header->committed == NMS_STORE_EMPTY_WORD);
}

static bool NMSStore_SectorReclaimable(uint32_t first_slot)
{
    NMSStoreHeader header;
    uint32_t i;

    for(i = 0U; i < NMS_STORE_SLOTS_PER_SECTOR; i++)
    {
        if(!NMSStore_ReadHeader(first_slot + i, &header))
        {
            return false;
        }
        if(NMSStore_HeaderValid(&header) &&
           (header.delivered != NMS_STORE_DELIVERED))
        {
            return false;
        }
    }
    return true;
}

static void NMSStore_RequestCheckpoint(bool force)
{
    NMSMetadataState state;
    uint32_t head_group = g_next_slot / NMS_STORE_META_GROUP_SLOTS;
    uint32_t tail_group = g_tail_slot / NMS_STORE_META_GROUP_SLOTS;

    if(!force && (head_group == g_checkpoint_head_group) &&
       (tail_group == g_checkpoint_tail_group))
    {
        return;
    }

    state.next_slot = g_next_slot;
    state.tail_slot = g_tail_slot;
    state.next_record_id = g_next_record_id;
    state.has_pending = g_has_pending;
    NMSMetadata_Request(&state);
    g_checkpoint_head_group = head_group;
    g_checkpoint_tail_group = tail_group;
}

static bool NMSStore_FullScan(void)
{
    NMSStoreHeader header;
    uint32_t slot;
    uint32_t maximum_id = 0U;
    uint32_t minimum_pending_id = 0xFFFFFFFFUL;
    uint32_t maximum_slot = g_slot_count - 1U;

    g_has_pending = false;
    for(slot = 0U; slot < g_slot_count; slot++)
    {
        if(!NMSStore_ReadHeader(slot, &header))
        {
            return false;
        }
        if(NMSStore_HeaderValid(&header))
        {
            if(header.record_id >= maximum_id)
            {
                maximum_id = header.record_id;
                maximum_slot = slot;
            }
            if((header.delivered != NMS_STORE_DELIVERED) &&
               (header.record_id < minimum_pending_id))
            {
                minimum_pending_id = header.record_id;
                g_tail_slot = slot;
                g_has_pending = true;
            }
        }
    }

    g_next_slot = (maximum_slot + 1U) % g_slot_count;
    g_next_record_id = maximum_id + 1U;
    if(maximum_id == 0U)
    {
        g_next_slot = 0U;
        g_tail_slot = 0U;
        g_next_record_id = 1U;
    }
    return true;
}

static bool NMSStore_RecoverFromMetadata(const NMSMetadataState *state)
{
    NMSStoreHeader header;
    uint32_t slot;
    uint32_t previous_slot;
    uint32_t expected_id;
    uint32_t checked;
    uint32_t span;

    if((state == NULL) || (state->next_slot >= g_slot_count) ||
       (state->tail_slot >= g_slot_count) ||
       (state->next_record_id == 0U))
    {
        return false;
    }

    /* Validate that the EEPROM head belongs to the flash journal. */
    if(!((state->next_slot == 0U) && (state->next_record_id == 1U)))
    {
        previous_slot = (state->next_slot == 0U) ?
                        (g_slot_count - 1U) :
                        (state->next_slot - 1U);
        if(!NMSStore_ReadHeader(previous_slot, &header) ||
           !NMSStore_HeaderValid(&header) ||
           (header.record_id != (state->next_record_id - 1U)))
        {
            return false;
        }
    }

    g_next_slot = state->next_slot;
    g_tail_slot = state->tail_slot;
    g_next_record_id = state->next_record_id;
    g_has_pending = state->has_pending;

    /* Recover records committed after the last EEPROM checkpoint. */
    slot = g_next_slot;
    expected_id = g_next_record_id;
    for(checked = 0U; checked < g_slot_count; checked++)
    {
        if(!NMSStore_ReadHeader(slot, &header))
        {
            return false;
        }
        if(!NMSStore_HeaderValid(&header) ||
           (header.record_id != expected_id))
        {
            break;
        }
        if((header.delivered != NMS_STORE_DELIVERED) && !g_has_pending)
        {
            g_tail_slot = slot;
            g_has_pending = true;
        }
        slot = (slot + 1U) % g_slot_count;
        expected_id++;
    }
    g_next_slot = slot;
    g_next_record_id = expected_id;

    /* The saved tail may precede records delivered after the checkpoint. */
    if(g_has_pending)
    {
        span = (g_next_slot + g_slot_count - g_tail_slot) % g_slot_count;
        if(span == 0U)
        {
            /* Equal head and tail means either an entirely full ring or an
             * empty ring with a stale pending flag.  The head slot itself
             * distinguishes the two cases without scanning all 64 MiB. */
            if(!NMSStore_ReadHeader(g_tail_slot, &header))
            {
                return false;
            }
            if(NMSStore_HeaderValid(&header) &&
               (header.delivered != NMS_STORE_DELIVERED))
            {
                span = g_slot_count;
            }
            else
            {
                g_has_pending = false;
                g_tail_slot = g_next_slot;
                return true;
            }
        }
        slot = g_tail_slot;
        for(checked = 0U; checked < span; checked++)
        {
            if(!NMSStore_ReadHeader(slot, &header))
            {
                return false;
            }
            if(NMSStore_HeaderValid(&header) &&
               (header.delivered != NMS_STORE_DELIVERED))
            {
                g_tail_slot = slot;
                return true;
            }
            slot = (slot + 1U) % g_slot_count;
        }
        g_has_pending = false;
        g_tail_slot = g_next_slot;
    }
    return true;
}

bool NMSStore_Init(uint32_t system_clock_hz)
{
    NMSMetadataState metadata_state;
    bool recovered = false;

    g_store_available = false;
    g_slot_count = 0U;
    g_has_pending = false;
    if(!W25Q512_Init(system_clock_hz))
    {
        return false;
    }

    g_slot_count = W25Q512_GetCapacityBytes() / NMS_STORE_SLOT_SIZE;
    if(g_slot_count == 0U)
    {
        return false;
    }

    if(NMSMetadata_Init() && NMSMetadata_Load(&metadata_state))
    {
        recovered = NMSStore_RecoverFromMetadata(&metadata_state);
    }
    if(!recovered && !NMSStore_FullScan())
    {
        return false;
    }

    g_checkpoint_head_group = g_next_slot / NMS_STORE_META_GROUP_SLOTS;
    g_checkpoint_tail_group = g_tail_slot / NMS_STORE_META_GROUP_SLOTS;
    g_store_available = true;
    if(!recovered)
    {
        NMSStore_RequestCheckpoint(true);
    }
    return true;
}

bool NMSStore_IsAvailable(void)
{
    return g_store_available;
}

bool NMSStore_Append(const uint8_t *payload, uint16_t length,
                     NMSStoreHandle *handle)
{
    NMSStoreHeader header;
    uint8_t slot_data[NMS_STORE_SLOT_SIZE];
    uint32_t attempts;
    uint32_t slot;
    uint32_t address;
    const uint32_t committed = NMS_STORE_COMMITTED;

    if(!g_store_available || (payload == NULL) || (handle == NULL) ||
       (length == 0U) || (length > NMS_STORE_MAX_PAYLOAD))
    {
        return false;
    }

    slot = g_next_slot;
    for(attempts = 0U; attempts < g_slot_count; attempts++)
    {
        if(!NMSStore_ReadHeader(slot, &header))
        {
            return false;
        }
        if(NMSStore_HeaderErased(&header))
        {
            break;
        }
        if((slot % NMS_STORE_SLOTS_PER_SECTOR) == 0U)
        {
            if(!NMSStore_SectorReclaimable(slot) ||
               !W25Q512_EraseSector(NMSStore_SlotAddress(slot)))
            {
                return false;
            }
            break;
        }
        slot = (slot + 1U) % g_slot_count;
    }
    if(attempts == g_slot_count)
    {
        return false;
    }

    memset(slot_data, 0xFF, sizeof(slot_data));
    header.magic = NMS_STORE_MAGIC;
    header.record_id = g_next_record_id;
    header.payload_length = length;
    header.reserved = 0xFFFFU;
    header.payload_crc = NMSStore_Crc32(payload, length);
    header.header_crc = NMSStore_Crc32((const uint8_t *)&header, 16U);
    header.committed = NMS_STORE_EMPTY_WORD;
    header.delivered = NMS_STORE_EMPTY_WORD;
    header.reserved2 = NMS_STORE_EMPTY_WORD;
    memcpy(slot_data, &header, sizeof(header));
    memcpy(&slot_data[NMS_STORE_HEADER_SIZE], payload, length);

    address = NMSStore_SlotAddress(slot);
    if(!W25Q512_Program(address, slot_data, sizeof(slot_data)) ||
       !W25Q512_Program(address + 20U,
                        (const uint8_t *)&committed,
                        sizeof(uint32_t)))
    {
        return false;
    }

    *handle = slot;
    if(!g_has_pending)
    {
        g_tail_slot = slot;
        g_has_pending = true;
    }
    g_next_slot = (slot + 1U) % g_slot_count;
    g_next_record_id++;
    NMSStore_RequestCheckpoint(false);
    return true;
}

bool NMSStore_Read(NMSStoreHandle handle, uint8_t *payload,
                   uint16_t capacity, uint16_t *length)
{
    NMSStoreHeader header;

    if(!g_store_available || (handle >= g_slot_count) ||
       (payload == NULL) || (length == NULL) ||
       !NMSStore_ReadHeader(handle, &header) ||
       !NMSStore_HeaderValid(&header) ||
       (header.delivered == NMS_STORE_DELIVERED) ||
       (header.payload_length > capacity) ||
       !W25Q512_Read(NMSStore_SlotAddress(handle) + NMS_STORE_HEADER_SIZE,
                     payload, header.payload_length) ||
       (NMSStore_Crc32(payload, header.payload_length) != header.payload_crc))
    {
        return false;
    }
    *length = header.payload_length;
    return true;
}

bool NMSStore_GetOldest(NMSStoreHandle *handle)
{
    NMSStoreHeader header;
    uint32_t checked;
    uint32_t slot;

    if(!g_store_available || !g_has_pending || (handle == NULL))
    {
        return false;
    }

    slot = g_tail_slot;
    for(checked = 0U; checked < g_slot_count; checked++)
    {
        if(!NMSStore_ReadHeader(slot, &header))
        {
            return false;
        }
        if(NMSStore_HeaderValid(&header) &&
           (header.delivered != NMS_STORE_DELIVERED))
        {
            g_tail_slot = slot;
            NMSStore_RequestCheckpoint(false);
            *handle = slot;
            return true;
        }
        if(slot == g_next_slot)
        {
            break;
        }
        slot = (slot + 1U) % g_slot_count;
    }
    g_has_pending = false;
    return false;
}

bool NMSStore_MarkDelivered(NMSStoreHandle handle)
{
    const uint32_t delivered = NMS_STORE_DELIVERED;

    if(!g_store_available || (handle >= g_slot_count) ||
       !W25Q512_Program(NMSStore_SlotAddress(handle) + 24U,
                        (const uint8_t *)&delivered, sizeof(delivered)))
    {
        return false;
    }
    if(handle == g_tail_slot)
    {
        g_tail_slot = (g_tail_slot + 1U) % g_slot_count;
        NMSStore_RequestCheckpoint(false);
    }
    return true;
}

void NMSStore_Service(void)
{
    NMSMetadata_Service();
}
