#include "peripheral_dedup.h"

#include <stddef.h>
#include <string.h>

static bool PeripheralDedup_ContextValid(
    const PeripheralDedupContext *context)
{
    return (context != NULL) &&
           (context->entries != NULL) &&
           (context->payload_storage != NULL) &&
           (context->entry_count != 0U) &&
           (context->max_payload_length != 0U);
}

static uint8_t *PeripheralDedup_PayloadAt(
    const PeripheralDedupContext *context, uint16_t entry_index)
{
    return &context->payload_storage[
        (uint32_t)entry_index * context->max_payload_length];
}

bool PeripheralDedup_Init(PeripheralDedupContext *context,
                          PeripheralDedupEntry *entries,
                          uint16_t entry_count,
                          uint8_t *payload_storage,
                          uint16_t max_payload_length)
{
    if((context == NULL) || (entries == NULL) ||
       (payload_storage == NULL) || (entry_count == 0U) ||
       (max_payload_length == 0U))
    {
        return false;
    }

    context->entries = entries;
    context->payload_storage = payload_storage;
    context->entry_count = entry_count;
    context->max_payload_length = max_payload_length;
    PeripheralDedup_Reset(context);
    return true;
}

void PeripheralDedup_Reset(PeripheralDedupContext *context)
{
    uint16_t index;

    if(!PeripheralDedup_ContextValid(context))
    {
        return;
    }

    for(index = 0U; index < context->entry_count; index++)
    {
        context->entries[index].valid = 0U;
        context->entries[index].logical_key = 0U;
        context->entries[index].payload_length = 0U;
        context->entries[index].transaction_id = 0U;
    }

    context->next_entry = 0U;
    context->committed_count = 0U;
    context->duplicate_count = 0U;
    context->stale_count = 0U;
    context->conflict_count = 0U;
    context->invalid_count = 0U;
}

PeripheralDedupResult PeripheralDedup_Classify(
    PeripheralDedupContext *context,
    uint32_t logical_key,
    uint8_t transaction_id,
    const uint8_t *payload,
    uint16_t payload_length)
{
    uint16_t index;

    if(!PeripheralDedup_ContextValid(context) || (payload == NULL) ||
       (payload_length == 0U) ||
       (payload_length > context->max_payload_length))
    {
        if(context != NULL)
        {
            context->invalid_count++;
        }
        return PERIPHERAL_DEDUP_INVALID;
    }

    for(index = 0U; index < context->entry_count; index++)
    {
        const PeripheralDedupEntry *entry = &context->entries[index];

        if((entry->valid == 0U) ||
           (entry->logical_key != logical_key))
        {
            continue;
        }

        transaction_id &= 0x0FU;
        if(transaction_id == entry->transaction_id)
        {
            if((entry->payload_length == payload_length) &&
               (memcmp(PeripheralDedup_PayloadAt(context, index), payload,
                       payload_length) == 0))
            {
                context->duplicate_count++;
                return PERIPHERAL_DEDUP_DUPLICATE;
            }

            context->conflict_count++;
            return PERIPHERAL_DEDUP_CONFLICT;
        }

        if(transaction_id == ((entry->transaction_id + 1U) & 0x0FU))
        {
            return PERIPHERAL_DEDUP_NEW;
        }

        context->stale_count++;
        return PERIPHERAL_DEDUP_STALE;
    }

    return PERIPHERAL_DEDUP_NEW;
}

bool PeripheralDedup_Commit(PeripheralDedupContext *context,
                            uint32_t logical_key,
                            uint8_t transaction_id,
                            const uint8_t *payload,
                            uint16_t payload_length)
{
    PeripheralDedupEntry *entry;
    uint16_t entry_index;

    if(!PeripheralDedup_ContextValid(context) || (payload == NULL) ||
       (payload_length == 0U) ||
       (payload_length > context->max_payload_length))
    {
        if(context != NULL)
        {
            context->invalid_count++;
        }
        return false;
    }

    entry_index = context->next_entry;
    for(entry_index = 0U; entry_index < context->entry_count; entry_index++)
    {
        if((context->entries[entry_index].valid != 0U) &&
           (context->entries[entry_index].logical_key == logical_key))
        {
            break;
        }
    }
    if(entry_index >= context->entry_count)
    {
        entry_index = context->next_entry;
        context->next_entry++;
        if(context->next_entry >= context->entry_count)
        {
            context->next_entry = 0U;
        }
    }
    entry = &context->entries[entry_index];

    /* Publish valid last so a reader never compares a partially copied
     * payload.  Projects that call from multiple preemptive contexts must
     * still serialize Commit() calls. */
    entry->valid = 0U;
    memcpy(PeripheralDedup_PayloadAt(context, entry_index), payload,
           payload_length);
    entry->logical_key = logical_key;
    entry->payload_length = payload_length;
    entry->transaction_id = transaction_id & 0x0FU;
    entry->valid = 1U;

    context->committed_count++;
    return true;
}
