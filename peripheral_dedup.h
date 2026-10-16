#ifndef PERIPHERAL_DEDUP_H_
#define PERIPHERAL_DEDUP_H_

#include <stdbool.h>
#include <stdint.h>

/*
 * Common de-duplication for peripheral Tivas receiving redundant CPU data.
 *
 * The logical_key identifies one ordered transaction stream, not the
 * physical CPU, CAN identifier, or CAN bus.  Consequently copies received
 * from four CPUs over two buses compare as the same logical message.  Use a
 * separate key only when that stream has its own transaction-ID counter.
 *
 * Call Classify() after a complete message has been reassembled.  Call
 * Commit() only after that message has actually been accepted (for example,
 * after an Ethernet enqueue or nonvolatile-store commit).  Physical copies
 * may still be acknowledged even when Classify() reports DUPLICATE.
 *
 * The four-bit transaction_id is assigned by the CPU when a logical message
 * is queued and remains unchanged across fragments and retries.  Classify()
 * therefore requires no time window: the next modulo-16 ID is new, the last
 * accepted ID is a duplicate when its payload is identical, and any other ID
 * is stale/out of order.  Reusing the last ID with different content is a
 * protocol conflict.
 *
 * To reuse this module in another peripheral project, only the caller-side
 * entry count, maximum payload length, and logical keys normally need to
 * change.  The module performs no allocation and has no
 * dependency on a CAN driver, RTOS, or TivaWare.
 */

typedef enum
{
    PERIPHERAL_DEDUP_INVALID = 0,
    PERIPHERAL_DEDUP_NEW,
    PERIPHERAL_DEDUP_DUPLICATE,
    PERIPHERAL_DEDUP_STALE,
    PERIPHERAL_DEDUP_CONFLICT
} PeripheralDedupResult;

typedef struct
{
    uint32_t logical_key;
    uint16_t payload_length;
    uint8_t transaction_id;
    uint8_t valid;
} PeripheralDedupEntry;

typedef struct
{
    PeripheralDedupEntry *entries;
    uint8_t *payload_storage;
    uint16_t entry_count;
    uint16_t max_payload_length;
    uint16_t next_entry;

    /* Optional live diagnostics. */
    volatile uint32_t committed_count;
    volatile uint32_t duplicate_count;
    volatile uint32_t stale_count;
    volatile uint32_t conflict_count;
    volatile uint32_t invalid_count;
} PeripheralDedupContext;

bool PeripheralDedup_Init(PeripheralDedupContext *context,
                          PeripheralDedupEntry *entries,
                          uint16_t entry_count,
                          uint8_t *payload_storage,
                          uint16_t max_payload_length);

void PeripheralDedup_Reset(PeripheralDedupContext *context);

PeripheralDedupResult PeripheralDedup_Classify(
    PeripheralDedupContext *context,
    uint32_t logical_key,
    uint8_t transaction_id,
    const uint8_t *payload,
    uint16_t payload_length);

bool PeripheralDedup_Commit(PeripheralDedupContext *context,
                            uint32_t logical_key,
                            uint8_t transaction_id,
                            const uint8_t *payload,
                            uint16_t payload_length);

#endif
