#ifndef NMS_METADATA_H_
#define NMS_METADATA_H_

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint32_t next_slot;
    uint32_t tail_slot;
    uint32_t next_record_id;
    bool has_pending;
} NMSMetadataState;

bool NMSMetadata_Init(void);
bool NMSMetadata_Load(NMSMetadataState *state);
void NMSMetadata_Request(const NMSMetadataState *state);
void NMSMetadata_Service(void);
bool NMSMetadata_IsAvailable(void);

#endif
