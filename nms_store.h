#ifndef NMS_STORE_H_
#define NMS_STORE_H_

#include <stdbool.h>
#include <stdint.h>

#define NMS_STORE_MAX_PAYLOAD  384U
#define NMS_STORE_INVALID_HANDLE 0xFFFFFFFFUL

typedef uint32_t NMSStoreHandle;

bool NMSStore_Init(uint32_t system_clock_hz);
bool NMSStore_Append(const uint8_t *payload, uint16_t length,
                     NMSStoreHandle *handle);
bool NMSStore_Read(NMSStoreHandle handle, uint8_t *payload,
                   uint16_t capacity, uint16_t *length);
bool NMSStore_GetOldest(NMSStoreHandle *handle);
bool NMSStore_MarkDelivered(NMSStoreHandle handle);
bool NMSStore_IsAvailable(void);
void NMSStore_Service(void);

#endif
