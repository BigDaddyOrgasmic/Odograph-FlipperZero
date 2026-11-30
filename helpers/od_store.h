/**
 * Odograph - the sensor table, with the lock and the SD card around it.
 *
 * Written from the radio worker thread, read from the GUI thread, so every
 * entry point here takes the lock. The table itself is od_store_core.h.
 */
#pragma once

#include "od_store_core.h"

#include <furi.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct OdStore OdStore;

OdStore* od_store_alloc(void);
void od_store_free(OdStore* store);

/** Forget every sighting. The garage on the SD card is untouched. */
void od_store_clear(OdStore* store);

/**
 * Fold one decoded packet in.
 *
 * @param min_hits how many decodes a serial needs before it counts as real;
 *                 the return value reports the crossing exactly once
 */
OdStoreResult od_store_add(
    OdStore* store,
    const OdTpmsReading* reading,
    int8_t rssi,
    uint32_t frequency,
    uint8_t min_hits);

/** Serials seen at all, confirmed or not. */
uint8_t od_store_count(OdStore* store);

/** Visit every serial that has met the confirmation threshold, in table order.
 * The callback runs under the table lock and must not call back into the store. */
void od_store_each_confirmed(
    OdStore* store,
    uint8_t min_hits,
    OdStoreVisitor visit,
    void* context);

/** Total packets that passed an integrity check this session. */
uint32_t od_store_packets(OdStore* store);

/** Copy out one confirmed sensor by its position in the confirmed list. */
bool od_store_get_confirmed(OdStore* store, uint8_t index, uint8_t min_hits, OdSensor* out);

/** Copy out one sensor by its raw table index. */
bool od_store_get(OdStore* store, uint8_t index, OdSensor* out);

/* ------------------------------------------------------------- garage ---
 * Sensors you have chosen to remember. Saved to the SD card, matched on every
 * later run - which is how Odograph can tell you, days later, that your car
 * just announced itself again.
 */

/** Load the garage from the SD card. Call once at start-up. */
void od_store_garage_load(OdStore* store);

/** How many vehicles are remembered. */
uint8_t od_store_garage_count(OdStore* store);

bool od_store_garage_get(OdStore* store, uint8_t index, OdGarageEntry* out);

/** Remember this serial, or forget it if it is already remembered.
 * @return true if the sensor is remembered afterwards */
bool od_store_garage_toggle(OdStore* store, uint32_t id, OdProto proto, const char* label);

/** Forget every remembered vehicle, on the card too. */
void od_store_garage_clear(OdStore* store);

#ifdef __cplusplus
}
#endif
