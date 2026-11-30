/**
 * Odograph - the sensor table.
 *
 * Every decoded packet lands here and is folded into a per-serial record. The
 * table is what makes the point: a tyre sensor is not an event, it is an
 * identity that keeps coming back, and this is where "keeps coming back" is
 * actually measured.
 *
 * No Flipper headers: the caller passes the tick and the wall clock in, so the
 * whole table runs on the host under test. od_store.c owns the lock, the SD
 * card and the clock; this file is only the arithmetic.
 */
#pragma once

#include "od_tpms.h"

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Distinct serials we track in one session. Four wheels a car, so this is
 * six vehicles' worth - more than a car park's worth of drive-bys. */
#define OD_MAX_SENSORS 24

/** Vehicles saved to the SD card and recognised across reboots. */
#define OD_GARAGE_MAX 8

/**
 * A silence longer than this makes the next sighting a separate visit. Coming
 * back after a real gap is the difference between "I heard a car" and "I can
 * follow this car", so it gets counted on its own.
 */
#define OD_RETURN_GAP_MS (3u * 60u * 1000u)

/** Sightings kept per sensor for the timeline strip. */
#define OD_TRACK_POINTS 32

typedef struct {
    uint32_t id;
    OdProto proto;
    uint8_t id_bits;

    int16_t pressure_dkpa;
    bool pressure_valid;
    int16_t temp_c;
    bool temp_valid;
    bool moving;
    bool moving_valid;

    uint16_t hits; /* packets that passed an integrity check   */
    uint8_t returns; /* separate visits after OD_RETURN_GAP_MS   */
    uint32_t first_tick; /* first heard this session                 */
    uint32_t last_tick;

    int8_t rssi; /* most recent                              */
    int8_t rssi_best;
    uint32_t frequency;

    bool known; /* saved in the garage                      */
    uint32_t known_since; /* unix timestamp of the first ever sighting */

    /* one sample per sighting, most recent last, for the timeline */
    uint8_t track[OD_TRACK_POINTS];
    uint8_t track_count;

    uint8_t raw[10];
    uint8_t raw_len;
} OdSensor;

typedef struct {
    uint32_t id;
    OdProto proto;
    uint32_t first_seen; /* unix timestamp */
    uint32_t last_seen;
    char label[14];
} OdGarageEntry;

typedef enum {
    OdStoreIgnored = 0, /* table full                                    */
    OdStoreUpdated, /* known serial, folded in                       */
    OdStoreConfirmed, /* just crossed the confirmation threshold       */
} OdStoreResult;

/** The table itself. No lock, no allocation, no Flipper calls. */
typedef struct {
    OdSensor sensors[OD_MAX_SENSORS];
    uint8_t count;
    uint32_t packets;

    OdGarageEntry garage[OD_GARAGE_MAX];
    uint8_t garage_count;
} OdStoreCore;

/** Zero the table. The garage is part of it and is cleared too. */
void od_store_core_init(OdStoreCore* core);

/** Forget every sighting. The garage entries survive. */
void od_store_core_clear(OdStoreCore* core);

/** Index of a remembered serial, or -1. */
int16_t od_store_core_garage_find(const OdStoreCore* core, uint32_t id, OdProto proto);

/**
 * Fold one decoded packet in.
 *
 * @param tick      monotonic tick the packet arrived on
 * @param now_unix  wall clock, stamped on a garage match
 * @param min_hits  how many decodes a serial needs before it counts as real;
 *                  the return value reports the crossing exactly once
 */
OdStoreResult od_store_core_add(
    OdStoreCore* core,
    const OdTpmsReading* reading,
    int8_t rssi,
    uint32_t frequency,
    uint32_t tick,
    uint32_t now_unix,
    uint8_t min_hits);

/** How many serials have met the confirmation threshold. */
uint8_t od_store_core_confirmed_count(const OdStoreCore* core, uint8_t min_hits);

/** Copy out one confirmed sensor by its position in the confirmed list. */
bool od_store_core_get_confirmed(
    const OdStoreCore* core,
    uint8_t index,
    uint8_t min_hits,
    OdSensor* out);

/** Copy out one sensor by its raw table index. */
bool od_store_core_get(const OdStoreCore* core, uint8_t index, OdSensor* out);

/** Called once per confirmed row. Must not touch the table itself. */
typedef void (*OdStoreVisitor)(const OdSensor* sensor, void* context);

/**
 * Visit every confirmed row, in table order.
 *
 * The GUI republishes the table several times a second. Reading it one
 * get_confirmed() call at a time made that O(n^2) locks and copies, and a
 * snapshot into a local array costs 2.2 KB of a 4 KB stack; a visitor is one
 * walk of the table and no copy at all.
 */
void od_store_core_each_confirmed(
    const OdStoreCore* core,
    uint8_t min_hits,
    OdStoreVisitor visit,
    void* context);

/** Append a garage entry. @return false when the garage is full. */
bool od_store_core_garage_add(OdStoreCore* core, const OdGarageEntry* entry);

/** Remember this serial, or forget it if it is already remembered.
 * @return true if the sensor is remembered afterwards */
bool od_store_core_garage_toggle(
    OdStoreCore* core,
    uint32_t id,
    OdProto proto,
    const char* label,
    uint32_t now_unix);

/** Forget every remembered vehicle and unmark the live rows. */
void od_store_core_garage_clear(OdStoreCore* core);

#ifdef __cplusplus
}
#endif
