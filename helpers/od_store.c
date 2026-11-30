#include "od_store.h"

#include <furi_hal_rtc.h>
#include <datetime/datetime.h>
#include <storage/storage.h>
#include <flipper_format/flipper_format.h>

#include <string.h>

#define TAG "Odograph"

#define OD_GARAGE_PATH    APP_DATA_PATH("garage.txt")
#define OD_GARAGE_HEADER  "Odograph garage"
#define OD_GARAGE_VERSION 1

/*
 * The lock, the SD card and the clock live here; the table arithmetic lives in
 * od_store_core.c so it can be tested on the host. Every entry point takes the
 * lock, calls the core, and drops it again.
 */
struct OdStore {
    FuriMutex* mutex;
    OdStoreCore core;
};

static uint32_t now_timestamp(void) {
    DateTime dt;
    furi_hal_rtc_get_datetime(&dt);
    return datetime_datetime_to_timestamp(&dt);
}

OdStore* od_store_alloc(void) {
    OdStore* store = malloc(sizeof(OdStore));
    memset(store, 0, sizeof(OdStore));
    od_store_core_init(&store->core);
    store->mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    return store;
}

void od_store_free(OdStore* store) {
    furi_assert(store);
    furi_mutex_free(store->mutex);
    free(store);
}

void od_store_clear(OdStore* store) {
    furi_mutex_acquire(store->mutex, FuriWaitForever);
    od_store_core_clear(&store->core);
    furi_mutex_release(store->mutex);
}

OdStoreResult od_store_add(
    OdStore* store,
    const OdTpmsReading* reading,
    int8_t rssi,
    uint32_t frequency,
    uint8_t min_hits) {
    furi_assert(store);
    furi_assert(reading);

    furi_mutex_acquire(store->mutex, FuriWaitForever);
    OdStoreResult result = od_store_core_add(
        &store->core, reading, rssi, frequency, furi_get_tick(), now_timestamp(), min_hits);
    furi_mutex_release(store->mutex);
    return result;
}

uint8_t od_store_count(OdStore* store) {
    furi_mutex_acquire(store->mutex, FuriWaitForever);
    uint8_t n = store->core.count;
    furi_mutex_release(store->mutex);
    return n;
}

uint32_t od_store_packets(OdStore* store) {
    furi_mutex_acquire(store->mutex, FuriWaitForever);
    uint32_t n = store->core.packets;
    furi_mutex_release(store->mutex);
    return n;
}

void od_store_each_confirmed(
    OdStore* store,
    uint8_t min_hits,
    OdStoreVisitor visit,
    void* context) {
    furi_mutex_acquire(store->mutex, FuriWaitForever);
    od_store_core_each_confirmed(&store->core, min_hits, visit, context);
    furi_mutex_release(store->mutex);
}

bool od_store_get_confirmed(OdStore* store, uint8_t index, uint8_t min_hits, OdSensor* out) {
    furi_mutex_acquire(store->mutex, FuriWaitForever);
    bool ok = od_store_core_get_confirmed(&store->core, index, min_hits, out);
    furi_mutex_release(store->mutex);
    return ok;
}

bool od_store_get(OdStore* store, uint8_t index, OdSensor* out) {
    furi_mutex_acquire(store->mutex, FuriWaitForever);
    bool ok = od_store_core_get(&store->core, index, out);
    furi_mutex_release(store->mutex);
    return ok;
}

/* ------------------------------------------------------------- garage --- */

/*
 * The write happens with the lock released: on a slow or busy card a save can
 * take tens of milliseconds, and holding the table lock across it stalls the
 * radio thread, whose edge buffer is only ~26 ms deep. The caller hands over a
 * private copy instead.
 */
static void garage_write(const OdGarageEntry* garage, uint8_t count) {
    Storage* storage = furi_record_open(RECORD_STORAGE);
    FlipperFormat* ff = flipper_format_file_alloc(storage);

    do {
        if(!flipper_format_file_open_always(ff, OD_GARAGE_PATH)) break;
        if(!flipper_format_write_header_cstr(ff, OD_GARAGE_HEADER, OD_GARAGE_VERSION)) break;
        flipper_format_write_comment_cstr(
            ff, "Tyre sensor serials Odograph should recognise on sight.");

        uint32_t n = count;
        if(!flipper_format_write_uint32(ff, "Count", &n, 1)) break;

        for(uint8_t i = 0; i < count; i++) {
            char key[16];
            uint32_t v[4] = {
                garage[i].id,
                (uint32_t)garage[i].proto,
                garage[i].first_seen,
                garage[i].last_seen,
            };
            snprintf(key, sizeof(key), "S%u", i);
            if(!flipper_format_write_uint32(ff, key, v, 4)) break;

            snprintf(key, sizeof(key), "L%u", i);
            flipper_format_write_string_cstr(ff, key, garage[i].label);
        }
    } while(false);

    flipper_format_file_close(ff);
    flipper_format_free(ff);
    furi_record_close(RECORD_STORAGE);
}

void od_store_garage_load(OdStore* store) {
    furi_assert(store);
    furi_mutex_acquire(store->mutex, FuriWaitForever);
    store->core.garage_count = 0;

    Storage* storage = furi_record_open(RECORD_STORAGE);
    FlipperFormat* ff = flipper_format_file_alloc(storage);

    do {
        if(!flipper_format_file_open_existing(ff, OD_GARAGE_PATH)) break;

        FuriString* header = furi_string_alloc();
        uint32_t version = 0;
        bool header_ok = flipper_format_read_header(ff, header, &version) &&
                         furi_string_equal(header, OD_GARAGE_HEADER);
        furi_string_free(header);
        if(!header_ok) break;

        uint32_t count = 0;
        flipper_format_rewind(ff);
        if(!flipper_format_read_uint32(ff, "Count", &count, 1)) break;
        if(count > OD_GARAGE_MAX) count = OD_GARAGE_MAX;

        FuriString* label = furi_string_alloc();
        for(uint32_t i = 0; i < count; i++) {
            char key[16];
            uint32_t v[4] = {0};

            snprintf(key, sizeof(key), "S%lu", (unsigned long)i);
            flipper_format_rewind(ff);
            if(!flipper_format_read_uint32(ff, key, v, 4)) continue;

            OdGarageEntry e;
            memset(&e, 0, sizeof(e));
            e.id = v[0];
            e.proto = (v[1] < OdProtoCount) ? (OdProto)v[1] : OdProtoUnknown;
            e.first_seen = v[2];
            e.last_seen = v[3];

            snprintf(key, sizeof(key), "L%lu", (unsigned long)i);
            flipper_format_rewind(ff);
            if(flipper_format_read_string(ff, key, label)) {
                strncpy(e.label, furi_string_get_cstr(label), sizeof(e.label) - 1);
            }
            od_store_core_garage_add(&store->core, &e);
        }
        furi_string_free(label);
    } while(false);

    flipper_format_file_close(ff);
    flipper_format_free(ff);
    furi_record_close(RECORD_STORAGE);
    furi_mutex_release(store->mutex);
}

uint8_t od_store_garage_count(OdStore* store) {
    furi_mutex_acquire(store->mutex, FuriWaitForever);
    uint8_t n = store->core.garage_count;
    furi_mutex_release(store->mutex);
    return n;
}

bool od_store_garage_get(OdStore* store, uint8_t index, OdGarageEntry* out) {
    furi_mutex_acquire(store->mutex, FuriWaitForever);
    bool ok = false;
    if(index < store->core.garage_count) {
        *out = store->core.garage[index];
        ok = true;
    }
    furi_mutex_release(store->mutex);
    return ok;
}

bool od_store_garage_toggle(OdStore* store, uint32_t id, OdProto proto, const char* label) {
    OdGarageEntry snapshot[OD_GARAGE_MAX];

    furi_mutex_acquire(store->mutex, FuriWaitForever);
    bool remembered =
        od_store_core_garage_toggle(&store->core, id, proto, label, now_timestamp());
    uint8_t count = store->core.garage_count;
    memcpy(snapshot, store->core.garage, sizeof(snapshot));
    furi_mutex_release(store->mutex);

    garage_write(snapshot, count);
    return remembered;
}

void od_store_garage_clear(OdStore* store) {
    OdGarageEntry snapshot[OD_GARAGE_MAX];

    furi_mutex_acquire(store->mutex, FuriWaitForever);
    od_store_core_garage_clear(&store->core);
    memcpy(snapshot, store->core.garage, sizeof(snapshot));
    furi_mutex_release(store->mutex);

    garage_write(snapshot, 0);
}
