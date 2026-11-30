#include "od_store_core.h"

#include <string.h>

void od_store_core_init(OdStoreCore* core) {
    memset(core, 0, sizeof(*core));
}

void od_store_core_clear(OdStoreCore* core) {
    memset(core->sensors, 0, sizeof(core->sensors));
    core->count = 0;
    core->packets = 0;
}

int16_t od_store_core_garage_find(const OdStoreCore* core, uint32_t id, OdProto proto) {
    for(uint8_t i = 0; i < core->garage_count; i++) {
        if(core->garage[i].id == id && core->garage[i].proto == proto) return (int16_t)i;
    }
    return -1;
}

static void track_push(OdSensor* s, int8_t rssi) {
    /* Store RSSI as an unsigned 0..255 so the timeline can be drawn without
     * worrying about sign; -128 dBm maps to 0. */
    uint8_t sample = (uint8_t)(rssi + 128);
    if(s->track_count < OD_TRACK_POINTS) {
        s->track[s->track_count++] = sample;
    } else {
        memmove(s->track, s->track + 1, OD_TRACK_POINTS - 1);
        s->track[OD_TRACK_POINTS - 1] = sample;
    }
}

OdStoreResult od_store_core_add(
    OdStoreCore* core,
    const OdTpmsReading* reading,
    int8_t rssi,
    uint32_t frequency,
    uint32_t tick,
    uint32_t now_unix,
    uint8_t min_hits) {
    if(min_hits == 0) min_hits = 1;

    core->packets++;

    OdSensor* s = NULL;

    for(uint8_t i = 0; i < core->count; i++) {
        if(core->sensors[i].id == reading->id && core->sensors[i].proto == reading->proto) {
            s = &core->sensors[i];
            break;
        }
    }

    if(!s) {
        if(core->count >= OD_MAX_SENSORS) {
            return OdStoreIgnored;
        }
        s = &core->sensors[core->count++];
        memset(s, 0, sizeof(*s));
        s->id = reading->id;
        s->proto = reading->proto;
        s->id_bits = reading->id_bits;
        s->first_tick = tick;
        s->last_tick = tick;
        s->rssi_best = rssi;

        int16_t g = od_store_core_garage_find(core, reading->id, reading->proto);
        if(g >= 0) {
            s->known = true;
            s->known_since = core->garage[g].first_seen;
            core->garage[g].last_seen = now_unix;
            /*
             * A remembered serial turning up in a fresh session is the whole
             * argument, made on the device: this handle still works. Seed the
             * return counter so the exposure report says so even if the
             * sensor never goes quiet again while we watch.
             */
            s->returns = 1;
        }
    } else {
        /* A long silence, then the same serial again: a separate visit. */
        if(tick - s->last_tick > OD_RETURN_GAP_MS && s->returns < 255) {
            s->returns++;
        }
        s->last_tick = tick;
    }

    uint16_t before = s->hits;
    if(s->hits < 0xFFFF) s->hits++;

    s->pressure_dkpa = reading->pressure_dkpa;
    s->pressure_valid = reading->pressure_valid;
    s->temp_c = reading->temp_c;
    s->temp_valid = reading->temp_valid;
    s->moving = reading->moving;
    s->moving_valid = reading->moving_valid;
    s->rssi = rssi;
    if(rssi > s->rssi_best) s->rssi_best = rssi;
    s->frequency = frequency;
    s->raw_len = reading->raw_len;
    memcpy(s->raw, reading->raw, sizeof(s->raw));
    track_push(s, rssi);

    OdStoreResult result = OdStoreUpdated;
    if(before < min_hits && s->hits >= min_hits) result = OdStoreConfirmed;

    return result;
}

uint8_t od_store_core_confirmed_count(const OdStoreCore* core, uint8_t min_hits) {
    if(min_hits == 0) min_hits = 1;
    uint8_t n = 0;
    for(uint8_t i = 0; i < core->count; i++) {
        if(core->sensors[i].hits >= min_hits) n++;
    }
    return n;
}

bool od_store_core_get_confirmed(
    const OdStoreCore* core,
    uint8_t index,
    uint8_t min_hits,
    OdSensor* out) {
    if(min_hits == 0) min_hits = 1;
    bool ok = false;
    uint8_t seen = 0;
    for(uint8_t i = 0; i < core->count; i++) {
        if(core->sensors[i].hits < min_hits) continue;
        if(seen == index) {
            *out = core->sensors[i];
            ok = true;
            break;
        }
        seen++;
    }
    return ok;
}

bool od_store_core_get(const OdStoreCore* core, uint8_t index, OdSensor* out) {
    bool ok = false;
    if(index < core->count) {
        *out = core->sensors[index];
        ok = true;
    }
    return ok;
}

void od_store_core_each_confirmed(
    const OdStoreCore* core,
    uint8_t min_hits,
    OdStoreVisitor visit,
    void* context) {
    if(!visit) return;
    if(min_hits == 0) min_hits = 1;
    for(uint8_t i = 0; i < core->count; i++) {
        if(core->sensors[i].hits < min_hits) continue;
        visit(&core->sensors[i], context);
    }
}

bool od_store_core_garage_add(OdStoreCore* core, const OdGarageEntry* entry) {
    if(core->garage_count >= OD_GARAGE_MAX) return false;
    core->garage[core->garage_count++] = *entry;
    return true;
}

bool od_store_core_garage_toggle(
    OdStoreCore* core,
    uint32_t id,
    OdProto proto,
    const char* label,
    uint32_t now_unix) {
    bool remembered;

    int16_t existing = od_store_core_garage_find(core, id, proto);
    if(existing >= 0) {
        for(uint8_t i = (uint8_t)existing; i + 1 < core->garage_count; i++) {
            core->garage[i] = core->garage[i + 1];
        }
        core->garage_count--;
        remembered = false;
    } else if(core->garage_count >= OD_GARAGE_MAX) {
        remembered = false; /* full - say so by not remembering */
    } else {
        OdGarageEntry* e = &core->garage[core->garage_count++];
        memset(e, 0, sizeof(*e));
        e->id = id;
        e->proto = proto;
        e->first_seen = now_unix;
        e->last_seen = e->first_seen;
        if(label) strncpy(e->label, label, sizeof(e->label) - 1);
        remembered = true;
    }

    /* Mirror the change onto any live sensor rows for the same serial. */
    for(uint8_t i = 0; i < core->count; i++) {
        if(core->sensors[i].id == id && core->sensors[i].proto == proto) {
            core->sensors[i].known = remembered;
            core->sensors[i].known_since = remembered ? now_unix : 0;
        }
    }

    return remembered;
}

void od_store_core_garage_clear(OdStoreCore* core) {
    core->garage_count = 0;
    for(uint8_t i = 0; i < core->count; i++) {
        core->sensors[i].known = false;
        core->sensors[i].known_since = 0;
    }
}
