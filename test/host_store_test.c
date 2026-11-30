/**
 * Odograph - host tests for the sensor table.
 *
 * The table decides what counts as a sensor, when a serial is confirmed, and
 * when a sighting is a return visit rather than a repeat. Those decisions used
 * to live behind a mutex and a Flipper include, untested; the arithmetic moved
 * out, so this pins it. Build and run: make -C test
 */
#include "../helpers/od_store_core.h"

#include <stdio.h>
#include <string.h>

static int g_checks = 0;
static int g_fails = 0;

#define CHECK(cond, ...)                                  \
    do {                                                  \
        g_checks++;                                       \
        if(!(cond)) {                                     \
            g_fails++;                                    \
            printf("  FAIL %s:%d  ", __func__, __LINE__); \
            printf(__VA_ARGS__);                          \
            printf("\n");                                 \
        }                                                 \
    } while(0)

static OdTpmsReading mk(OdProto proto, uint32_t id) {
    OdTpmsReading r;
    memset(&r, 0, sizeof(r));
    r.proto = proto;
    r.id = id;
    r.id_bits = od_tpms_proto_id_bits(proto);
    r.pressure_valid = true;
    r.pressure_dkpa = 2200;
    return r;
}

static void test_first_sighting(void) {
    OdStoreCore c;
    od_store_core_init(&c);

    OdTpmsReading r = mk(OdProtoFord, 0x1234abcd);
    CHECK(od_store_core_add(&c, &r, -70, 433920000, 1000, 100, 2) == OdStoreUpdated, "first add");
    CHECK(c.count == 1, "count %u, expected 1", c.count);
    CHECK(c.sensors[0].hits == 1, "hits %u, expected 1", c.sensors[0].hits);
    CHECK(c.sensors[0].proto == OdProtoFord, "proto not copied");
    CHECK(c.sensors[0].returns == 0, "a first sighting is not a return");
    CHECK(c.packets == 1, "packets %lu", (unsigned long)c.packets);
}

static void test_repeat_folds_into_one_row(void) {
    OdStoreCore c;
    od_store_core_init(&c);

    OdTpmsReading r = mk(OdProtoRenault, 0x00abcdef);
    od_store_core_add(&c, &r, -70, 433920000, 1000, 100, 2);
    od_store_core_add(&c, &r, -60, 433920000, 1100, 100, 2);

    CHECK(c.count == 1, "count %u, expected 1", c.count);
    CHECK(c.sensors[0].hits == 2, "hits %u, expected 2", c.sensors[0].hits);
    CHECK(c.sensors[0].rssi == -60, "rssi should be the latest");
    CHECK(c.sensors[0].rssi_best == -60, "best rssi should be the strongest");
    CHECK(c.sensors[0].returns == 0, "a repeat inside the gap is not a return");
}

static void test_confirm_crosses_exactly_once(void) {
    OdStoreCore c;
    od_store_core_init(&c);

    OdTpmsReading r = mk(OdProtoCitroen, 0x11223344);
    CHECK(od_store_core_add(&c, &r, -70, 433920000, 1000, 100, 2) == OdStoreUpdated, "add 1");
    CHECK(od_store_core_add(&c, &r, -70, 433920000, 1100, 100, 2) == OdStoreConfirmed, "add 2");
    CHECK(od_store_core_add(&c, &r, -70, 433920000, 1200, 100, 2) == OdStoreUpdated, "add 3");
}

static void test_return_after_gap(void) {
    OdStoreCore c;
    od_store_core_init(&c);

    OdTpmsReading r = mk(OdProtoToyota, 0x55667788);
    od_store_core_add(&c, &r, -70, 433920000, 1000, 100, 1);
    od_store_core_add(&c, &r, -70, 433920000, 1000 + OD_RETURN_GAP_MS + 1, 400, 1);
    CHECK(c.sensors[0].returns == 1, "returns %u, expected 1", c.sensors[0].returns);

    /* And again inside the gap: still one visit. */
    od_store_core_add(&c, &r, -70, 433920000, 1000 + OD_RETURN_GAP_MS + 2, 400, 1);
    CHECK(c.sensors[0].returns == 1, "returns %u, expected 1", c.sensors[0].returns);
}

static void test_table_full(void) {
    OdStoreCore c;
    od_store_core_init(&c);

    for(uint32_t i = 0; i < OD_MAX_SENSORS; i++) {
        OdTpmsReading r = mk(OdProtoFord, 0x1000 + i);
        CHECK(od_store_core_add(&c, &r, -70, 433920000, 1000, 100, 2) != OdStoreIgnored, "fill %lu", (unsigned long)i);
    }
    CHECK(c.count == OD_MAX_SENSORS, "count %u", c.count);

    OdTpmsReading extra = mk(OdProtoFord, 0x9999);
    CHECK(od_store_core_add(&c, &extra, -70, 433920000, 1000, 100, 2) == OdStoreIgnored, "overflow");
    CHECK(c.count == OD_MAX_SENSORS, "count %u after overflow", c.count);
}

static void test_garage_match_on_first_sighting(void) {
    OdStoreCore c;
    od_store_core_init(&c);

    OdGarageEntry e;
    memset(&e, 0, sizeof(e));
    e.id = 0x2468ace0;
    e.proto = OdProtoSchrader;
    e.first_seen = 4242;
    od_store_core_garage_add(&c, &e);

    OdTpmsReading r = mk(OdProtoSchrader, 0x2468ace0);
    od_store_core_add(&c, &r, -70, 433920000, 1000, 500, 2);

    CHECK(c.sensors[0].known, "a remembered serial should be known");
    CHECK(c.sensors[0].known_since == 4242, "known_since %lu", (unsigned long)c.sensors[0].known_since);
    CHECK(c.sensors[0].returns == 1, "a remembered serial counts as a return");
    CHECK(c.garage[0].last_seen == 500, "garage last_seen %lu", (unsigned long)c.garage[0].last_seen);
}

static void test_garage_toggle(void) {
    OdStoreCore c;
    od_store_core_init(&c);

    OdTpmsReading r = mk(OdProtoFord, 0xabcdef01);
    od_store_core_add(&c, &r, -70, 433920000, 1000, 100, 2);

    CHECK(od_store_core_garage_toggle(&c, 0xabcdef01, OdProtoFord, "ABCDEF01", 900), "toggle on");
    CHECK(c.garage_count == 1, "garage_count %u", c.garage_count);
    CHECK(c.sensors[0].known, "live row should be marked");

    CHECK(!od_store_core_garage_toggle(&c, 0xabcdef01, OdProtoFord, "ABCDEF01", 901), "toggle off");
    CHECK(c.garage_count == 0, "garage_count %u", c.garage_count);
    CHECK(!c.sensors[0].known, "live row should be unmarked");
}

static void test_garage_full_refuses(void) {
    OdStoreCore c;
    od_store_core_init(&c);

    OdGarageEntry e;
    memset(&e, 0, sizeof(e));
    for(uint8_t i = 0; i < OD_GARAGE_MAX; i++) {
        e.id = 0x100 + i;
        CHECK(od_store_core_garage_add(&c, &e), "fill %u", i);
    }
    CHECK(c.garage_count == OD_GARAGE_MAX, "garage_count %u", c.garage_count);

    CHECK(!od_store_core_garage_toggle(&c, 0x999, OdProtoFord, NULL, 900), "full garage must refuse");
    CHECK(c.garage_count == OD_GARAGE_MAX, "garage_count %u", c.garage_count);
}

static void test_confirmed_list(void) {
    OdStoreCore c;
    od_store_core_init(&c);

    OdTpmsReading a = mk(OdProtoFord, 0x111);
    OdTpmsReading b = mk(OdProtoFord, 0x222);
    OdTpmsReading d = mk(OdProtoFord, 0x333);
    od_store_core_add(&c, &a, -70, 433920000, 1000, 100, 2);
    od_store_core_add(&c, &b, -70, 433920000, 1000, 100, 2);
    od_store_core_add(&c, &b, -70, 433920000, 1100, 100, 2);
    od_store_core_add(&c, &d, -70, 433920000, 1000, 100, 2);

    CHECK(od_store_core_confirmed_count(&c, 2) == 1, "confirmed %u", od_store_core_confirmed_count(&c, 2));

    OdSensor out;
    CHECK(od_store_core_get_confirmed(&c, 0, 2, &out), "index 0 should resolve");
    CHECK(out.id == 0x222, "id %lx, expected 222", (unsigned long)out.id);
    CHECK(!od_store_core_get_confirmed(&c, 1, 2, &out), "index 1 should not resolve");

    /* min_hits 1 makes all three visible, in table order. */
    CHECK(od_store_core_confirmed_count(&c, 1) == 3, "confirmed at 1");
}

static void test_track_history_is_bounded(void) {
    OdStoreCore c;
    od_store_core_init(&c);

    OdTpmsReading r = mk(OdProtoFord, 0x4444);
    for(uint8_t i = 0; i < OD_TRACK_POINTS + 8; i++) {
        od_store_core_add(&c, &r, (int8_t)(-40 - i), 433920000, 1000 + i, 100, 1);
    }

    CHECK(c.sensors[0].track_count == OD_TRACK_POINTS, "track_count %u", c.sensors[0].track_count);
    /* Last call used i = OD_TRACK_POINTS + 7, so -40 - i is the newest sample. */
    CHECK(
        c.sensors[0].track[OD_TRACK_POINTS - 1] == (uint8_t)(-40 - (OD_TRACK_POINTS + 7) + 128),
        "newest sample should be last, got %u",
        c.sensors[0].track[OD_TRACK_POINTS - 1]);
}

typedef struct {
    uint32_t ids[OD_MAX_SENSORS];
    uint8_t n;
} VisitLog;

static void visit_log(const OdSensor* s, void* context) {
    VisitLog* log = context;
    if(log->n < OD_MAX_SENSORS) log->ids[log->n++] = s->id;
}

static void test_each_confirmed_visits_only_confirmed(void) {
    OdStoreCore c;
    od_store_core_init(&c);

    OdTpmsReading a = mk(OdProtoFord, 0x501);
    OdTpmsReading b = mk(OdProtoFord, 0x502);
    OdTpmsReading d = mk(OdProtoFord, 0x503);
    od_store_core_add(&c, &a, -70, 433920000, 1000, 100, 2);
    od_store_core_add(&c, &b, -70, 433920000, 1000, 100, 2);
    od_store_core_add(&c, &b, -70, 433920000, 1100, 100, 2);
    od_store_core_add(&c, &d, -70, 433920000, 1000, 100, 1);

    VisitLog log;
    memset(&log, 0, sizeof(log));

    od_store_core_each_confirmed(&c, 2, visit_log, &log);
    CHECK(log.n == 1, "visited %u, expected only the confirmed row", log.n);
    CHECK(log.ids[0] == 0x502, "id %lx, expected 502", (unsigned long)log.ids[0]);

    memset(&log, 0, sizeof(log));
    od_store_core_each_confirmed(&c, 1, visit_log, &log);
    CHECK(log.n == 3, "visited %u, expected 3", log.n);

    od_store_core_each_confirmed(&c, 1, NULL, &log);
}

static void test_clear_keeps_garage(void) {
    OdStoreCore c;
    od_store_core_init(&c);

    OdGarageEntry e;
    memset(&e, 0, sizeof(e));
    e.id = 0x777;
    e.proto = OdProtoFord;
    od_store_core_garage_add(&c, &e);

    OdTpmsReading r = mk(OdProtoFord, 0x888);
    od_store_core_add(&c, &r, -70, 433920000, 1000, 100, 1);
    od_store_core_clear(&c);

    CHECK(c.count == 0, "count %u after clear", c.count);
    CHECK(c.packets == 0, "packets %lu after clear", (unsigned long)c.packets);
    CHECK(c.garage_count == 1, "garage_count %u after clear", c.garage_count);
}

int main(void) {
    printf("Odograph sensor table - host tests\n\n");

    struct {
        const char* name;
        void (*fn)(void);
    } tests[] = {
        {"first sighting", test_first_sighting},
        {"repeat folds into one row", test_repeat_folds_into_one_row},
        {"confirm crosses exactly once", test_confirm_crosses_exactly_once},
        {"return after a gap", test_return_after_gap},
        {"table full", test_table_full},
        {"garage match on first sighting", test_garage_match_on_first_sighting},
        {"garage toggle", test_garage_toggle},
        {"garage full refuses", test_garage_full_refuses},
        {"confirmed list", test_confirmed_list},
        {"each confirmed visits only confirmed", test_each_confirmed_visits_only_confirmed},
        {"track history is bounded", test_track_history_is_bounded},
        {"clear keeps the garage", test_clear_keeps_garage},
    };

    for(size_t i = 0; i < sizeof(tests) / sizeof(tests[0]); i++) {
        int before = g_fails;
        tests[i].fn();
        printf("  %s  %s\n", g_fails == before ? "ok  " : "FAIL", tests[i].name);
    }

    printf("\n%d checks, %d failure(s)\n", g_checks, g_fails);
    return g_fails ? 1 : 0;
}
