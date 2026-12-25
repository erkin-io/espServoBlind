// Connection check.
//
// - A probe every 2 minutes: an address request that the coordinator itself has to answer.
//   Three probes in a row without an answer open an "incident".
// - During an incident: announce the device again, put a silent radio back into receive mode,
//   and as the last step restart, with a longer wait before each further restart.
// - A supervisor task restarts the device when the Zigbee task has stopped.
// - The last incidents are saved in flash. The last events are kept in RTC memory, which
//   survives a restart but not a power cut.
//
// All times are seconds of the RTC clock, which keeps counting across a restart.
#include "health.h"

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_private/freertos_debug.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_ieee802154.h"
#include "esp32c6/rtc.h"
#include "nvs.h"
#include "esp_zigbee_core.h"
#include "platform/esp_zigbee_platform.h"
#include "nwk/esp_zigbee_nwk.h"

#define TAG "HEALTH"

// -- PROBE AND INCIDENT --
#define TICK_MS                 5000    // the check runs this often, in the Zigbee task
#define PROBE_OK_S              120     // next probe after an answer
#define PROBE_RETRY_S           30      // ...after no answer
#define PROBE_INCIDENT_S        60      // ...while an incident is open
#define PROBE_TIMEOUT_S         10      // no answer within this time = failed
#define PROBE_FAILS_TO_OPEN     3       // failed probes in a row that open an incident
#define DEAF_AFTER_S            180     // no frame received for this long = the radio is deaf
#define ANNOUNCE_AGAIN_S        300     // second announce, this long into an incident
#define SAVE_OPEN_AFTER_S       300     // an incident this old is saved in flash while still open
#define CONTACT_CLEARS_S        (30 * 60)   // contact for this long: the restart waits begin at the first step again
#define REPORT_AGAIN_S          30      // the incident values are reported a second time after this

// -- SUPERVISOR --
#define TICK_LOST_S             15      // no tick for this long: set the tick alarm again
#define STALL_S                 30      // no tick and no received frame for this long: restart
#define STALL_SERVO_WAIT_S      10      // ...but a running move gets this long to finish first
#define FIRST_TICK_S            300     // after a start, the first tick may take this long
#define STALL_RESTARTS_MAX      3       // after this many restarts, only one...
#define STALL_SLOW_S            (6 * 60 * 60)   // ...in this time
#define STALL_HEALTHY_S         (10 * 60)   // after this long of running well, count the restarts from 0 again
#define SUPERVISOR_PRIORITY     10      // above the Zigbee task, so it runs when that one is stuck

// -- RECORD --
#define FLASH_WRITES_PER_DAY    24      // limit for incident writes, to spare the flash
#define BROWNOUT_SAVE_S         60      // after a brownout, no write to flash before this
#define TRACE_LEN               6       // code addresses kept for a frozen Zigbee task
#define DAY_S                   (24 * 60 * 60)

#define NVS_NAMESPACE           "health"
#define INCIDENTS_KEPT          8       // in flash
#define EVENTS_KEPT             64      // in RTC memory
#define COORDINATOR             0x0000

// Wait before each restart during an incident, counted from the start of the incident or from
// the restart before. The last value repeats. A deaf radio gets a first restart sooner.
static const uint32_t s_wait_deaf_s[] = {15 * 60, 60 * 60, 6 * 60 * 60, DAY_S};
static const uint32_t s_wait_route_s[] = {60 * 60, 6 * 60 * 60, DAY_S};

// Event record. What a, b and c of an event hold:
//   boot             a = reset reason
//   joined           a = 1 on the network, 0 off it
//   signal           a = signal of the Zigbee stack, b = address, c = network status, or else the error code
//   probe_failed     a = failed in a row (stops at 3), b = seconds since the last received frame
//   incident         a = cause, b = incident number
//   radio_rx         a = radio state before, c = result of the call
//   restart          a = restarts in this incident, b = incident number
//   restart_blocked  a = restarts in this incident
//   contact          a = last action, b = incident number, c = seconds without contact
//   stall            a = restarts for a stall so far, c = first code address of the trace
typedef enum {
    EV_BOOT = 1,
    EV_JOINED,
    EV_SIGNAL,
    EV_PROBE_FAILED,
    EV_INCIDENT_OPEN,
    EV_ANNOUNCE,
    EV_RADIO_RX,
    EV_RESTART,
    EV_RESTART_BLOCKED,
    EV_CONTACT,
    EV_STALL,
    EV_TICK_LOST,
    EV_TASK_WDT,
} event_type_t;

static const char *const s_event_names[] = {
    "?", "boot", "joined", "signal", "probe_failed", "incident", "announce", "radio_rx",
    "restart", "restart_blocked", "contact", "stall", "tick_lost", "task_wdt",
};

typedef struct {
    uint32_t t_s;       // time of the first one
    uint32_t c;
    uint16_t b;
    uint16_t boot;      // boot count
    uint8_t type;
    uint8_t a;
    uint8_t repeats;    // the same event came this many more times
    uint8_t check;      // checksum of the bytes before it
} event_t;
_Static_assert(sizeof(event_t) == 16, "event size");

// Why an incident was opened:
//   no_route    on the network, and the radio receives frames, but the coordinator does not answer
//   radio_deaf  no frame received for DEAF_AFTER_S
//   not_joined  off the network
//   frozen      the Zigbee task stopped, and the supervisor restarted the device
//   reset       the device restarted after a crash, a watchdog or low voltage
typedef enum { CAUSE_ROUTE = 0, CAUSE_DEAF, CAUSE_NOT_JOINED, CAUSE_FROZEN, CAUSE_RESET } cause_t;
static const char *const s_cause_names[] = {"no_route", "radio_deaf", "not_joined", "frozen", "reset"};

// The last thing done about an incident. power_or_reset: the incident was still open in flash
// when the RTC memory was lost, so a power cut or a reset ended it.
typedef enum { ACT_NONE = 0, ACT_ANNOUNCE, ACT_RADIO_RX, ACT_RESTART, ACT_POWER } action_t;
static const char *const s_action_names[] = {"none", "announce", "radio_rx", "restart", "power_or_reset"};

// One incident, as it is saved in flash
typedef struct {
    uint16_t number;            // counts up from 1; 0 = no incident
    uint16_t boot;              // boot count when it began
    uint8_t cause;
    uint8_t closed;             // 1 = over
    uint8_t last_action;
    uint8_t restarts;           // restarts made during this incident
    uint32_t start_s;           // the last contact before it
    uint32_t duration_s;        // time without contact
    uint32_t action_s;          // time of the last action
    uint16_t action_to_end_s;   // from the last action to the contact that ended it
    uint16_t probes_failed;
    // The rest is as it was when the incident began
    uint16_t rx_silence_s;      // time since the last received frame
    uint8_t neighbors;          // entries in the neighbour table
    uint8_t best_lqi;
    int8_t best_rssi;
    uint8_t youngest_age;       // lowest age of a router or coordinator in the table
    uint8_t radio_state;
    uint8_t nwk_status;         // last network status from the stack, 0xFF = none
    uint32_t min_free_heap;
    uint32_t trace[TRACE_LEN];  // frozen: code addresses from the stack of the Zigbee task
    uint8_t reset_reason;
    uint8_t reserved[3];
} incident_t;

// Kept in RTC memory, which a restart does not clear. magic and size show whether the content
// is from this firmware. Each event has its own checksum, and the state has one for all of it.
typedef struct {
    uint32_t magic;
    uint32_t size;
    uint32_t event_total;           // events written so far; the ring keeps the last EVENTS_KEPT
    event_t events[EVENTS_KEPT];

    uint32_t state_check;
    struct {
        incident_t open;            // the incident that is going on, number 0 = none
        incident_t pending;         // a frozen or reset incident on its way to flash
        uint8_t stall_restarts;     // restarts by the supervisor
        uint8_t pending_unsaved;    // "pending" is not in flash yet
        uint8_t link_restarts;      // restarts for lost contact: selects the next wait
        uint16_t day_writes;        // flash writes in the present day
        uint32_t day_start_s;
    } st;
} rtc_store_t;
#define RTC_MAGIC 0x48453141

static RTC_NOINIT_ATTR rtc_store_t s_rtc;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static health_hooks_t s_hooks;
static uint16_t s_boot;
static uint16_t s_count;
static incident_t s_last;
static TaskHandle_t s_zb_task;

static volatile uint32_t s_ticks;        // counts the runs of tick_cb; the supervisor watches it
static volatile uint32_t s_rx_frames;    // frames received by the radio
static volatile uint32_t s_rx_last_s;    // time of the last one
static uint8_t s_nwk_status = 0xFF;

static bool s_had_contact;
static uint32_t s_boot_s;
static uint32_t s_contact_s;
static uint32_t s_healthy_since_s;
static uint32_t s_opened_s;
static bool s_probe_running;
static uintptr_t s_probe_id;
static uint32_t s_probe_sent_s;
static uint32_t s_probe_next_s;
static uint8_t s_fails;
static bool s_blocked_noted;
static bool s_open_saved;
static bool s_announced_again;
static uint32_t s_report_at_s;
#ifdef SERVO_TEST_HOOKS
static volatile char s_test;
#endif

static uint32_t now_s(void) {
    return (uint32_t)(esp_rtc_get_time_us() / 1000000ULL);
}

static uint8_t check8(const void *data, size_t len) {
    const uint8_t *p = data;
    uint8_t sum = 0x5A;
    while (len--) sum = (uint8_t)((sum << 1 | sum >> 7) ^ *p++);
    return sum;
}

// Adds an event. The same event as the one before only raises its repeat count. Also called
// from the watchdog interrupt: the caller holds s_mux, and the checksum is computed here.
static void IRAM_ATTR put_event(uint8_t type, uint8_t a, uint16_t b, uint32_t c, uint32_t t) {
    event_t *last = &s_rtc.events[(s_rtc.event_total - 1) % EVENTS_KEPT];
    bool same = s_rtc.event_total > 0 && last->type == type && last->a == a && last->c == c &&
                last->boot == s_boot && type != EV_BOOT && type != EV_RESTART;
    event_t *e = same ? last : &s_rtc.events[s_rtc.event_total % EVENTS_KEPT];
    if (same) {
        if (e->repeats < 255) e->repeats++;
    } else {
        e->t_s = t;
        e->type = type;
        e->a = a;
        e->c = c;
        e->boot = s_boot;
        e->repeats = 0;
    }
    e->b = b;
    const uint8_t *p = (const uint8_t *)e;
    uint8_t sum = 0x5A;
    for (size_t i = 0; i < offsetof(event_t, check); i++) sum = (uint8_t)((sum << 1 | sum >> 7) ^ p[i]);
    e->check = sum;
    if (!same) s_rtc.event_total++;
}

static void event(uint8_t type, uint8_t a, uint16_t b, uint32_t c) {
    uint32_t t = now_s();
    portENTER_CRITICAL(&s_mux);
    put_event(type, a, b, c, t);
    portEXIT_CRITICAL(&s_mux);
}

// New checksum for the state. Call it after every change of s_rtc.st.
static void state_seal(void) {
    s_rtc.state_check = check8(&s_rtc.st, sizeof(s_rtc.st)) | 0xA500;
}

// Writes an incident to flash, in a ring of INCIDENTS_KEPT. Above FLASH_WRITES_PER_DAY nothing
// is written, except with last_word.
static bool save_incident(const incident_t *inc, bool last_word) {
    uint32_t now = now_s();
    if (now - s_rtc.st.day_start_s >= DAY_S) {
        s_rtc.st.day_start_s = now;
        s_rtc.st.day_writes = 0;
    }
    if (s_rtc.st.day_writes >= FLASH_WRITES_PER_DAY && !last_word) {
        state_seal();
        return false;
    }
    s_rtc.st.day_writes++;
    state_seal();

    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return false;
    char key[8];
    snprintf(key, sizeof(key), "inc%u", inc->number % INCIDENTS_KEPT);
    bool ok = nvs_set_blob(h, key, inc, sizeof(*inc)) == ESP_OK;
    if (ok) {
        nvs_set_u16(h, "count", s_count);
        nvs_commit(h);
    }
    nvs_close(h);
    return ok;
}

static bool load_incident(uint16_t number, incident_t *out) {
    nvs_handle_t h;
    if (number == 0 || nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) return false;
    char key[8];
    snprintf(key, sizeof(key), "inc%u", number % INCIDENTS_KEPT);
    memset(out, 0, sizeof(*out));
    size_t len = sizeof(*out);
    bool ok = nvs_get_blob(h, key, out, &len) == ESP_OK && out->number == number &&
              out->cause <= CAUSE_RESET && out->last_action <= ACT_POWER;
    if (!ok) out->number = 0;
    nvs_close(h);
    return ok;
}

// 0 means "no incident", so the count skips it when it wraps
static uint16_t next_number(void) {
    if (++s_count == 0) s_count = 1;
    return s_count;
}

static void format_time(char *out, size_t len, uint32_t s) {
    if (s < 120) snprintf(out, len, "%lus", (unsigned long)s);
    else if (s < 7200) snprintf(out, len, "%lum", (unsigned long)(s / 60));
    else snprintf(out, len, "%luh", (unsigned long)(s / 3600));
}

// The "last incident" text for Zigbee2MQTT and "info". For example
//   #3 no_route 12m, announce+40s, rst 0, nbr 4 lqi 180
// = incident 3, 12 minutes without contact, contact back 40 s after an announce, no restart,
// 4 neighbours, best LQI 180.
static void format_incident(const incident_t *i, char out[HEALTH_TEXT_MAX + 1]) {
    char dur[12], act[12];
    format_time(dur, sizeof(dur), i->duration_s);
    format_time(act, sizeof(act), i->action_to_end_s);
    if (i->number == 0) {
        snprintf(out, HEALTH_TEXT_MAX + 1, "none");
    } else if (i->cause == CAUSE_RESET) {
        snprintf(out, HEALTH_TEXT_MAX + 1, "#%u reset, reason %u", i->number, i->reset_reason);
    } else if (i->cause == CAUSE_FROZEN) {
        snprintf(out, HEALTH_TEXT_MAX + 1, "#%u frozen, at %08lx %08lx %08lx", i->number,
                 (unsigned long)i->trace[0], (unsigned long)i->trace[1], (unsigned long)i->trace[2]);
    } else if (!i->closed) {
        snprintf(out, HEALTH_TEXT_MAX + 1, "#%u %s, open, rst %u, nbr %u", i->number, s_cause_names[i->cause],
                 i->restarts, i->neighbors);
    } else {
        snprintf(out, HEALTH_TEXT_MAX + 1, "#%u %s %s, %s+%s, rst %u, nbr %u lqi %u", i->number,
                 s_cause_names[i->cause], dur, s_action_names[i->last_action], act, i->restarts, i->neighbors,
                 i->best_lqi);
    }
}

uint16_t health_incident_count(void) {
    return s_count;
}

void health_last_incident(char out[HEALTH_TEXT_MAX + 1]) {
    portENTER_CRITICAL(&s_mux);
    incident_t copy = s_last;
    portEXIT_CRITICAL(&s_mux);
    format_incident(&copy, out);
}

static void set_last(const incident_t *inc) {
    portENTER_CRITICAL(&s_mux);
    s_last = *inc;
    portEXIT_CRITICAL(&s_mux);
}

// The USB "log" command: a header, the saved incidents with the oldest first, then the event
// record
void health_print(void (*print)(const char *line)) {
    char line[160];
    uint32_t now = now_s();
    snprintf(line, sizeof(line), "L now %lu boot %u rx_frames %lu last_rx %lus_ago\n", (unsigned long)now, s_boot,
             (unsigned long)s_rx_frames, (unsigned long)(now - s_rx_last_s));
    print(line);
    for (int k = INCIDENTS_KEPT - 1; k >= 0; k--) {
        incident_t i;
        if (s_count <= k || !load_incident(s_count - k, &i)) continue;
        const char *cause = i.cause <= CAUSE_RESET ? s_cause_names[i.cause] : "?";
        const char *act = i.last_action <= ACT_POWER ? s_action_names[i.last_action] : "?";
        snprintf(line, sizeof(line), "L incident %u boot %u %s %s duration %lus last_action %s end_after %us restarts %u\n",
                 i.number, i.boot, cause, i.closed ? "closed" : "open", (unsigned long)i.duration_s, act,
                 i.action_to_end_s, i.restarts);
        print(line);
        snprintf(line, sizeof(line), "L   probes_failed %u rx_silence %us neighbors %u lqi %u rssi %d age %u radio %u\n",
                 i.probes_failed, i.rx_silence_s, i.neighbors, i.best_lqi, i.best_rssi, i.youngest_age, i.radio_state);
        print(line);
        snprintf(line, sizeof(line), "L   nwk_status 0x%02x min_heap %lu reset %u\n", i.nwk_status,
                 (unsigned long)i.min_free_heap, i.reset_reason);
        print(line);
        if (i.cause != CAUSE_FROZEN) continue;
        int n = snprintf(line, sizeof(line), "L   trace");
        for (int t = 0; t < TRACE_LEN; t++) n += snprintf(line + n, sizeof(line) - n, " 0x%08lx", (unsigned long)i.trace[t]);
        snprintf(line + n, sizeof(line) - n, "\n");
        print(line);
    }
    uint32_t total = s_rtc.event_total;
    for (uint32_t n = total > EVENTS_KEPT ? total - EVENTS_KEPT : 0; n < total; n++) {
        portENTER_CRITICAL(&s_mux);
        event_t e = s_rtc.events[n % EVENTS_KEPT];
        portEXIT_CRITICAL(&s_mux);
        if (e.check != check8(&e, offsetof(event_t, check)) || e.type == 0 || e.type > EV_TASK_WDT) continue;
        snprintf(line, sizeof(line), "L event %lu boot %u %s a %u b %u c 0x%lx repeats %u\n", (unsigned long)e.t_s,
                 e.boot, s_event_names[e.type], e.a, e.b, (unsigned long)e.c, e.repeats);
        print(line);
    }
    print("L end\n");
}

static void safe_restart(void) {
    s_hooks.servo_safe_stop();
    esp_restart();
}

// Sees every frame the radio receives, only to count it. "false" leaves the frame to the stack.
static bool rx_handler(const uint8_t *frame, const esp_ieee802154_frame_info_t *info) {
    s_rx_frames++;
    s_rx_last_s = now_s();
    return false;
}

static uint32_t rx_silence(uint32_t now) {
#ifdef SERVO_TEST_HOOKS
    if (s_test == 'd') return DEAF_AFTER_S;
#endif
    return now - s_rx_last_s;
}

static cause_t classify(uint32_t now) {
    if (rx_silence(now) >= DEAF_AFTER_S) return CAUSE_DEAF;
    return s_hooks.network_joined() ? CAUSE_ROUTE : CAUSE_NOT_JOINED;
}

static uint16_t clamp16(uint32_t v) {
    return v > UINT16_MAX ? UINT16_MAX : (uint16_t)v;
}

// What the neighbour table looks like at the start of an incident
static void read_neighbors(incident_t *inc) {
    esp_zb_nwk_info_iterator_t it = ESP_ZB_NWK_INFO_ITERATOR_INIT;
    esp_zb_nwk_neighbor_info_t n;
    inc->neighbors = 0;
    inc->best_lqi = 0;
    inc->best_rssi = -128;
    inc->youngest_age = 0xFF;
    while (esp_zb_nwk_get_next_neighbor(&it, &n) == ESP_OK) {
        inc->neighbors++;
        if (n.lqi > inc->best_lqi) inc->best_lqi = n.lqi;
        if (n.rssi > inc->best_rssi) inc->best_rssi = n.rssi;
        if (n.device_type != ESP_ZB_DEVICE_TYPE_ED && n.age < inc->youngest_age) inc->youngest_age = n.age;
    }
}

static void incident_open(uint32_t now) {
    incident_t *inc = &s_rtc.st.open;
    memset(inc, 0, sizeof(*inc));
    inc->number = next_number();
    inc->boot = s_boot;
    inc->cause = classify(now);
    inc->start_s = s_contact_s;
    inc->probes_failed = s_fails;
    inc->rx_silence_s = clamp16(rx_silence(now));
    inc->radio_state = (uint8_t)esp_ieee802154_get_state();
    inc->nwk_status = s_nwk_status;
    inc->min_free_heap = esp_get_minimum_free_heap_size();
    read_neighbors(inc);
    state_seal();
    set_last(inc);
    s_opened_s = now;
    s_blocked_noted = false;
    s_open_saved = false;
    s_announced_again = false;
    event(EV_INCIDENT_OPEN, inc->cause, inc->number, 0);
    ESP_LOGW(TAG, "Incident %u: %s", inc->number, s_cause_names[inc->cause]);
}

// Notes the last action and its time, to see later what brought the contact back
static void act(uint32_t now, action_t action) {
    s_rtc.st.open.last_action = action;
    s_rtc.st.open.action_s = now;
    state_seal();
}

static void announce(uint32_t now) {
    if (!s_hooks.network_joined()) return;
    event(EV_ANNOUNCE, 0, 0, 0);
    act(now, ACT_ANNOUNCE);
    esp_zb_zdo_device_announcement_req();
}

// A radio that is not in receive mode hears nothing: put it back. Not while it sends or is
// switched off.
static void wake_radio(uint32_t now) {
    esp_ieee802154_state_t state = esp_ieee802154_get_state();
    if (state == ESP_IEEE802154_RADIO_TRANSMIT || state == ESP_IEEE802154_RADIO_DISABLE) return;
    act(now, ACT_RADIO_RX);
    esp_err_t err = esp_ieee802154_receive();
    event(EV_RADIO_RX, (uint8_t)state, 0, (uint32_t)err);
}

// Every tick while an incident is open
static void incident_step(uint32_t now) {
    incident_t *inc = &s_rtc.st.open;
    uint32_t open_for = now - s_opened_s;
    if (!s_announced_again && open_for >= ANNOUNCE_AGAIN_S) {
        s_announced_again = true;
        announce(now);
    }

    if (!s_open_saved && open_for >= SAVE_OPEN_AFTER_S) {
        inc->duration_s = now - inc->start_s;
        s_open_saved = save_incident(inc, false);
    }

    // The radio went deaf after the incident began
    cause_t cause = classify(now);
    if (cause == CAUSE_DEAF && inc->cause != CAUSE_DEAF) {
        inc->cause = CAUSE_DEAF;
        state_seal();
        set_last(inc);
        wake_radio(now);
    }

    // Time for a restart? Only if the rest of the firmware allows it now.
    const uint32_t *wait = cause == CAUSE_DEAF ? s_wait_deaf_s : s_wait_route_s;
    size_t steps = cause == CAUSE_DEAF ? sizeof(s_wait_deaf_s) / sizeof(uint32_t) : sizeof(s_wait_route_s) / sizeof(uint32_t);
    uint8_t done = s_rtc.st.link_restarts;
    if (open_for < wait[done < steps ? done : steps - 1]) return;

    if (!s_hooks.can_restart()) {
        if (!s_blocked_noted) event(EV_RESTART_BLOCKED, inc->restarts, 0, 0);
        s_blocked_noted = true;
        return;
    }
    if (inc->restarts < 255) inc->restarts++;
    if (done < 255) s_rtc.st.link_restarts++;
    inc->duration_s = now - inc->start_s;
    event(EV_RESTART, inc->restarts, inc->number, 0);
    act(now, ACT_RESTART);
    save_incident(inc, false);
    ESP_LOGW(TAG, "No contact for %lu s, restarting", (unsigned long)inc->duration_s);
    safe_restart();
}

// The coordinator answered: this closes an open incident. The count and the text are reported
// after the first contact since the start and after an incident, each time twice.
void health_contact(void) {
    uint32_t now = now_s();
    bool first = !s_had_contact;
    if (first || s_fails > 0) s_healthy_since_s = now;
    s_had_contact = true;
    s_contact_s = now;
    s_fails = 0;
    s_probe_next_s = now + PROBE_OK_S;

    incident_t *inc = &s_rtc.st.open;
    if (inc->number != 0) {
        inc->closed = 1;
        inc->duration_s = now - inc->start_s;
        inc->action_to_end_s = inc->last_action == ACT_NONE ? 0 : clamp16(now - inc->action_s);
        event(EV_CONTACT, inc->last_action, inc->number, inc->duration_s);
        set_last(inc);
        save_incident(inc, s_open_saved);
        ESP_LOGW(TAG, "Contact again after %lu s", (unsigned long)inc->duration_s);
        inc->number = 0;
        state_seal();
        first = true;
    }
    if (first) {
        s_hooks.incident_changed();
        s_report_at_s = now + REPORT_AGAIN_S;
    }
}

// No answer. The third in a row opens an incident, with the first actions at once.
static void probe_failed(uint32_t now) {
    s_probe_running = false;
    if (s_fails < 255) s_fails++;
    event(EV_PROBE_FAILED, s_fails < PROBE_FAILS_TO_OPEN ? s_fails : PROBE_FAILS_TO_OPEN, clamp16(rx_silence(now)), 0);
    bool open = s_rtc.st.open.number != 0;
    if (open) {
        if (s_rtc.st.open.probes_failed < UINT16_MAX) s_rtc.st.open.probes_failed++;
        state_seal();
    } else if (s_fails >= PROBE_FAILS_TO_OPEN) {
        incident_open(now);
        announce(now);
        if (s_rtc.st.open.cause == CAUSE_DEAF) wake_radio(now);
        open = true;
    }
    s_probe_next_s = now + (open ? PROBE_INCIDENT_S : PROBE_RETRY_S);
}

static void probe_rsp_cb(esp_zb_zdp_status_t status, esp_zb_zdo_ieee_addr_rsp_t *resp, void *ctx) {
    if (status == ESP_ZB_ZDP_STATUS_SUCCESS) {
#ifdef SERVO_TEST_HOOKS
        if (s_test == 'd' || s_test == 'r') return;
#endif
        s_probe_running = false;
        health_contact();
    // A late failure of an older probe is not counted
    } else if (s_probe_running && (uintptr_t)ctx == s_probe_id) {
        probe_failed(now_s());
    }
}

// Asks the coordinator for its own IEEE address
static void probe_send(uint32_t now) {
    esp_zb_zdo_ieee_addr_req_param_t req = {
        .dst_nwk_addr = COORDINATOR, .addr_of_interest = COORDINATOR, .request_type = 0, .start_index = 0,
    };
    s_probe_running = true;
    s_probe_sent_s = now;
    s_probe_id++;
    esp_zb_zdo_ieee_addr_req(&req, probe_rsp_cb, (void *)s_probe_id);
}

// Every TICK_MS, in the Zigbee task
static void tick_cb(uint8_t param) {
    esp_zb_scheduler_alarm(tick_cb, 0, TICK_MS);
    s_ticks++;
    uint32_t now = now_s();
#ifdef SERVO_TEST_HOOKS
    if (s_test == 'f') vTaskDelay(portMAX_DELAY);
    while (s_test == 's') {}
#endif
    if (s_rtc.st.pending_unsaved && now - s_boot_s >= BROWNOUT_SAVE_S) {
        s_rtc.st.pending_unsaved = 0;
        save_incident(&s_rtc.st.pending, false);
    }
    // Never paired, or after a factory reset: there is no network to check
    if (esp_zb_bdb_is_factory_new()) return;

    // Off the network a probe can't be sent: it counts as failed
    if (s_probe_running && now - s_probe_sent_s >= PROBE_TIMEOUT_S) probe_failed(now);
    if (!s_probe_running && (int32_t)(now - s_probe_next_s) >= 0) {
        if (s_hooks.network_joined()) probe_send(now);
        else probe_failed(now);
    }
    if (s_rtc.st.open.number != 0) {
        incident_step(now);
    } else if (s_had_contact && s_fails == 0 && now - s_healthy_since_s >= CONTACT_CLEARS_S) {
        s_healthy_since_s = now;
        if (s_rtc.st.link_restarts) {
            s_rtc.st.link_restarts = 0;
            state_seal();
        }
    }
    if (s_report_at_s != 0 && (int32_t)(now - s_report_at_s) >= 0) {
        s_report_at_s = 0;
        s_hooks.incident_changed();
    }
}

// Into the event record: every signal with an error, and the ones about the network
void health_signal(uint32_t signal, int32_t err, uint8_t nwk_status, uint16_t addr) {
    if (nwk_status != 0xFF) s_nwk_status = nwk_status;
    bool useful = err != ESP_OK;
    switch (signal) {
        case ESP_ZB_NLME_STATUS_INDICATION:
        case ESP_ZB_NWK_SIGNAL_NO_ACTIVE_LINKS_LEFT:
        case ESP_ZB_NWK_SIGNAL_PANID_CONFLICT_DETECTED:
        case ESP_ZB_ZDO_DEVICE_UNAVAILABLE:
        case ESP_ZB_ZDO_SIGNAL_LEAVE:
        case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
        case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        case ESP_ZB_BDB_SIGNAL_STEERING: useful = true; break;
        default: break;
    }
    if (!useful) return;
    event(EV_SIGNAL, (uint8_t)signal, addr, nwk_status != 0xFF ? nwk_status : (uint32_t)err);
}

void health_joined_changed(bool joined) {
    event(EV_JOINED, joined, 0, 0);
}

// -- SUPERVISOR --
extern char _text_start, _text_end;
#define STACK_FRAME_WORDS 32   // registers saved on the stack of a task that is not running

static bool in_flash_code(uint32_t a) {
    return a >= (uint32_t)(uintptr_t)&_text_start && a < (uint32_t)(uintptr_t)&_text_end;
}

// Where is the Zigbee task? Takes the first two saved registers (program counter and return
// address), then every word further up its stack that points into the code. Rough, but enough
// to find the place with addr2line.
static void read_trace(incident_t *inc) {
    TaskSnapshot_t snap;
    if (vTaskGetSnapshot(s_zb_task, &snap) != pdTRUE || !snap.pxTopOfStack) return;
    const uint32_t *p = (const uint32_t *)snap.pxTopOfStack;
    const uint32_t *end = (const uint32_t *)snap.pxEndOfStack;
    int n = 0;
    if (in_flash_code(p[0])) inc->trace[n++] = p[0];
    if (in_flash_code(p[1])) inc->trace[n++] = p[1];
    for (p += STACK_FRAME_WORDS; p < end && n < TRACE_LEN; p++) {
        if (in_flash_code(*p)) inc->trace[n++] = *p;
    }
}

// The Zigbee task has stopped. The incident goes to RTC memory only: it is written to flash
// after the restart.
static void stall_restart(void) {
    incident_t inc = {.boot = s_boot, .cause = CAUSE_FROZEN, .last_action = ACT_RESTART, .start_s = now_s()};
    read_trace(&inc);
    inc.rx_silence_s = clamp16(now_s() - s_rx_last_s);
    inc.radio_state = (uint8_t)esp_ieee802154_get_state();
    inc.nwk_status = s_nwk_status;
    inc.min_free_heap = esp_get_minimum_free_heap_size();
    event(EV_STALL, s_rtc.st.stall_restarts, 0, inc.trace[0]);

    for (int i = 0; i < STALL_SERVO_WAIT_S && !s_hooks.servo_idle(); i++) {
        esp_task_wdt_reset();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    s_rtc.st.pending = inc;
    s_rtc.st.pending_unsaved = 1;
    if (s_rtc.st.stall_restarts < STALL_RESTARTS_MAX) s_rtc.st.stall_restarts++;
    state_seal();
    safe_restart();
}

// Own task. tick_age = seconds since the last tick. life_age = seconds since the last tick or
// received frame: the Zigbee task counts as stopped only when both are missing.
static void supervisor_task(void *arg) {
    esp_task_wdt_add(NULL);
    uint32_t ticks = 0, rx = s_rx_frames, tick_age = 0, life_age = 0, healthy = 0;
    uint32_t limit = FIRST_TICK_S;
    while (1) {
        esp_task_wdt_reset();
        vTaskDelay(pdMS_TO_TICKS(1000));
        tick_age++;
        life_age++;
        if (s_ticks != ticks) {
            ticks = s_ticks;
            tick_age = life_age = 0;
            limit = STALL_S;
        }
        if (s_rx_frames != rx) {
            rx = s_rx_frames;
            life_age = 0;
        }

        if (life_age < TICK_LOST_S && ticks != 0) healthy++;
        if (healthy >= STALL_HEALTHY_S && s_rtc.st.stall_restarts && esp_zb_lock_acquire(pdMS_TO_TICKS(1000))) {
            s_rtc.st.stall_restarts = 0;
            state_seal();
            esp_zb_lock_release();
        }

        // The stack still gives its lock but the tick is gone: start the tick again
        if (ticks != 0 && tick_age > 0 && tick_age % TICK_LOST_S == 0 && esp_zb_lock_acquire(pdMS_TO_TICKS(1000))) {
            event(EV_TICK_LOST, 0, 0, 0);
            esp_zb_scheduler_alarm_cancel(tick_cb, 0);
            esp_zb_scheduler_alarm(tick_cb, 0, TICK_MS);
            esp_zb_lock_release();
        }

        // No fast restarts left: a Zigbee task that only spins is parked for the long wait, so
        // the other tasks can run
        if (life_age == limit && s_rtc.st.stall_restarts >= STALL_RESTARTS_MAX && s_ticks == ticks &&
            eTaskGetState(s_zb_task) == eReady) {
            vTaskSuspend(s_zb_task);
        }
        if (life_age >= (s_rtc.st.stall_restarts >= STALL_RESTARTS_MAX ? STALL_SLOW_S : limit)) stall_restart();
    }
}

// ESP-IDF calls this from the interrupt of the task watchdog, before it restarts the device.
// The event gets the time of the last received frame.
void IRAM_ATTR esp_task_wdt_isr_user_handler(void) {
    portENTER_CRITICAL_ISR(&s_mux);
    put_event(EV_TASK_WDT, 0, 0, 0, s_rx_last_s);
    portEXIT_CRITICAL_ISR(&s_mux);
}

void health_init(const health_hooks_t *hooks, uint8_t reset_reason, uint16_t boot_count) {
    s_hooks = *hooks;
    s_boot = boot_count;
    // RTC memory: empty after a power cut, or not from this firmware, or damaged
    bool memory_lost = false;
    if (s_rtc.magic != RTC_MAGIC || s_rtc.size != sizeof(s_rtc)) {
        memory_lost = true;
        memset(&s_rtc, 0, sizeof(s_rtc));
        s_rtc.magic = RTC_MAGIC;
        s_rtc.size = sizeof(s_rtc);
        s_rtc.st.day_start_s = now_s();
        state_seal();
    } else if (s_rtc.state_check != (check8(&s_rtc.st, sizeof(s_rtc.st)) | 0xA500u)) {
        memory_lost = true;
        memset(&s_rtc.st, 0, sizeof(s_rtc.st));
        s_rtc.st.day_start_s = now_s();
        state_seal();
    }

    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u16(h, "count", &s_count);
        nvs_close(h);
    }
    load_incident(s_count, &s_last);

    uint32_t now = now_s();
    event(EV_BOOT, reset_reason, 0, 0);
    s_boot_s = now;
    s_rx_last_s = now;
    s_contact_s = s_healthy_since_s = s_opened_s = s_probe_next_s = now;

    incident_t *open = &s_rtc.st.open;
    if (open->number > s_count) s_count = open->number;

    // What went on before the memory was lost is over: close the incidents left open in flash
    if (memory_lost) {
        for (int k = 0; k < INCIDENTS_KEPT && k < s_count; k++) {
            incident_t old;
            if (!load_incident(s_count - k, &old) || old.closed) continue;
            old.closed = 1;
            old.last_action = ACT_POWER;
            old.action_to_end_s = 0;
            old.reset_reason = reset_reason;
            save_incident(&old, true);
            if (old.number == s_last.number) set_last(&old);
        }
    }

    // An incident that goes on across this restart
    if (open->number != 0) {
        set_last(open);
        s_open_saved = open->last_action == ACT_RESTART || open->duration_s != 0;
    }

    // A frozen incident from before the restart, or a restart that was not asked for, becomes
    // the last incident. After a brownout the write to flash waits for BROWNOUT_SAVE_S.
    bool crashed = reset_reason == ESP_RST_PANIC || reset_reason == ESP_RST_INT_WDT || reset_reason == ESP_RST_TASK_WDT ||
                   reset_reason == ESP_RST_WDT || reset_reason == ESP_RST_BROWNOUT || reset_reason == ESP_RST_CPU_LOCKUP ||
                   reset_reason == ESP_RST_PWR_GLITCH;
    if (s_rtc.st.pending_unsaved || crashed) {
        incident_t *inc = &s_rtc.st.pending;
        if (crashed && (!s_rtc.st.pending_unsaved || inc->cause != CAUSE_FROZEN)) {
            uint16_t reused = s_rtc.st.pending_unsaved ? inc->number : 0;
            memset(inc, 0, sizeof(*inc));
            inc->number = reused;
            inc->boot = boot_count;
            inc->cause = CAUSE_RESET;
            inc->nwk_status = 0xFF;
            inc->start_s = now;
        }
        if (crashed || inc->cause == CAUSE_FROZEN) inc->reset_reason = reset_reason;
        inc->closed = 1;
        if (inc->number == 0) inc->number = next_number();
        else if (inc->number > s_count) s_count = inc->number;
        set_last(inc);
        s_rtc.st.pending_unsaved = reset_reason == ESP_RST_BROWNOUT;
        if (!s_rtc.st.pending_unsaved) save_incident(inc, false);
    }
    state_seal();
}

void health_zigbee_started(void) {
    s_zb_task = xTaskGetCurrentTaskHandle();
    s_rx_last_s = now_s();
    if (esp_zb_mac_raw_frame_handler_register(rx_handler) != ESP_OK) ESP_LOGE(TAG, "Received frames can't be counted");
    s_probe_next_s = now_s() + 20;
    esp_zb_scheduler_alarm(tick_cb, 0, TICK_MS);
    xTaskCreate(supervisor_task, "supervisor", 3072, NULL, SUPERVISOR_PRIORITY, NULL);
}

// Test builds only, USB command "test <what>": d = radio deaf, r = no answer from the
// coordinator, f = Zigbee task blocked, s = Zigbee task spinning, crash, ok = back to normal
#ifdef SERVO_TEST_HOOKS
void health_test(const char *what) {
    if (strcmp(what, "crash") == 0) abort();
    s_test = strcmp(what, "ok") == 0 ? 0 : what[0];
}
#endif
