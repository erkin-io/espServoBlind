// Connection check: watches the contact with the coordinator and the Zigbee task, tries to get
// back by itself, and keeps a record of what happened. See health.c.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define HEALTH_TEXT_MAX 60   // longest "last incident" text, without the end of the string

// What this module needs from the rest of the firmware
typedef struct {
    bool (*can_restart)(void);       // nothing is going on that a restart would break
    bool (*servo_idle)(void);        // PWM off and no move running
    void (*servo_safe_stop)(void);   // PWM off now, called right before a restart
    bool (*network_joined)(void);
    void (*incident_changed)(void);  // the count or the text is new: report them
} health_hooks_t;

// At boot, after NVS is ready
void health_init(const health_hooks_t *hooks, uint8_t reset_reason, uint16_t boot_count);
// In the Zigbee task, right before its main loop
void health_zigbee_started(void);

// Call these in the Zigbee task.
// The coordinator has answered a request (any request, not only the probe of this module)
void health_contact(void);
// Every signal of the stack; nwk_status 0xFF = the signal has none
void health_signal(uint32_t signal, int32_t err, uint8_t nwk_status, uint16_t addr);
void health_joined_changed(bool joined);

uint16_t health_incident_count(void);
void health_last_incident(char out[HEALTH_TEXT_MAX + 1]);
// Prints the saved incidents and the event record, one "L ..." line each, ended by "L end"
void health_print(void (*print)(const char *line));

// Test builds only
#ifdef SERVO_TEST_HOOKS
void health_test(const char *what);
#endif
