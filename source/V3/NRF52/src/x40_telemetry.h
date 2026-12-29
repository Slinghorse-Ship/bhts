#ifndef TS_X40_TELEMETRY_H
#define TS_X40_TELEMETRY_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#define TS_TELEMETRY_IDS 3
#define TS_BATTERY_UNKNOWN_FALLBACK 50U

/* Existing TrueGear status-frame format: vest and optional left/right sleeves.
 * The bridge's voltage-to-percentage estimate is not a calibrated cell gauge.
 * Keep an explicit validity flag. A non-null fallback is required by some
 * bHaptics clients, but must never be treated as measured telemetry. */
struct ts_battery_sample {
	uint8_t percent;
	bool valid;
};

struct ts_battery_state {
	struct ts_battery_sample sample[TS_TELEMETRY_IDS];
};

static inline uint8_t ts_battery_report(const struct ts_battery_sample *s)
{
	return s->valid ? s->percent : TS_BATTERY_UNKNOWN_FALLBACK;
}

static inline bool ts_voltage_pct(uint16_t mv, uint8_t *pct)
{
	/* A disconnected/garbled field must not masquerade as a full/empty cell. */
	if (mv < 2500 || mv > 4500) return false;
	if (mv >= 4150) *pct = 100;
	else if (mv <= 3300) *pct = 0;
	else *pct = (uint8_t)(((unsigned)(mv - 3300) * 100U) / 850U);
	return true;
}

static inline uint8_t ts_battery_set(struct ts_battery_state *state, unsigned id,
				    bool present, uint16_t mv)
{
	struct ts_battery_sample old = state->sample[id];
	struct ts_battery_sample next = {0, false};
	if (present) {
		uint8_t pct;
		/* Preserve the last known reading on a malformed voltage sample. */
		if (!ts_voltage_pct(mv, &pct)) return 0;
		next = (struct ts_battery_sample){pct, true};
	}
	state->sample[id] = next;
	return (old.valid != next.valid || (next.valid && old.percent != next.percent))
		? (uint8_t)(1U << id) : 0;
}

/* Return a bit mask of changed roles. Do not invent a status request command. */
static inline uint8_t ts_battery_from_status(struct ts_battery_state *state,
					     const uint8_t *data, size_t len)
{
	if (!data || len != 20 || data[0] != 0x68 || data[1] != 0x68 ||
	    data[3] != 0x81) return 0;
	uint16_t vest = (uint16_t)(((uint16_t)data[9] << 8) | data[10]);
	uint16_t left = (uint16_t)(((uint16_t)data[13] << 8) | data[14]);
	uint16_t right = (uint16_t)(((uint16_t)data[17] << 8) | data[18]);
	uint8_t changed = ts_battery_set(state, 0, true, vest);
	/* Treat explicitly absent sleeves as unknown, not as the vest battery. */
	if (data[11] <= 1) changed |= ts_battery_set(state, 1, data[11] == 1, left);
	if (data[15] <= 1) changed |= ts_battery_set(state, 2, data[15] == 1, right);
	return changed;
}

static inline bool ts_host_available(bool pinned, bool enrollment, bool vest_ready)
{
	/* Enrollment is deliberately output-blocked; an operational virtual X40
	 * must not claim to be online until its pinned physical vest is ready. */
	return (!pinned && enrollment) || (pinned && !enrollment && vest_ready);
}

#endif
