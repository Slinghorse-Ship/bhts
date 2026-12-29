#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../src/x40_telemetry.h"

static void put_mv(uint8_t *p, unsigned off, uint16_t mv)
{
	p[off] = (uint8_t)(mv >> 8);
	p[off + 1] = (uint8_t)mv;
}

int main(void)
{
	struct ts_battery_state state = {0};
	for (unsigned id = 0; id < TS_TELEMETRY_IDS; id++) {
		assert(!state.sample[id].valid);
		assert(ts_battery_report(&state.sample[id]) == 50);
	}
	uint8_t frame[20] = {0x68, 0x68, 1, 0x81};
	put_mv(frame, 9, 3725);  /* vest 50 percent */
	frame[11] = 1; put_mv(frame, 13, 4150); /* left 100 */
	frame[15] = 1; put_mv(frame, 17, 3470); /* right 20 */
	assert(ts_battery_from_status(&state, frame, sizeof(frame)) == 7);
	assert(state.sample[0].valid && state.sample[0].percent == 50);
	assert(state.sample[1].valid && state.sample[1].percent == 100);
	assert(state.sample[2].valid && state.sample[2].percent == 20);
	assert(ts_battery_from_status(&state, frame, sizeof(frame)) == 0);
	/* Changing one role must not change its neighbor's data. */
	put_mv(frame, 9, 3980);
	assert(ts_battery_from_status(&state, frame, sizeof(frame)) == 1);
	assert(state.sample[0].percent == 80 && state.sample[1].percent == 100 && state.sample[2].percent == 20);
	/* An absent sleeve is unknown, not a copy of the vest. */
	frame[11] = 0;
	assert(ts_battery_from_status(&state, frame, sizeof(frame)) == 2);
	assert(!state.sample[1].valid && state.sample[0].valid);
	assert(ts_battery_report(&state.sample[1]) == 50);
	/* Garbage, truncation and bad header do not overwrite measured telemetry. */
	put_mv(frame, 9, 0);
	assert(ts_battery_from_status(&state, frame, sizeof(frame)) == 0);
	assert(state.sample[0].percent == 80);
	frame[0] = 0;
	assert(ts_battery_from_status(&state, frame, sizeof(frame)) == 0);
	assert(ts_battery_from_status(&state, frame, 19) == 0);
	assert(ts_battery_from_status(&state, NULL, 20) == 0);
	uint8_t pct;
	assert(ts_voltage_pct(3300,&pct) && pct == 0);
	assert(ts_voltage_pct(4150,&pct) && pct == 100);
	assert(!ts_voltage_pct(0,&pct) && !ts_voltage_pct(65000,&pct));
	/* Commissioning stays possible without physical vest; locked advertising
	 * requires it, and unconfigured devices never announce a live X40. */
	assert(!ts_host_available(false,false,false));
	assert(!ts_host_available(false,false,true));
	assert(ts_host_available(false,true,false));
	assert(ts_host_available(false,true,true));
	assert(!ts_host_available(true,true,true));
	assert(!ts_host_available(true,true,false));
	assert(!ts_host_available(true,false,false));
	assert(ts_host_available(true,false,true));
	puts("PASS: role-isolated telemetry, validity, malformed frames, battery clamping, operational availability.");
}
