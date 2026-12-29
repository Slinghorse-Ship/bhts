#include <assert.h>
#include <stdio.h>
#include "../src/pairing_policy.h"

int main(void)
{
	struct ts_peer v1, v2, q1, q2, tmp, d1, d2;
	assert(ts_peer_parse("P:12:34:56:78:9A:BC", &v1));
	assert(ts_peer_parse("P:12:34:56:78:9A:BD", &v2));
	assert(ts_peer_parse("R:C2:11:22:33:44:55", &q1));
	assert(ts_peer_parse("R:C2:11:22:33:44:56", &q2));
	assert(v1.bytes[0] == 0xbc && v1.bytes[5] == 0x12);
	assert(ts_peer_matches(&v1, &v1) && ts_peer_matches(&q1, &q1));
	assert(!ts_peer_matches(&v1, &v2) && !ts_peer_matches(&q1, &q2));
	assert(!ts_peer_matches(&v1, &q1) && !ts_peer_matches(&v2, &q2));
	assert(ts_peer_parse("P:C2:11:22:33:44:55", &tmp));
	assert(!ts_peer_matches(&tmp, &q1)); /* same bytes, other address type */
	const char *bad[] = {
		"", "P:", "X:12:34:56:78:9A:BC", "P:12:34:56:78:9A:BC:",
		"P:12:34:56:78:9A:B", "P:12:34:56:78:9A:BX", "P:12-34-56-78-9A-BC",
		"P:00:00:00:00:00:00", "P:FF:FF:FF:FF:FF:FF",
		"R:42:11:22:33:44:55", "R:02:11:22:33:44:55",
		"R:C0:00:00:00:00:00", "R:FF:FF:FF:FF:FF:FF",
		"p:12:34:56:78:9A:BC", "R:82:11:22:33:44:55"
	};
	for (unsigned i = 0; i < sizeof(bad) / sizeof(*bad); i++) {
		assert(!ts_peer_parse(bad[i], &tmp));
	}
	uint8_t a[TS_PAIR_BLOB_SIZE], b[TS_PAIR_BLOB_SIZE];
	assert(ts_pair_encode(&v1, &q1, a));
	assert(ts_pair_encode(&v2, &q2, b));
	assert(!ts_pair_encode(&q1, &q1, b));
	assert(ts_pair_decode(a, sizeof(a), &d1, &d2));
	assert(ts_peer_matches(&d1, &v1) && ts_peer_matches(&d2, &q1));
	assert(!ts_peer_matches(&d1, &v2) && !ts_peer_matches(&d2, &q2));
	assert(ts_pair_decode(b, sizeof(b), &d1, &d2));
	assert(ts_peer_matches(&d1, &v2) && ts_peer_matches(&d2, &q2));
	assert(!ts_peer_matches(&d1, &v1) && !ts_peer_matches(&d2, &q1));
	for (unsigned i = 0; i < sizeof(a); i++)
		assert(!ts_pair_decode(a, i, &d1, &d2));
	a[0] = 2;
	assert(!ts_pair_decode(a, sizeof(a), &d1, &d2));
	a[0] = 1; a[1] = 2;
	assert(!ts_pair_decode(a, sizeof(a), &d1, &d2));
	assert(ts_pair_encode(&v1, &q1, a));
	memcpy(a + 8, a + 1, 7);
	assert(!ts_pair_decode(a, sizeof(a), &d1, &d2));
	puts("pairing policy: all assertions passed (two sets, type, malformed, persistence, no fallback)");
}
