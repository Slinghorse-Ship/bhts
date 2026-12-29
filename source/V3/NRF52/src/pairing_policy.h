#ifndef TS_PAIRING_POLICY_H
#define TS_PAIRING_POLICY_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* Bluetooth address bytes in controller (little-endian) order. */
struct ts_peer { uint8_t type; uint8_t bytes[6]; };

static inline int ts_hex(char c)
{
	if (c >= '0' && c <= '9') return c - '0';
	if (c >= 'a' && c <= 'f') return c - 'a' + 10;
	if (c >= 'A' && c <= 'F') return c - 'A' + 10;
	return -1;
}

static inline bool ts_peer_valid(const struct ts_peer *p)
{
	bool zero = true, ones = true;
	for (unsigned i = 0; i < 6; i++) {
		zero &= p->bytes[i] == 0;
		ones &= p->bytes[i] == 255;
	}
	if (zero || ones) return false;
	/* Public or static random only, never pin a rotating/private address. */
	if (p->type == 0) return true;
	if (p->type != 1 || (p->bytes[5] & 0xc0) != 0xc0) return false;
	bool random_zero = (p->bytes[5] & 0x3f) == 0;
	bool random_ones = (p->bytes[5] & 0x3f) == 0x3f;
	for (unsigned i = 0; i < 5; i++) {
		random_zero &= p->bytes[i] == 0;
		random_ones &= p->bytes[i] == 255;
	}
	return !random_zero && !random_ones;
}

static inline bool ts_peer_parse(const char *text, struct ts_peer *out)
{
	if (!text || strlen(text) != 19 || text[1] != ':') return false;
	struct ts_peer p = {0};
	if (text[0] == 'P') p.type = 0;
	else if (text[0] == 'R') p.type = 1;
	else return false;
	for (unsigned i = 0; i < 6; i++) {
		unsigned j = 2 + i * 3;
		int hi = ts_hex(text[j]), lo = ts_hex(text[j + 1]);
		if (hi < 0 || lo < 0 || (i < 5 && text[j + 2] != ':')) return false;
		p.bytes[5 - i] = (uint8_t)((hi << 4) | lo);
	}
	if (!ts_peer_valid(&p)) return false;
	*out = p;
	return true;
}

static inline bool ts_peer_matches(const struct ts_peer *expected, const struct ts_peer *actual)
{
	return ts_peer_valid(expected) && ts_peer_valid(actual) &&
	       expected->type == actual->type &&
	       memcmp(expected->bytes, actual->bytes, sizeof(expected->bytes)) == 0;
}
/* Durable record: version, address type and 6 bytes for each peer. */
#define TS_PAIR_BLOB_SIZE 15
static inline bool ts_pair_encode(const struct ts_peer *vest, const struct ts_peer *headset,
				  uint8_t out[TS_PAIR_BLOB_SIZE])
{
	if (!ts_peer_valid(vest) || !ts_peer_valid(headset) || ts_peer_matches(vest, headset))
		return false;
	out[0] = 1;
	out[1] = vest->type;
	memcpy(out + 2, vest->bytes, 6);
	out[8] = headset->type;
	memcpy(out + 9, headset->bytes, 6);
	return true;
}

static inline bool ts_pair_decode(const uint8_t *blob, unsigned len,
				  struct ts_peer *vest, struct ts_peer *headset)
{
	if (len != TS_PAIR_BLOB_SIZE || blob[0] != 1) return false;
	struct ts_peer v = { .type = blob[1] };
	struct ts_peer h = { .type = blob[8] };
	memcpy(v.bytes, blob + 2, 6);
	memcpy(h.bytes, blob + 9, 6);
	if (!ts_peer_valid(&v) || !ts_peer_valid(&h) || ts_peer_matches(&v, &h)) return false;
	*vest = v;
	*headset = h;
	return true;
}
#endif
