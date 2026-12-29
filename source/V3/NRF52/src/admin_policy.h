#ifndef TS_ADMIN_POLICY_H
#define TS_ADMIN_POLICY_H
#include "pairing_policy.h"
#define TS_ADMIN_ID 3
#define TS_LOCAL_ID_COUNT 4
#define TS_ADMIN_KEY_SIZE 16
#define TS_ADMIN_NONCE_SIZE 16
#define TS_ADMIN_PROOF_SIZE 16
#define TS_ADMIN_MAX_CMD 16
enum ts_admin_opcode { TS_ADMIN_VIBRATION=1, TS_ADMIN_PAIR=2, TS_ADMIN_DISCOVER=3, TS_ADMIN_CLEAR_PAIR=4 };
enum ts_admin_result { TS_ADMIN_IDLE=0, TS_ADMIN_QUEUED=1, TS_ADMIN_OK=2, TS_ADMIN_REJECTED=3, TS_ADMIN_BUSY=4, TS_ADMIN_STORAGE_ERROR=5 };
struct ts_admin_command {
	enum ts_admin_opcode op;
	uint8_t vibration;
	struct ts_peer vest, headset;
};
/* Small management command whitelist. No motor or EMS output commands. */
static inline bool ts_admin_parse(const uint8_t *data, size_t len, struct ts_admin_command *out)
{
	if (!data || len == 0 || len > TS_ADMIN_MAX_CMD) return false;
	struct ts_admin_command cmd = { .op = data[0] };
	switch (cmd.op) {
	case TS_ADMIN_VIBRATION:
		if (len != 2 || data[1] > 100) return false;
		cmd.vibration = data[1];
		break;
	case TS_ADMIN_PAIR:
		if (len != 1 + TS_PAIR_BLOB_SIZE || !ts_pair_decode(data+1, TS_PAIR_BLOB_SIZE, &cmd.vest, &cmd.headset)) return false;
		break;
	case TS_ADMIN_DISCOVER:
	case TS_ADMIN_CLEAR_PAIR:
		if (len != 1) return false;
		break;
	default: return false;
	}
	*out = cmd;
	return true;
}
static inline bool ts_admin_proof_equal(const uint8_t *a, const uint8_t *b)
{
	volatile uint8_t diff=0;
	for (unsigned i=0;i<TS_ADMIN_PROOF_SIZE;i++) diff |= a[i]^b[i];
	return diff==0;
}
static inline void ts_admin_peer_bytes(uint8_t out[7],const struct ts_peer *peer)
{
	out[0]=peer->type;
	memcpy(out+1,peer->bytes,6);
}
#endif
