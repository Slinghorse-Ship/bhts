#ifndef TS_X40_MOTOR_QUEUE_H
#define TS_X40_MOTOR_QUEUE_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

/* A bounded two-track approximation: exact intensity levels when there are
 * <= 2 distinct nonzero levels; quantize additional levels by weighted error.
 * Native TrueGear commands have a shared intensity for a selected bitmask.
 * Keep packets separated by the 150ms interval verified on an ME01 bench. */
#define TS_X40_MOTORS 40
#define TS_X40_INPUT_BYTES 20
#define TS_X40_GROUP_SPACING_MS 150U
#define TS_X40_MAX_FRAME_AGE_MS 300U
#define TS_X40_SINGLE_DURATION_MS 150U
#define TS_X40_GROUP_DURATION_MS 200U
struct ts_x40_group { uint8_t level; uint16_t masks[4]; };
struct ts_x40_plan { struct ts_x40_group groups[2]; uint8_t count; };
struct ts_x40_queue {
	uint8_t levels[TS_X40_MOTORS];
	uint32_t generation, epoch, updated;
	uint8_t next;
	bool pending;
};
struct ts_x40_snapshot {
	struct ts_x40_group group;
	uint32_t generation, epoch;
	uint8_t next, count;
};
static inline bool ts_x40_decode(const uint8_t *raw, size_t len, uint8_t levels[TS_X40_MOTORS])
{
	if (!raw || len == 0 || len > TS_X40_INPUT_BYTES) return false;
	memset(levels, 0, TS_X40_MOTORS);
	for (size_t i = 0; i < len; ++i) {
		levels[i*2] = ((raw[i] >> 4) * 100U) / 15U;
		levels[i*2 + 1] = ((raw[i] & 15U) * 100U) / 15U;
	}
	return true;
}
static inline bool ts_x40_nonzero(const uint8_t levels[TS_X40_MOTORS])
{
	for (unsigned i=0;i<TS_X40_MOTORS;++i) if(levels[i]) return true;
	return false;
}
static inline uint32_t ts_x40_sse(uint32_t n,uint32_t sum,uint32_t sq,uint32_t mean)
{
	return sq + n*mean*mean - 2*mean*sum;
}
static inline struct ts_x40_plan ts_x40_plan(const uint8_t levels[TS_X40_MOTORS])
{
	static const uint16_t mask[10] = {0x8000,0x0400,0x4000,0x0200,0x2000,0x0100,0x1000,0x0080,0x0800,0x0040};
	unsigned hist[101] = {0};
	uint32_t total=0,sum=0,sq=0;
	for(unsigned i=0;i<TS_X40_MOTORS;i++){
		unsigned v=levels[i] <= 100 ? levels[i] : 100;
		if(v){hist[v]++;total++;sum+=v;sq+=v*v;}
	}
	struct ts_x40_plan plan={.count=1};
	if(!total) return plan;
	unsigned split=100, low=0, high=(sum+total/2)/total;
	uint32_t best=ts_x40_sse(total,sum,sq,high), n=0,s=0,q=0;
	for(unsigned i=1;i<100;i++){
		n+=hist[i];s+=i*hist[i];q+=i*i*hist[i];
		if(!n || n==total || !hist[i]) continue;
		unsigned a=(s+n/2)/n, b=(sum-s+(total-n)/2)/(total-n);
		uint32_t cost=ts_x40_sse(n,s,q,a)+ts_x40_sse(total-n,sum-s,sq-q,b);
		if(cost<best){best=cost;split=i;low=a;high=b;plan.count=2;}
	}
	plan.groups[0].level=(uint8_t)high;
	plan.groups[1].level=(uint8_t)low;
	for(unsigned i=0;i<TS_X40_MOTORS;i++){
		unsigned v=levels[i] <= 100 ? levels[i] : 100;
		if(!v) continue;
		unsigned g=(plan.count==2 && v<=split)?1:0;
		plan.groups[g].masks[i/10] |= mask[i%10];
	}
	return plan;
}
static inline void ts_x40_publish(struct ts_x40_queue *q,const uint8_t levels[TS_X40_MOTORS],uint32_t now)
{
	bool changed=memcmp(q->levels,levels,TS_X40_MOTORS)!=0;
	if(changed){memcpy(q->levels,levels,TS_X40_MOTORS);q->generation++;q->next=0;q->pending=true;}
	else if(!q->pending && ts_x40_nonzero(levels)){q->generation++;q->next=0;q->pending=true;}
	q->updated=now;
}
static inline void ts_x40_reset(struct ts_x40_queue *q)
{
	uint32_t epoch=q->epoch+1, generation=q->generation+1;
	memset(q,0,sizeof(*q));q->epoch=epoch;q->generation=generation;
}
static inline void ts_x40_stop(struct ts_x40_queue *q,uint32_t now)
{
	ts_x40_reset(q);
	q->pending=true;q->updated=now;
}
static inline bool ts_x40_snapshot(struct ts_x40_queue *q,uint32_t now,struct ts_x40_snapshot *out)
{
	if(!q->pending) return false;
	/* Do not replay old, nonzero effects after transport congestion. */
	if(ts_x40_nonzero(q->levels) && now-q->updated > TS_X40_MAX_FRAME_AGE_MS){
		q->pending=false;q->next=0;return false;
	}
	struct ts_x40_plan plan=ts_x40_plan(q->levels);
	if(q->next>=plan.count){q->pending=false;q->next=0;return false;}
	*out=(struct ts_x40_snapshot){.group=plan.groups[q->next],.generation=q->generation,
		.epoch=q->epoch,.next=q->next,.count=plan.count};
	return true;
}
static inline bool ts_x40_current(const struct ts_x40_queue *q,const struct ts_x40_snapshot *s)
{
	return q->pending && q->epoch==s->epoch && q->generation==s->generation && q->next==s->next;
}
static inline void ts_x40_complete(struct ts_x40_queue *q,const struct ts_x40_snapshot *s,bool enqueued)
{
	/* A newer frame, including a zero, wins over an older in-flight frame. */
	if(!enqueued || !ts_x40_current(q,s)) return;
	if(++q->next>=s->count){q->next=0;q->pending=false;}
}
static inline void ts_x40_encode(const struct ts_x40_snapshot *s,uint8_t scale,uint8_t frame[20])
{
	if(scale>100) scale=100;
	uint16_t duration=s->count>1 ? TS_X40_GROUP_DURATION_MS : TS_X40_SINGLE_DURATION_MS;
	uint8_t level=(uint8_t)((s->group.level*(uint32_t)scale*127U)/10000U);
	memset(frame,0,20);
	frame[0]=0x68;frame[1]=0x68;frame[2]=1;frame[3]=1;
	frame[7]=(uint8_t)(duration>>8);frame[8]=(uint8_t)duration;
	frame[9]=level;frame[10]=level;
	for(unsigned i=0;i<4;i++){uint16_t m=level? s->group.masks[i]:0;frame[11+2*i]=(uint8_t)(m>>8);frame[12+2*i]=(uint8_t)m;}
	frame[19]=0x16;
}
#endif
