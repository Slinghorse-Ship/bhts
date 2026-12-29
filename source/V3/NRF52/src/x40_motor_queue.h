#ifndef TS_X40_MOTOR_QUEUE_H
#define TS_X40_MOTOR_QUEUE_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

/* One vibration batch carries up to six complete 20-byte tracks. Bench
 * verification on ME01 established 40/60/120-byte single BLE writes; use only
 * whole frames and the negotiated payload capacity. Do not copy SDK binaries. */
#define TS_X40_MOTORS 40
#define TS_X40_INPUT_BYTES 20
#define TS_X40_MAX_GROUPS 6U
#define TS_X40_MAX_BATCH_BYTES (20U * TS_X40_MAX_GROUPS)
#define TS_X40_EFFECT_SPACING_MS 150U
#define TS_X40_MAX_FRAME_AGE_MS 300U
#define TS_X40_DURATION_MS 150U
struct ts_x40_group { uint8_t level; uint16_t masks[4]; };
struct ts_x40_plan { struct ts_x40_group groups[TS_X40_MAX_GROUPS]; uint8_t count; };
struct ts_x40_queue {
	uint8_t levels[TS_X40_MOTORS];
	uint32_t generation, epoch, updated;
	bool pending;
};
struct ts_x40_snapshot {
	uint8_t levels[TS_X40_MOTORS];
	uint32_t generation, epoch;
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
static inline uint8_t ts_x40_capacity(uint16_t mtu)
{
	if(mtu<23) return 0;
	unsigned count=(mtu-3U)/20U;
	return (uint8_t)(count>TS_X40_MAX_GROUPS?TS_X40_MAX_GROUPS:count);
}
static inline struct ts_x40_plan ts_x40_plan(const uint8_t levels[TS_X40_MOTORS],uint8_t capacity)
{
	static const uint16_t mask[10] = {0x8000,0x0400,0x4000,0x0200,0x2000,0x0100,0x1000,0x0080,0x0800,0x0040};
	struct ts_x40_plan plan={0};
	if(!capacity) return plan;
	if(capacity>TS_X40_MAX_GROUPS) capacity=TS_X40_MAX_GROUPS;
	uint8_t hist[101]={0},value[TS_X40_MOTORS+1]={0},bound[TS_X40_MAX_GROUPS]={0};
	uint16_t n[TS_X40_MOTORS+1]={0};
	uint32_t sum[TS_X40_MOTORS+1]={0},sq[TS_X40_MOTORS+1]={0};
	unsigned distinct=0;
	for(unsigned i=0;i<TS_X40_MOTORS;i++){
		unsigned v=levels[i] <= 100 ? levels[i] : 100;
		if(v) hist[v]++;
	}
	for(unsigned v=1;v<=100;v++) if(hist[v]){
		++distinct;value[distinct]=(uint8_t)v;
		n[distinct]=n[distinct-1]+hist[v];
		sum[distinct]=sum[distinct-1]+v*hist[v];
		sq[distinct]=sq[distinct-1]+v*v*hist[v];
	}
	if(!distinct){plan.count=1;return plan;}
	plan.count=(uint8_t)(distinct<capacity?distinct:capacity);
	if(plan.count==1) {
		/* Preserve legacy strongest-level fallback when MTU fits one track. */
		bound[0]=100;plan.groups[0].level=value[distinct];
	} else if(distinct<=capacity){
		/* No quantization: each distinct nonzero input intensity is separate. */
		for(unsigned i=0;i<distinct;i++){
			bound[i]=value[i+1];plan.groups[i].level=value[i+1];
		}
	} else {
		/* Optimal contiguous weighted least-squared-error quantization.
		 * Prefix stats allow constant-cost scoring of each possible interval.
		 * Memory bounded by forty motors and six output tracks. */
		uint32_t prev[TS_X40_MOTORS+1],cur[TS_X40_MOTORS+1];
		uint8_t parent[TS_X40_MAX_GROUPS+1][TS_X40_MOTORS+1]={{0}};
		for(unsigned i=0;i<=TS_X40_MOTORS;i++) prev[i]=UINT32_MAX;
		prev[0]=0;
		for(unsigned k=1;k<=plan.count;k++){
			for(unsigned j=0;j<=TS_X40_MOTORS;j++) cur[j]=UINT32_MAX;
			for(unsigned j=k;j<=distinct;j++) for(unsigned i=k-1;i<j;i++){
				if(prev[i]==UINT32_MAX) continue;
				uint32_t cnt=n[j]-n[i],tot=sum[j]-sum[i],mean=(tot+cnt/2)/cnt;
				uint32_t cost=prev[i]+ts_x40_sse(cnt,tot,sq[j]-sq[i],mean);
				if(cost<cur[j]){cur[j]=cost;parent[k][j]=(uint8_t)i;}
			}
			memcpy(prev,cur,sizeof(prev));
		}
		unsigned end=distinct;
		for(unsigned k=plan.count;k>0;k--){
			unsigned start=parent[k][end];
			uint32_t cnt=n[end]-n[start],tot=sum[end]-sum[start];
			bound[k-1]=value[end];plan.groups[k-1].level=(uint8_t)((tot+cnt/2)/cnt);
			end=start;
		}
	}
	for(unsigned i=0;i<TS_X40_MOTORS;i++){
		unsigned v=levels[i] <= 100 ? levels[i] : 100;
		if(!v) continue;
		unsigned g=0;while(g+1<plan.count && v>bound[g]) g++;
		plan.groups[g].masks[i/10] |= mask[i%10];
	}
	/* Strongest group first in the single write; no artificial start delay. */
	for(unsigned i=0;i<plan.count/2;i++){
		struct ts_x40_group tmp=plan.groups[i];plan.groups[i]=plan.groups[plan.count-1-i];plan.groups[plan.count-1-i]=tmp;
	}
	return plan;
}
static inline void ts_x40_publish(struct ts_x40_queue *q,const uint8_t levels[TS_X40_MOTORS],uint32_t now)
{
	bool changed=memcmp(q->levels,levels,TS_X40_MOTORS)!=0;
	if(changed){memcpy(q->levels,levels,TS_X40_MOTORS);q->generation++;q->pending=true;}
	else if(!q->pending && ts_x40_nonzero(levels)){q->generation++;q->pending=true;}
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
	if(ts_x40_nonzero(q->levels) && now-q->updated > TS_X40_MAX_FRAME_AGE_MS){q->pending=false;return false;}
	memcpy(out->levels,q->levels,TS_X40_MOTORS);
	out->generation=q->generation;out->epoch=q->epoch;
	return true;
}
static inline bool ts_x40_current(const struct ts_x40_queue *q,const struct ts_x40_snapshot *s)
{
	return q->pending && q->epoch==s->epoch && q->generation==s->generation;
}
static inline void ts_x40_complete(struct ts_x40_queue *q,const struct ts_x40_snapshot *s,bool enqueued)
{
	if(!enqueued || !ts_x40_current(q,s)) return;
	q->pending=false;
}
static inline void ts_x40_encode_group(const struct ts_x40_group *g,uint8_t scale,uint8_t frame[20])
{
	if(scale>100) scale=100;
	uint8_t level=(uint8_t)((g->level*(uint32_t)scale*127U)/10000U);
	memset(frame,0,20);
	frame[0]=0x68;frame[1]=0x68;frame[2]=1;frame[3]=1;
	frame[7]=(uint8_t)(TS_X40_DURATION_MS>>8);frame[8]=(uint8_t)TS_X40_DURATION_MS;
	frame[9]=level;frame[10]=level;
	for(unsigned i=0;i<4;i++){uint16_t m=level? g->masks[i]:0;frame[11+2*i]=(uint8_t)(m>>8);frame[12+2*i]=(uint8_t)m;}
	frame[19]=0x16;
}
static inline size_t ts_x40_encode_batch(const struct ts_x40_snapshot *s,uint8_t scale,uint16_t mtu,uint8_t frame[TS_X40_MAX_BATCH_BYTES])
{
	struct ts_x40_plan plan=ts_x40_plan(s->levels,ts_x40_capacity(mtu));
	if(!plan.count) return 0;
	/* No unnecessary multi-track zero packets when scale is disabled. */
	if(!scale) plan.count=1;
	for(unsigned i=0;i<plan.count;i++) ts_x40_encode_group(&plan.groups[i],scale,frame+20*i);
	return (size_t)plan.count*20U;
}
#endif
