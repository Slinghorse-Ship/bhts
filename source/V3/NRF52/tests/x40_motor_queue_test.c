#include <assert.h>
#include <stdio.h>
#include "../src/x40_motor_queue.h"
static void check_masks(const struct ts_x40_plan *p)
{
	for(unsigned i=0;i<4;i++){
		uint16_t all=0;
		for(unsigned j=0;j<p->count;j++){assert(!(all&p->groups[j].masks[i]));all|=p->groups[j].masks[i];}
		assert(all==0xffc0);
	}
}
int main(void)
{
	uint8_t levels[40]={0},raw[20]={0},frame[TS_X40_MAX_BATCH_BYTES];
	raw[0]=0xf1;raw[19]=0x07;
	assert(ts_x40_decode(raw,20,levels));assert(levels[0]==100&&levels[1]==6&&levels[39]==46);
	assert(ts_x40_decode(raw,1,levels));assert(levels[39]==0);
	assert(!ts_x40_decode(raw,21,levels));assert(!ts_x40_decode(raw,0,levels));
	memset(levels,0,40);levels[4]=100;levels[2]=levels[5]=levels[6]=20;
	struct ts_x40_plan p=ts_x40_plan(levels,6);
	assert(p.count==2&&p.groups[0].level==100&&p.groups[1].level==20);
	assert(p.groups[0].masks[0]==0x2000&&p.groups[1].masks[0]==(0x4000|0x0100|0x1000));
	for(unsigned i=0;i<40;i++)levels[i]=10+10*(i%6);
	p=ts_x40_plan(levels,6);assert(p.count==6);
	for(unsigned i=0;i<6;i++)assert(p.groups[i].level==(6-i)*10);
	check_masks(&p);
	for(unsigned i=0;i<40;i++)levels[i]=1+i*2;
	for(unsigned cap=1;cap<=6;cap++){p=ts_x40_plan(levels,cap);assert(p.count==cap);check_masks(&p);for(unsigned j=1;j<cap;j++)assert(p.groups[j-1].level>p.groups[j].level);}
	assert(ts_x40_plan(levels,1).groups[0].level==79);
	assert(ts_x40_capacity(22)==0&&ts_x40_capacity(23)==1&&ts_x40_capacity(43)==2&&ts_x40_capacity(63)==3&&ts_x40_capacity(122)==5&&ts_x40_capacity(123)==6&&ts_x40_capacity(250)==6);
	struct ts_x40_queue q={0};struct ts_x40_snapshot s,t;
	memset(levels,0,40);levels[4]=100;levels[2]=20;
	ts_x40_publish(&q,levels,100);
	assert(ts_x40_snapshot(&q,100,&s));
	assert(ts_x40_encode_batch(&s,100,128,frame)==40);
	assert(frame[3]==1&&frame[8]==150&&frame[9]==127&&frame[11]==0x20&&frame[29]==25&&frame[31]==0x40&&frame[39]==0x16);
	assert(ts_x40_encode_batch(&s,50,23,frame)==20&&frame[9]==63);
	assert(ts_x40_encode_batch(&s,0,128,frame)==20);for(unsigned i=9;i<=18;i++)assert(frame[i]==0);
	assert(ts_x40_encode_batch(&s,100,22,frame)==0);
	ts_x40_complete(&q,&s,false);assert(q.pending);
	ts_x40_publish(&q,levels,150);assert(ts_x40_current(&q,&s));
	ts_x40_complete(&q,&s,true);assert(!q.pending);
	ts_x40_publish(&q,levels,300);assert(ts_x40_snapshot(&q,300,&s));
	levels[4]=50;ts_x40_publish(&q,levels,310);ts_x40_complete(&q,&s,true);
	assert(q.pending&&ts_x40_snapshot(&q,310,&t)&&t.levels[4]==50);
	memset(levels,0,40);ts_x40_publish(&q,levels,315);ts_x40_complete(&q,&t,true);
	assert(ts_x40_snapshot(&q,315,&s)&&!ts_x40_nonzero(s.levels));
	ts_x40_complete(&q,&s,true);assert(!q.pending);
	levels[0]=80;ts_x40_publish(&q,levels,400);assert(ts_x40_snapshot(&q,400,&s));
	ts_x40_reset(&q);ts_x40_complete(&q,&s,true);assert(!q.pending&&!ts_x40_current(&q,&s));
	ts_x40_publish(&q,levels,500);assert(!ts_x40_snapshot(&q,801,&t));
	ts_x40_stop(&q,900);assert(ts_x40_snapshot(&q,1500,&s)&&!ts_x40_nonzero(s.levels));
	for(unsigned i=0;i<40;i++)levels[i]=10+10*(i%6);
	ts_x40_publish(&q,levels,1600);assert(ts_x40_snapshot(&q,1600,&s));assert(ts_x40_encode_batch(&s,100,128,frame)==120);
	for(unsigned i=0;i<6;i++){assert(frame[i*20]==0x68&&frame[i*20+3]==1&&frame[i*20+19]==0x16&&frame[i*20+8]==150);}
	puts("PASS: six exact levels in one bounded BLE batch, MTU fallback, quantization, mask coverage, race, enqueue failure, zero and disconnect");
}
