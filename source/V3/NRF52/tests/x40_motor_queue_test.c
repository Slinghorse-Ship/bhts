#include <assert.h>
#include <stdio.h>
#include "../src/x40_motor_queue.h"
int main(void)
{
	uint8_t levels[40]={0},raw[20]={0},frame[20];
	raw[0]=0xf1;raw[19]=0x07;
	assert(ts_x40_decode(raw,20,levels));assert(levels[0]==100&&levels[1]==6&&levels[39]==46);
	assert(ts_x40_decode(raw,1,levels));assert(levels[39]==0);
	assert(!ts_x40_decode(raw,21,levels));assert(!ts_x40_decode(raw,0,levels));
	memset(levels,0,40);levels[4]=100;levels[2]=levels[5]=levels[6]=20;
	struct ts_x40_plan p=ts_x40_plan(levels);
	assert(p.count==2&&p.groups[0].level==100&&p.groups[1].level==20);
	assert(p.groups[0].masks[0]==0x2000&&p.groups[1].masks[0]==(0x4000|0x0100|0x1000));
	for(unsigned i=0;i<40;i++)levels[i]=1+i*2;
	p=ts_x40_plan(levels);assert(p.count==2&&p.groups[0].level>p.groups[1].level);
	for(unsigned i=0;i<4;i++){assert(!(p.groups[0].masks[i]&p.groups[1].masks[i]));assert((p.groups[0].masks[i]|p.groups[1].masks[i])==0xffc0);}
	memset(levels,0,40);levels[4]=100;levels[2]=20;
	struct ts_x40_queue q={0};struct ts_x40_snapshot s,t;
	ts_x40_publish(&q,levels,100);
	assert(ts_x40_snapshot(&q,100,&s)&&s.next==0&&s.count==2);
	ts_x40_encode(&s,100,frame);assert(frame[3]==1&&frame[8]==200&&frame[9]==127&&frame[11]==0x20);
	ts_x40_complete(&q,&s,false);assert(q.pending&&q.next==0);
	ts_x40_publish(&q,levels,150);assert(ts_x40_current(&q,&s));
	ts_x40_complete(&q,&s,true);assert(q.pending&&q.next==1);
	assert(ts_x40_snapshot(&q,250,&t)&&t.next==1&&t.group.level==20);
	ts_x40_encode(&t,50,frame);assert(frame[9]==12&&frame[11]==0x40);
	ts_x40_complete(&q,&t,true);assert(!q.pending);
	/* New nonzero and zero frames arrive during enqueue of an earlier snapshot. */
	ts_x40_publish(&q,levels,300);assert(ts_x40_snapshot(&q,300,&s));
	levels[4]=50;ts_x40_publish(&q,levels,310);ts_x40_complete(&q,&s,true);
	assert(q.pending&&q.next==0&&ts_x40_snapshot(&q,310,&t)&&t.group.level==50);
	memset(levels,0,40);ts_x40_publish(&q,levels,315);ts_x40_complete(&q,&t,true);
	assert(ts_x40_snapshot(&q,315,&s)&&s.group.level==0&&s.count==1);
	ts_x40_complete(&q,&s,true);assert(!q.pending);
	/* Transport reset must invalidate in-flight completion and prevent replay. */
	levels[0]=80;ts_x40_publish(&q,levels,400);assert(ts_x40_snapshot(&q,400,&s));
	ts_x40_reset(&q);ts_x40_complete(&q,&s,true);assert(!q.pending&&!ts_x40_current(&q,&s));
	ts_x40_publish(&q,levels,500);assert(!ts_x40_snapshot(&q,801,&t));
	ts_x40_stop(&q,900);assert(ts_x40_snapshot(&q,1500,&s)&&s.group.level==0);
	ts_x40_encode(&s,0,frame);for(unsigned i=9;i<=18;i++)assert(frame[i]==0);
	puts("PASS: 40 separate inputs, two-group approximation, center/neighbors, race, enqueue failure, zero and disconnect");
}
