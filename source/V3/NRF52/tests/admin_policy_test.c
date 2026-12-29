#include <assert.h>
#include <stdio.h>
#include "../src/admin_policy.h"
int main(void)
{
    struct ts_admin_command cmd;
    uint8_t v[]={1,100}, discover[]={3}, reset[]={4}, pair[16]={2};
    assert(ts_admin_parse(v,sizeof(v),&cmd) && cmd.op==TS_ADMIN_VIBRATION && cmd.vibration==100);
    v[1]=0; assert(ts_admin_parse(v,2,&cmd) && cmd.vibration==0);
    v[1]=101; assert(!ts_admin_parse(v,2,&cmd)); assert(!ts_admin_parse(v,1,&cmd));
    assert(ts_admin_parse(discover,1,&cmd) && cmd.op==TS_ADMIN_DISCOVER);
    assert(ts_admin_parse(reset,1,&cmd) && cmd.op==TS_ADMIN_CLEAR_PAIR);
    assert(!ts_admin_parse(NULL,1,&cmd));
    assert(!ts_admin_parse(discover,0,&cmd));
    assert(!ts_admin_parse(pair,17,&cmd));
    struct ts_peer vest, quest;
    assert(ts_peer_parse("P:12:34:56:78:9A:BC",&vest));
    assert(ts_peer_parse("R:C2:11:22:33:44:55",&quest));
    assert(ts_pair_encode(&vest,&quest,pair+1));
    assert(ts_admin_parse(pair,16,&cmd) && cmd.op==TS_ADMIN_PAIR);
    assert(ts_peer_matches(&cmd.vest,&vest) && ts_peer_matches(&cmd.headset,&quest));
    for(unsigned n=0;n<16;n++) assert(!ts_admin_parse(pair,n,&cmd));
    memcpy(pair+9,pair+2,7); assert(!ts_admin_parse(pair,16,&cmd));
    assert(ts_pair_encode(&vest,&quest,pair+1));
    pair[15]=0x42; assert(!ts_admin_parse(pair,16,&cmd));
    for(unsigned op=5;op<256;op++){uint8_t raw[2]={op,0};assert(!ts_admin_parse(raw,1,&cmd));assert(!ts_admin_parse(raw,2,&cmd));}
    uint8_t a[16]={0},b[16]={0};
    assert(ts_admin_proof_equal(a,b));
    for(unsigned i=0;i<16;i++){b[i]=1;assert(!ts_admin_proof_equal(a,b));b[i]=0;}
    puts("PASS: admin management whitelist, pair validation and proof comparison");
}
