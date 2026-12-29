import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { createHmac, webcrypto } from 'node:crypto';
import { runInNewContext } from 'node:vm';
const docs=new URL('../../../../docs/',import.meta.url);
const html=readFileSync(new URL('index.html',docs),'utf8');
const code=readFileSync(new URL('admin.js',docs),'utf8');
const elements=new Map([...html.matchAll(/\bid="([^"]+)"/g)].map(x=>[x[1],{value:'',textContent:'',disabled:false,handlers:{},addEventListener(n,f){this.handlers[n]=f;}}]));
const el=id=>elements.get(id);
const secret=Buffer.from('00112233445566778899aabbccddeeff','hex');
const nonce=Buffer.from('25202322212a2b2c2d2e2f3031323334','hex');
const expected=createHmac('sha256',secret).update(nonce).digest().subarray(0,16);
const sent=[];let authenticated=false, approved=true, authWrites=0, connected=false;
const status=Uint8Array.of(1,2,50,2,255,0,0,0,0,0,0,255,0,0,0,0,0,0);
const peers=Uint8Array.of(0,188,154,120,86,52,18,1,85,68,51,34,17,194);
const dataView=x=>new DataView(x.buffer,x.byteOffset,x.byteLength);
const chars={
 '54a31001':{async readValue(){return dataView(nonce);}},
 '54a31002':{async writeValueWithResponse(v){authWrites++;assert.deepEqual(Buffer.from(v),expected);authenticated=true;}},
 '54a31003':{async readValue(){assert.ok(authenticated);return dataView(status);}},
 '54a31004':{async writeValueWithResponse(v){assert.ok(authenticated);sent.push([...v]);}},
 '54a31005':{async readValue(){assert.ok(authenticated);return dataView(peers);}}
};
const device={name:'TS Admin test',addEventListener(){},removeEventListener(){},gatt:{
 get connected(){return connected;}, async connect(){connected=true;return this;},
 disconnect(){connected=false;authenticated=false;},async getPrimaryService(uuid){assert.match(uuid,/^54a31000/);return {async getCharacteristic(uuid){return chars[uuid.slice(0,8)];}};}
}};
let requests=0;
runInNewContext(code,{document:{getElementById:el},navigator:{bluetooth:{async requestDevice(opts){requests++;assert.match(opts.filters[0].services[0],/^54a31000/);return device;}}},crypto:webcrypto,Uint8Array,confirm:()=>approved,setTimeout:fn=>fn()});
const submit={preventDefault(){}};
assert.equal(el('admin-discover').disabled,true);
await el('admin-discover').handlers.click();assert.equal(sent.length,0);
el('admin-key-input').value='bad';await el('admin-connect').handlers.click();assert.equal(requests,0);
el('admin-key-input').value=secret.toString('hex');await el('admin-connect').handlers.click();
assert.equal(authWrites,1);assert.equal(el('admin-key-input').value,'');assert.equal(el('admin-discover').disabled,false);
await el('admin-read-candidates').handlers.click();assert.match(el('admin-candidates').textContent,/P:12:34:56:78:9A:BC/);
el('admin-vibration').value='101';await el('admin-vibration-form').handlers.submit(submit);assert.equal(sent.length,0);
el('admin-vibration').value='40';await el('admin-vibration-form').handlers.submit(submit);assert.deepEqual(sent.at(-1),[1,40]);
approved=false;await el('admin-discover').handlers.click();assert.equal(sent.length,1);
approved=true;await el('admin-discover').handlers.click();assert.deepEqual(sent.at(-1),[3]);
el('admin-vest').value='P:12:34:56:78:9A:BC';el('admin-quest').value='R:42:11:22:33:44:55';
await el('admin-pair-form').handlers.submit(submit);assert.equal(sent.length,2);
el('admin-quest').value=el('admin-vest').value;await el('admin-pair-form').handlers.submit(submit);assert.equal(sent.length,2);
el('admin-quest').value='R:C2:11:22:33:44:55';approved=false;await el('admin-pair-form').handlers.submit(submit);assert.equal(sent.length,2);
approved=true;await el('admin-pair-form').handlers.submit(submit);assert.deepEqual(sent.at(-1),[2,1,...peers]);
approved=false;await el('admin-clear').handlers.click();assert.equal(sent.length,3);
approved=true;await el('admin-clear').handlers.click();assert.deepEqual(sent.at(-1),[4]);
el('admin-disconnect').handlers.click();await el('admin-discover').handlers.click();assert.equal(sent.length,4);assert.equal(el('admin-discover').disabled,true);
console.log('PASS: BLE web management HMAC proof, explicit confirmation, peer validation, bounded commands, disconnect');
