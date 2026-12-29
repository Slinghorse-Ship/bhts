import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { createHash } from 'node:crypto';
import { runInNewContext } from 'node:vm';
const docs = new URL('../../../../docs/', import.meta.url);
const html = readFileSync(new URL('index.html', docs), 'utf8');
const uf2 = readFileSync(new URL('firmware/V3/nrf52/trueshifter_v3.1-paired_nrf52840.uf2', docs));
assert.equal(uf2.length, 523776);
assert.equal(createHash('sha256').update(uf2).digest('hex'), 'b2676252233e0f3ff450c0a6843f982202ecfc795c33ed3e646314bffd38d96b');
assert.ok(html.includes('firmware/V3/nrf52/trueshifter_v3.1-paired_nrf52840.uf2'));
assert.ok(!html.includes('trueshifter_v3.0_nrf52840.uf2'));
assert.ok(uf2.includes(Buffer.from('3.1-paired')));
for(let i=0;i<uf2.length/512;i++){
  const off=i*512;
  assert.equal(uf2.readUInt32LE(off),0x0a324655);
  assert.equal(uf2.readUInt32LE(off+4),0x9e5d5157);
  assert.equal(uf2.readUInt32LE(off+20),i);
  assert.equal(uf2.readUInt32LE(off+24),uf2.length/512);
  assert.equal(uf2.readUInt32LE(off+28),0xada52840);
  assert.equal(uf2.readUInt32LE(off+508),0x0ab16f30);
  assert.ok(uf2.readUInt32LE(off+12)>=0x1000 && uf2.readUInt32LE(off+12)+uf2.readUInt32LE(off+16)<0xec000);
}
const ids = [...html.matchAll(/\bid="([^"]+)"/g)].map(x=>x[1]);
assert.equal(new Set(ids).size,ids.length);
const elements=new Map(ids.map(id=>[id,{textContent:'',disabled:false,value:'',handlers:{},
 addEventListener(name,fn){this.handlers[name]=fn;}}]));
const commands=[];
const fake={
 readable:new ReadableStream({start(){}}),
 writable:new WritableStream({write(buf){commands.push(new TextDecoder().decode(buf));}}),
 async open(opts){assert.equal(opts.baudRate,115200);},
 async close(){}
};
const script=html.match(/<script>([\s\S]*?)<\/script>/)[1];
let accepted=true;
runInNewContext(script,{
 document:{getElementById:id=>elements.get(id)},
 navigator:{serial:{requestPort:async()=>fake,addEventListener(){}}},
 TextEncoder,TextDecoder,setTimeout,confirm:()=>accepted
});
const el=id=>elements.get(id);
assert.equal(el('pair').disabled,true);
await el('connect').handlers.click();
assert.deepEqual(commands,['status\r\n']);
await el('discover').handlers.click();
assert.equal(commands.at(-1),'discover\r\n');
el('vest').value='P:12:34:56:78:9A:BC';el('quest').value='R:42:11:22:33:44:55';
await el('pair-form').handlers.submit({preventDefault(){}});
assert.equal(commands.length,2);
assert.match(el('serial-status').textContent,/stable BLE/);
el('quest').value='R:C2:11:22:33:44:55';
accepted=false; await el('pair-form').handlers.submit({preventDefault(){}});
assert.equal(commands.length,2);
accepted=true; await el('pair-form').handlers.submit({preventDefault(){}});
assert.equal(commands.at(-1),'pair P:12:34:56:78:9A:BC R:C2:11:22:33:44:55\r\n');
accepted=false;await el('clear').handlers.click();assert.equal(commands.length,3);
accepted=true;await el('clear').handlers.click();assert.equal(commands.at(-1),'clear-pair\r\n');
await el('disconnect').handlers.click();assert.equal(el('pair').disabled,true);
console.log('PASS: UF2 checksum/version/blocks; mocked Web Serial status, enrollment, input validation, explicit save/reset and disconnect.');
