"use strict";
(() => {
  const $ = id => document.getElementById(id);
  const suffix = "-54a1-4c79-9f42-7bb06a9e25d3";
  const UUID = { service:"54a31000"+suffix, challenge:"54a31001"+suffix,
    auth:"54a31002"+suffix, status:"54a31003"+suffix,
    command:"54a31004"+suffix, candidates:"54a31005"+suffix };
  let device = null, gatt = null, chars = null, active = false;
  const supported = !!(navigator.bluetooth && globalThis.crypto?.subtle);
  const controls = ["admin-disconnect","admin-status","admin-vibration-save","admin-discover","admin-read-candidates","admin-pair","admin-clear"];
  const report = value => { $("admin-message").textContent=value; };
  function setActive(flag) {
    active=flag;
    $("admin-connect").disabled=flag||!supported;
    for(const id of controls) $(id).disabled=!flag;
  }
  function parseKey(raw){
    const value=raw.trim();
    if(!/^[a-fA-F0-9]{32}$/.test(value))return null;
    return Uint8Array.from(value.match(/../g),v=>parseInt(v,16));
  }
  function peer(raw){
    const value=raw.trim().toUpperCase();
    if(!/^[PR]:(?:[0-9A-F]{2}:){5}[0-9A-F]{2}$/.test(value))return null;
    const octets=value.slice(2).split(":").map(v=>parseInt(v,16));
    if(octets.every(n=>n===0)||octets.every(n=>n===255))return null;
    if(value[0]==="R"&&((octets[0]&192)!==192||((octets[0]&63)===0&&octets.slice(1).every(n=>n===0))||((octets[0]&63)===63&&octets.slice(1).every(n=>n===255)))) return null;
    return Uint8Array.from([value[0]==="P"?0:1,...octets.reverse()]);
  }
  function displayPeer(bytes,offset){
    const type=bytes[offset];
    if(type!==0&&type!==1)return "Unknown";
    return (type===0?"P:":"R:")+Array.from(bytes.slice(offset+1,offset+7)).reverse().map(v=>v.toString(16).padStart(2,"0").toUpperCase()).join(":");
  }
  function asBytes(v){return new Uint8Array(v.buffer,v.byteOffset,v.byteLength);}
  function clearConnection(){
    if(device)device.removeEventListener("gattserverdisconnected",onDisconnected);
    chars=null;gatt=null;device=null;setActive(false);
  }
  function onDisconnected(){
    clearConnection();
    report("Admin disconnected. After a restart, reconnect and read status to verify changes.");
  }
  async function connect(){
    if(!supported||device)return;
    const raw=parseKey($("admin-key-input").value);
    if(!raw){report("Enter the 32-character private admin code from this Nano's USB console.");return;}
    $("admin-key-input").value="";
    $("admin-connect").disabled=true;
    try{
      device=await navigator.bluetooth.requestDevice({filters:[{services:[UUID.service]}]});
      const key=await crypto.subtle.importKey("raw",raw,{name:"HMAC",hash:"SHA-256"},false,["sign"]);
      raw.fill(0);
      device.addEventListener("gattserverdisconnected",onDisconnected);
      gatt=await device.gatt.connect();
      const svc=await gatt.getPrimaryService(UUID.service);
      chars={};
      for(const field of ["challenge","auth","status","command","candidates"])
        chars[field]=await svc.getCharacteristic(UUID[field]);
      const nonce=asBytes(await chars.challenge.readValue());
      if(nonce.length!==16)throw Error("Invalid device challenge");
      const proof=new Uint8Array(await crypto.subtle.sign("HMAC",key,nonce)).slice(0,16);
      await chars.auth.writeValueWithResponse(proof);
      proof.fill(0);
      setActive(true);
      report("Authenticated to "+device.name+". Management only.");
      await readStatus(true);
    }catch(error){
      raw.fill(0);
      if(gatt?.connected)gatt.disconnect();
      clearConnection();
      report("Admin connection or authentication failed. Verify the device and code.");
    }
  }
  function disconnect(){
    if(gatt?.connected)gatt.disconnect();
    clearConnection();
    report("Admin disconnected.");
  }
  const resultNames=["Idle","Queued","Saved / complete","Rejected","Busy — disconnect vest and headset first","Storage failure"];
  async function readStatus(update){
    if(!active||!chars)return null;
    const v=asBytes(await chars.status.readValue());
    if(v.length!==18||v[0]!==1||v[2]>100)throw Error("Unsupported management status");
    if(update){
      $("admin-state").textContent="Mode: "+(v[1]&1?"Locked":v[1]&2?"Enrollment (no output)":"Unconfigured")+
        "\nPhysical vest: "+(v[1]&4?"Ready":"Offline")+
        "\nVest identity: "+displayPeer(v,4)+"\nHeadset identity: "+displayPeer(v,11)+
        "\nVibration scale: "+v[2]+"%\nLast command: "+(resultNames[v[3]]??"Unknown");
      $("admin-vibration").value=String(v[2]);
    }
    return v;
  }
  async function safeStatus(){try{await readStatus(true);}catch(e){report("Status unavailable; reconnect the admin session.");}}
  async function readCandidates(){
    if(!active||!chars)return;
    try{
      const v=asBytes(await chars.candidates.readValue());
      if(v.length!==14)throw Error("Invalid observed identities");
      const vest=displayPeer(v,0),quest=displayPeer(v,7);
      $("admin-candidates").textContent="Last stable vest observed: "+vest+
        "\nLast bonded headset identity: "+quest+"\nVerify each identity before entering it. No candidates are automatically saved.";
    }catch(e){report("Candidate data unavailable.");}
  }
  let pending=false;
  async function send(bytes,restarting=false){
    if(!active||!chars||pending)return;
    pending=true;
    try{
      await chars.command.writeValueWithResponse(bytes);
      report(restarting?"Command sent. Wait for reboot or status; reconnect to verify the result.":"Command sent. Checking result.");
      // Read only: never resend a command on timeout. A completed command can
      // restart/disconnect the board before its status can be read.
      for(let i=0;i<8;i++){
        await new Promise(resolve=>setTimeout(resolve,200));
        if(!active)break;
        const v=await readStatus(true);
        if(v&&v[3]!==1&&v[3]!==0){
          report("Nano result: "+(resultNames[v[3]]??"Unknown"));
          break;
        }
      }
    }catch(error){
      report(restarting?"Connection changed. Reconnect and verify status before retrying.":"Command status unknown. Read status before retrying.");
    }finally{pending=false;}
  }
  $("admin-connect").addEventListener("click",connect);
  $("admin-disconnect").addEventListener("click",disconnect);
  $("admin-status").addEventListener("click",safeStatus);
  $("admin-read-candidates").addEventListener("click",readCandidates);
  $("admin-vibration-form").addEventListener("submit",e=>{
    e.preventDefault();
    const value=Number($("admin-vibration").value);
    if(!Number.isInteger(value)||value<0||value>100){report("Enter a vibration scale from 0 to 100.");return;}
    return send(Uint8Array.of(1,value));
  });
  $("admin-discover").addEventListener("click",()=>{
    if(confirm("Open deliberate enrollment on this unconfigured Nano? No game output is permitted in enrollment."))return send(Uint8Array.of(3));
  });
  $("admin-pair-form").addEventListener("submit",e=>{
    e.preventDefault();
    const vest=peer($("admin-vest").value),quest=peer($("admin-quest").value);
    if(!vest||!quest||vest.every((v,i)=>v===quest[i])){report("Enter two different stable peer identities.");return;}
    if(!confirm("Save exactly these two identities and restart this Nano?"))return;
    return send(Uint8Array.of(2,1,...vest,...quest),true);
  });
  $("admin-clear").addEventListener("click",()=>{
    if(confirm("Disconnect the vest and game headset(s) first. Clear this Nano's game pair and restart? The admin code is retained."))return send(Uint8Array.of(4),true);
  });
  setActive(false);
  if(!supported)report("Web Bluetooth is unavailable in this browser. Use Chrome or Edge over HTTPS.");
})();
