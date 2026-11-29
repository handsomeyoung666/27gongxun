/* Independent 05/06 controls. AXGET reads MCU cache; no periodic AXREAD or enable writes. */
(function(){
 'use strict';const $=id=>document.getElementById(id);
 const phaseNames=['空闲','请求待处理','等待使能/失能确认','速度命令已下发','位置命令已下发','停止命令已下发','请求异常','位置到位已确认'];
 let hooks=null,connected=false,cap=null,probing=false,polling=false,epoch=0,navBusy=false,held=null;
 const axes=[5,6].map(address=>({address,state:null,busy:false,message:'连接后查询独立电机接口。'}));
 const section=document.createElement('section');section.className='card aux-motors';
 section.innerHTML='<div class="card-head"><h2>05 / 06 独立控制</h2><span id="aux-capability" class="badge">未连接</span></div><p class="hint">顶部使能/失能针对四轮；顶部停车也停止05/06并保持使能。状态位只在使能确认或手动读取时查询。</p><div id="aux-grid"></div>';
 $('panel-motors').prepend(section);
 for(const a of axes){
  const p='aux-'+a.address,card=document.createElement('article');card.className='aux-axis';
  card.innerHTML=`<div class="card-head"><h3>${String(a.address).padStart(2,'0')} · ${a.address===5?'X':'Z'} 轴</h3><span id="${p}-enabled" class="badge">状态未知</span></div>
   <div class="aux-buttons"><button id="${p}-enable" type="button" disabled>使能</button><button id="${p}-disable" type="button" disabled>失能</button><button id="${p}-stop" class="stop" type="button" disabled>停止</button><button id="${p}-read" class="quiet" type="button" disabled>读取状态</button></div>
   <p id="${p}-feedback" class="hint aux-feedback">位置原始计数 — · 上次状态确认 —</p>
   <div class="aux-settings"><label>设定转速 / rpm<input id="${p}-rpm" type="number" min="0.1" max="300" step="0.1" value="10"></label><label>加速度档<input id="${p}-accel" type="number" min="0" max="255" step="1" value="0"></label><button id="${p}-positive" type="button" disabled>按住正转</button><button id="${p}-negative" type="button" disabled>按住反转</button></div>
   <div class="aux-position"><select id="${p}-mode" aria-label="${a.address}位置模式"><option value="2">相对当前位置</option><option value="0">相对上次目标</option><option value="1">驱动绝对位置</option></select><input id="${p}-pulse" type="number" step="1" min="-999999999" max="999999999" placeholder="有符号控制脉冲" aria-label="${a.address}控制脉冲"><button id="${p}-position" type="button" disabled>位置运动</button></div>
   <p id="${p}-message" class="hint" role="status"></p>`;
  $('aux-grid').append(card);
  for(const [kind,command] of [['enable','AXEN '+a.address+' 1'],['disable','AXEN '+a.address+' 0'],['stop','AXSTOP '+a.address]])$(p+'-'+kind).addEventListener('click',()=>{if(kind==='stop'||kind==='disable')clearHold();void request(a,command);});
  $(p+'-read').addEventListener('click',()=>void readFlags(a));
  $(p+'-position').addEventListener('click',()=>{
   try{const {rpm,accel}=settings(a),input=$(p+'-pulse'),pulse=input.valueAsNumber;if(input.value.trim()===''||!Number.isInteger(pulse)||Math.abs(pulse)>cap.pulse)throw new Error('请输入范围内的整数控制脉冲，单位不是mm');
    void request(a,['AXPOS',a.address,$(p+'-mode').value,pulse,rpm,accel].join(' '));
   }catch(e){a.message=e.message;render();}
  });
  for(const [kind,sign] of [['positive',1],['negative',-1]]){
   const button=$(p+'-'+kind);
   button.addEventListener('pointerdown',event=>{if(event.button!==0||button.disabled)return;event.preventDefault();if(beginHold(a,sign)){button.setPointerCapture(event.pointerId);}});
   for(const event of ['pointerup','pointercancel','lostpointercapture'])button.addEventListener(event,()=>{if(held?.axis===a)void endHold();});
   button.addEventListener('keydown',event=>{if(!event.repeat&&[' ','Enter'].includes(event.key)&&!button.disabled){event.preventDefault();beginHold(a,sign);}});
   button.addEventListener('keyup',event=>{if([' ','Enter'].includes(event.key)&&held?.axis===a){event.preventDefault();void endHold();}});
  }
 }
 function messageError(error){return typeof deviceError==='function'&&error.deviceCode?deviceError(error.deviceCode):error.message;}
 function settings(a){const p='aux-'+a.address,rpm=$(p+'-rpm').valueAsNumber,accel=$(p+'-accel').valueAsNumber;if(!Number.isFinite(rpm)||rpm<.1||rpm>cap.rpm/10||Math.abs(rpm*10-Math.round(rpm*10))>.00001)throw new Error('转速为0.1～'+cap.rpm/10+' rpm，精度0.1');if(!Number.isInteger(accel)||accel<0||accel>cap.accel)throw new Error('加速度档须为0～'+cap.accel+'的整数');return {rpm:Math.round(rpm*10),accel};}
 function decode(values,address){
  if(values.length!==16||values.some(n=>!Number.isSafeInteger(n))||values[0]!==address||values[1]<0||values[1]>0xffffffff||values[2]<0||values[2]>7||values[3]<0||values[4]<0||values[4]>5||![values[5],values[6],values[15]].every(v=>v===0||v===1)||values.slice(7,11).some(v=>v<0||v>0xffffffff)||values.slice(11,15).some(v=>v<0||v>255))throw new Error('独立电机状态字段无效');
  let position=(BigInt(values[7])<<32n)|BigInt(values[8]);if(values[7]>=0x80000000)position-=1n<<64n;
  return {sequence:values[1],phase:values[2],error:values[3],op:values[4],positionValid:!!values[5],flagsValid:!!values[6],position:position.toString(),positionAge:values[9],flagsAge:values[10],flags:values[11],faults:values[12],confirmed:!!values[15],received:performance.now()};
 }
 function current(a){return connected&&cap&&a.state&&performance.now()-a.state.received<700;}
 function motionReady(a){return current(a)&&a.state.positionValid&&a.state.positionAge<cap.feedback&&a.state.confirmed&&(a.state.flags&1)&&!a.state.faults&&!(a.state.flags&12);}
 function render(){
  $('aux-capability').textContent=!connected?'未连接':cap?'接口已就绪':probing?'查询接口':'接口未确认';
  for(const a of axes){const p='aux-'+a.address,s=current(a)?a.state:null,waiting=s&&[1,2].includes(s.phase),moving=s&&[3,4].includes(s.phase),hold=held?.axis===a;
   const can=!!(connected&&cap&&!a.busy),ready=can&&!navBusy&&!waiting&&!moving&&motionReady(a);
   $(p+'-enable').disabled=!can||navBusy||waiting||moving||!!s?.confirmed;
   $(p+'-disable').disabled=$(p+'-stop').disabled=$(p+'-read').disabled=!can;
   for(const kind of ['positive','negative'])$(p+'-'+kind).disabled=hold?false:!ready||!!held;
   $(p+'-position').disabled=!ready;
   for(const kind of ['rpm','accel','mode','pulse'])$(p+'-'+kind).disabled=!can||!!held||waiting||moving;
   const badge=$(p+'-enabled');badge.textContent=s?.confirmed?'已使能（已确认）':s?.flagsValid?(s.flags&1?'回包使能，待确认':'已失能（上次回包）'):'状态未知';badge.dataset.tone=s?.confirmed?'good':'';
   $(p+'-feedback').textContent=s?'原始位置 '+(s.positionValid?s.position+(s.positionAge>=cap.feedback?'（过期）':''):'—')+' · 状态位 '+(s.flagsValid?'0x'+s.flags.toString(16).padStart(2,'0')+' / '+s.flagsAge+' ms前':'未收到')+(s.flagsValid?' · 到位标志 '+Number(!!(s.flags&2)):''):'位置原始计数 — · 上次状态确认 —';
   $(p+'-message').textContent=a.message+(s?' · '+phaseNames[s.phase]+(s.error?' / '+(typeof deviceError==='function'?deviceError(s.error):s.error):''):'');
  }
 }
 async function probe(){if(!hooks||!connected||probing)return;probing=true;const token=epoch;render();try{const v=await hooks.request('AXINFO','AXINFO');if(token!==epoch)return;if(v.length!==8||v.some(n=>!Number.isInteger(n))||v[0]!==1||v[1]!==5||v[2]!==6||v[3]!==3000||v[4]!==255||v[5]!==999999999||v[6]!==500||v[7]!==300)throw new Error('固件未提供匹配的05/06独立控制接口');cap={rpm:v[3],accel:v[4],pulse:v[5],feedback:v[6]};for(const a of axes)a.message='状态位不周期刷新；使能后等待新回包确认。';}catch(e){if(token===epoch){cap=false;for(const a of axes)a.message='独立控制不可用：'+messageError(e);}}finally{if(token===epoch){probing=false;render();}}}
 async function poll(){if(polling||!cap||!connected||document.hidden)return;polling=true;const token=epoch;try{for(const a of axes){const v=await hooks.request('AXGET '+a.address,'AXSTATE');if(token!==epoch)return;a.state=decode(v,a.address);}}catch(e){if(token===epoch)for(const a of axes)a.message='缓存状态读取失败：'+messageError(e);}finally{polling=false;if(token===epoch)render();}}
 async function request(a,command){if(!connected||!cap||a.busy)return false;const token=epoch;a.busy=true;render();try{const v=await hooks.request(command,'AXACK');if(token!==epoch)return false;if(v.length!==2||v[0]!==a.address||!Number.isInteger(v[1]))throw new Error('独立电机应答无效');a.message='请求 #'+v[1]+' 已接收，结果看新状态回读。';hooks.log?.(command+' 已接收 #'+v[1]);return true;}catch(e){if(token===epoch){a.message='请求未确认：'+messageError(e);if(held?.axis===a)clearHold();}return false;}finally{a.busy=false;if(token===epoch){render();void poll();}}}
 async function readFlags(a){if(!connected||!cap||a.busy)return;const token=epoch;a.busy=true;render();try{await hooks.request('AXREAD '+a.address);if(token===epoch)a.message='手动状态查询已接收，等待驱动新回包。';}catch(e){if(token===epoch)a.message=messageError(e);}finally{a.busy=false;if(token===epoch){render();void poll();}}}
 function beginHold(a,sign){if(held||!motionReady(a)||a.busy||navBusy)return false;try{const {rpm,accel}=settings(a);held={axis:a,command:['AXSPD',a.address,sign*rpm,accel].join(' ')};void request(a,held.command);render();return true;}catch(e){a.message=e.message;render();return false;}}
 function clearHold(){held=null;}
 async function endHold(){if(!held)return;const a=held.axis;clearHold();while(a.busy&&connected)await new Promise(resolve=>setTimeout(resolve,10));if(connected&&cap)await request(a,'AXSTOP '+a.address);render();}
 function reset(){epoch++;clearHold();cap=null;probing=false;for(const a of axes){a.state=null;a.busy=false;a.message='等待独立电机接口。';}render();}
 window.addEventListener('blur',()=>void endHold());document.addEventListener('visibilitychange',()=>{if(document.hidden)clearHold();});
 setInterval(()=>{if(held&&!held.axis.busy&&!document.hidden)void request(held.axis,held.command);},120);
 setInterval(()=>void poll(),200);
 window.AuxMotors=Object.freeze({bind(value){hooks=value;},reset,hostStop(){clearHold();},isMoving(){return !!held||axes.some(a=>current(a)&&[3,4].includes(a.state.phase));},update(value){const was=connected;connected=!!value.connected;navBusy=!!value.navBusy;if(was&&!connected)reset();if(connected&&cap===null&&!probing)void probe();render();}});
 render();
})();
