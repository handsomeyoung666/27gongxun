/* FAULT v2 with read compatibility for v1; cache reads never query motor flags. */
(function(root){
 'use strict';
 const sources=['无','CAN初始化失败','故障停机发送失败','CAN接收轮询失败','轮位缓存读取失败','里程计轮位计数跳变','轮位反馈超时','电机报告故障','使能时里程计无效','使能确认超时','使能时电机报告故障','使能阶段命令或回读失败','动作启动条件失效','运动时里程计无效','整组轮速发送失败','轮位查询发送失败','停车零速发送失败'];
 const uint=n=>Number.isInteger(n)&&n>=0&&n<=0xffffffff;
 const modes=['启动中','已失能','使能中','已就绪','故障'],phases=['空闲','手动速度','点到点直线','原地转向'];
 const bit=n=>n===0||n===1;
 function i64(hi,lo){let n=(BigInt(hi)<<32n)|BigInt(lo);if(hi>=0x80000000)n-=1n<<64n;return n.toString();}
 function info(v){
  if(![1,2].includes(v[0])||v.length!==(v[0]===2?13:12)||!v.every(uint)||v[1]>999999999||v[3]>=sources.length||v[5]>4||v[6]>3||(v[7]!==255&&v[7]>3)||!bit(v[8])||!bit(v[11])||(v[1]&&(!v[3]||!v[4]))||(v[0]===2&&(!v[12]||v[12]>=200)))throw new Error('故障快照摘要无效');
  return {version:v[0],sequence:v[1],time:v[2],source:v[3],error:v[4],mode:v[5],phase:v[6],slot:v[7],baseline:!!v[8],dt:v[9],limit:v[10],canValid:!!v[11],minWindow:v[0]===2?v[12]:null};
 }
 function page(v,sequence,part,version=1){
  if(![1,2].includes(version)||v.length!==(part?(version===2?16:14):18)||!v.every(uint)||v[0]!==sequence||v[1]!==part)throw new Error('故障快照分页代次或字段不匹配');
  if(!part){if(!bit(v[2])||!bit(v[3]))throw new Error('CAN状态无效');return {started:v[2],faulted:v[3],txOk:v[4],txError:v[5],arbitration:v[6],busError:v[7],timeout:v[8],abortTimeout:v[9],abortError:v[10],tsr:v[11],errorTsr:v[12],mailbox:v[13],rx:v[14],overrun:v[15],hal:v[16],esr:v[17]};}
  if(v[2]>255||!bit(v[7])||!bit(v[9])||v[11]>255||v[12]>255)throw new Error('轮位快照字段无效');
  const previous=i64(v[3],v[4]),current=i64(v[5],v[6]);
  return {slot:part-1,address:v[2],previous,current,delta:(BigInt(current)-BigInt(previous)).toString(),positionValid:!!v[7],positionAge:v[8],flagsValid:!!v[9],flagsAge:v[10],flags:v[11],faults:v[12],positionSequence:v[13],previousMs:version===2?v[14]:null,currentMs:version===2?v[15]:null,sampleDt:version===2?(v[15]-v[14])>>>0:null};
 }
 const api={sources,info,page};
 if(typeof module==='object'&&module.exports){module.exports=api;return;}
 const $=id=>document.getElementById(id),card=document.createElement('section');card.className='card fault-card';
 card.innerHTML='<div class="card-head"><h2>最近故障快照</h2><span id="fault-state" class="badge">未连接</span></div><p id="fault-summary" class="hint" role="status">连接配套固件后自动读取。旧固件不提供具体触发原因。</p><div id="fault-detail" hidden></div>';
 $('panel-motors').insertBefore(card,$('panel-motors').querySelector('.diagnostics'));
 let hooks,epoch=0,connected=false,latest=null,complete=null,running=false,lastAttempt=-Infinity,lastSeenSequence=null;
 const names=['左后','左前','右前','右后'],hex=n=>'0x'+n.toString(16).toUpperCase().padStart(8,'0');
 function render(){
  $('fault-state').textContent=!connected?'未连接':complete?'已保存 #'+complete.sequence:latest?.sequence?'等待完整快照':latest?'接口已就绪':'接口未确认';
  $('fault-summary').textContent=complete?(connected?'':'离线缓存 · ')+sources[complete.source]+' · '+(complete.slot===255?'轮位未指定':names[complete.slot]+'轮')+' · 错误 '+complete.error+' · 固件 '+complete.time+' ms':latest?.sequence?'正在读取故障现场，完整后写入CSV。':latest?'MCU尚未记录故障。':'连接配套固件后自动读取。旧固件不提供具体触发原因。';
  $('fault-detail').hidden=!complete;
  if(!complete)return;
  const f=complete,c=f.can;
  $('fault-detail').replaceChildren();
  const p=document.createElement('p');p.className='hint';p.textContent='故障前 '+modes[f.mode]+' / '+phases[f.phase]+(f.source===5?' · 判定间隔 '+f.dt+' ms · 允许增量 ≤约'+f.limit+' 计数':'')+(f.minWindow?' · 最小累计窗 '+f.minWindow+' ms':'')+' · '+(f.baseline?'已有位置基准':'当时位置基准无效');$('fault-detail').append(p);
  const table=document.createElement('table');table.className='fault-table';
  const header=table.createTHead().insertRow();for(const title of ['轮位 / ID','前次计数 → 故障时计数','增量']){const th=document.createElement('th');th.textContent=title;header.append(th);}
  const body=table.createTBody();for(const w of f.wheels){const row=body.insertRow();for(const text of [names[w.slot]+' / '+w.address,(f.baseline?w.previous:'无基准')+' → '+(w.positionValid?w.current:'无回包'),f.baseline&&w.positionValid?w.delta:'—'])row.insertCell().textContent=text;if(w.slot===f.slot)row.dataset.failed='true';}
  $('fault-detail').append(table);
  if(f.version===2){const times=document.createElement('details');times.className='fault-times';const summary=document.createElement('summary');summary.textContent='各轮前后反馈时间（MCU接收时间）';times.append(summary);for(const w of f.wheels){const row=document.createElement('p');row.className='hint';row.textContent=names[w.slot]+'：'+(f.baseline?w.previousMs+' → '+w.currentMs+' ms，间隔 '+w.sampleDt+' ms':'位置基准无效');times.append(row);}$('fault-detail').append(times);}
  const cp=document.createElement('p');cp.className='hint';cp.textContent=f.canValid?'CAN · 发送失败累计 '+c.txError+' · 超时 '+c.timeout+' · 总线错误 '+c.busError+' · RX溢出累计 '+c.overrun+' · HAL '+hex(c.hal)+' · ESR '+hex(c.esr)+' · 失败TSR '+hex(c.errorTsr):'CAN快照未获取';$('fault-detail').append(cp);
  const note=document.createElement('p');note.className='hint';note.textContent=(f.canValid&&c.overrun?'RX溢出非零说明曾有接收丢帧。':'')+'保存的是停车前现场；状态位为当时缓存。CAN累计计数不单独证明本次故障原因。完整字段随CSV导出。';$('fault-detail').append(note);
 }
 async function collect(){
  if(running||!connected||!latest?.sequence||complete?.sequence===latest.sequence)return;
  if(performance.now()-lastAttempt<1000)return;lastAttempt=performance.now();running=true;
  const token=epoch,head={...latest},parts=[];
  try{
   for(let part=0;part<=4;part++){const v=await hooks.request('FAULTGET '+head.sequence+' '+part,'FAULTDATA');if(token!==epoch||head.sequence!==latest?.sequence)return;parts.push(page(v,head.sequence,part,head.version));}
   complete={...head,can:parts[0],wheels:parts.slice(1)};hooks.saved(complete);render();
  }catch(e){if(token===epoch){$('fault-summary').textContent='故障快照未完整读取：'+e.message+'；保持原记录，稍后重试。';}}
  finally{if(token===epoch)running=false;}
 }
 root.FaultDiagnostics={sources,bind(v){hooks=v;},disconnect(){epoch++;connected=false;running=false;render();},reset(live){epoch++;connected=live;latest=complete=null;running=false;lastAttempt=-Infinity;lastSeenSequence=null;render();},receive(v){try{const next=info(v);if(lastSeenSequence!==null&&next.sequence!==lastSeenSequence){complete=null;lastAttempt=-Infinity;}latest=next;lastSeenSequence=next.sequence;render();void collect();}catch(e){$('fault-summary').textContent=e.message;}}};
 render();
})(typeof window==='object'?window:globalThis);
