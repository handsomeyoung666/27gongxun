/* Field display/editor only. Uses no serial transport and issues no device commands. */
(function(){
  'use strict';
  const P=window.Planner,H=window.HeadingPlanner,F=window.StartFrames,$=id=>document.getElementById(id),KEY='27gongxun.offline.scene.heading-v3';
  const escape=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
  const nodeName=n=>n.id===7&&n.name==='左上路口'?'外围节点7':n.id===8&&n.name==='左下路口'?'外围节点8':n.name;
  let scene=P.defaultScene(),result,stageIndex=0,selected=null,tool='select',drag=null,history=[],live={status:null,trace:[],goal:null,connected:false};
  let display={x:0,y:0,yaw:0},aligned=false,startAligned=false,offlineResult=null,deviceResult=null,source='offline';
  let actionIndex=0,actionStageKey='';
  try{const saved=localStorage.getItem(KEY);if(saved)scene=P.validate(P.upgradeScene(JSON.parse(saved)));}catch{}
  $('field-tools').innerHTML=`
    <div class="field-source"><span class="badge" id="field-plan-source" data-tone="warn">规划：浏览器离线计算</span><span class="badge" id="field-live-source">车辆：未连接</span></div>
    <p class="field-reference">参考地图 · X→ / Y↑ · 首个中间节点调向；动作图形是规划预览。</p>
    <div class="field-toolbar"><label>起始区<select id="field-zone"><option value="1">1 号区</option><option value="2">2 号区</option></select></label><label>范围<select id="field-mode"><option value="mission">完整两轮任务</option><option value="single">单段路线</option></select></label><label id="field-target-wrap" hidden>目标<select id="field-target"></select></label><button id="field-plan" type="button">重新规划</button><button class="primary" id="field-run" type="button" disabled>一键跑图</button><span class="hint" id="field-run-progress" role="status"></span></div>
    <div class="field-toolbar"><label>路线<select id="field-source-select"><option value="offline">离线</option><option value="mcu" disabled>MCU</option></select></label><label>检查航向<select id="field-heading-phase"><option value="0">调向前</option><option value="1">调向后</option></select></label><button id="field-select" aria-pressed="true" type="button">选择 / 拖动</button><button id="field-add-tool" aria-pressed="false" type="button">＋ 点击添加</button><label><input id="field-envelope" type="checkbox">通行包络</label><span class="spacer"></span><button id="field-undo" type="button" disabled>撤销</button><button id="field-import" type="button">导入</button><button id="field-export" type="button">保存场景</button><input id="field-file" type="file" accept=".json,application/json" hidden></div>`;
  $('field-results').innerHTML=`<div class="field-result-line" aria-live="polite"><strong id="field-result-status"></strong><span id="field-stats"></span></div><div id="field-stages" class="field-stages"></div><div id="field-route" class="field-route"></div><div id="field-odom-route" class="field-route field-odom-route" hidden></div><div id="field-detail" class="field-detail">点击道路查看长度和封锁原因。地图操作不会触发运动。</div><div id="field-message" class="field-message" role="status"></div>`;
  $('field-settings').innerHTML=`
    <details class="field-fold" id="field-actions-section" open><summary>航向与动作预览</summary><p id="field-heading-summary" class="hint"></p><select id="field-action-select" aria-label="选择预览动作"></select><p id="field-action-description" class="hint"></p><p class="field-disabled-note">仅预览，不发送移动/转向指令。N4:+90°；N3:−90°；N6:180°。1 区到 N1 前在 N0 调向，其余调向在首个中间节点完成。</p></details>
    <details class="field-fold" open><summary>障碍编辑与封路明细 <span id="field-count" class="hint"></span></summary><div class="field-editor"><label>X / mm<input id="field-ob-x" type="number" step="1" value="1650"></label><label>Y / mm<input id="field-ob-y" type="number" step="1" value="1200"></label><label>半径 / mm<input id="field-ob-r" type="number" min="5" max="200" value="25"></label><button id="field-add" type="button">添加障碍</button><button id="field-update" type="button" disabled>应用坐标</button><button id="field-delete" type="button" disabled>删除</button></div><p id="field-selection" class="hint">未选中障碍</p><div id="field-obstacle-list" class="field-obstacle-list"></div><div class="field-examples"><button type="button" data-field-example="clear">无障碍</button><button type="button" data-field-example="road">封一条路</button><button type="button" data-field-example="junction">封中心路口</button><button type="button" data-field-example="unreachable">无路场景</button></div><div id="field-blocked" class="field-log"></div></details>
    <details class="field-fold"><summary>设备轨迹与场地坐标对齐</summary><p class="hint">只转换显示，不发送 POSE、不改变 MCU 坐标。填写里程计原点的场地位置，以及里程计 X 轴相对场地 X 轴的逆时针角度。</p><div class="field-editor"><label>原点场地 X / mm<input id="field-origin-x" type="number" value="0" min="-10000" max="10000"></label><label>原点场地 Y / mm<input id="field-origin-y" type="number" value="0" min="-10000" max="10000"></label><label>轴向旋转 / °<input id="field-origin-yaw" type="number" value="0" min="-180" max="180"></label><button id="field-apply-display" type="button">应用显示变换</button></div><label class="field-check"><input id="field-overlay" type="checkbox" disabled>叠加设备位姿与轨迹（已核对坐标）</label><p id="field-alignment" class="hint">未连接设备；不显示模拟车辆。</p></details>
    <details class="field-fold"><summary>车身与地图参数</summary><p class="hint">以下为规划参考外形，独立于 MCU 运动参数。</p><div class="field-editor"><label>车长 / mm<input id="field-length" type="number" min="100" max="500"></label><label>车宽 / mm<input id="field-width" type="number" min="100" max="500"></label><label>余量 / mm<input id="field-margin" type="number" min="0" max="100"></label><label>初始地图航向 / °<input id="field-yaw" type="number" min="-180" max="180"></label><button id="field-apply-robot" type="button">应用外形</button></div><button id="field-reset" type="button" class="quiet">恢复默认地图与场景</button></details>
    <details class="field-fold" id="field-mcu-section"><summary>MCU 规划与跑图</summary><div class="field-controls-compact"><button id="field-upload" type="button" disabled>上传障碍</button><button id="field-mcu-plan" type="button" disabled>请求 MCU 规划</button><button id="field-cancel-nav" type="button" disabled>取消任务</button></div><p id="nav-client-status" class="field-message" role="status"></p><p class="field-disabled-note">一键跑图前，请将车摆在所选启停区的停车位，确认朝向并使底盘处于失能状态。按钮会归零、上传场景、规划并开始行驶。</p></details>`;

  function message(text){$('field-message').textContent=text;}
  function guard(fn){return function(...args){try{fn(...args);}catch(e){message(e.message||'操作失败');}};}
  function number(id){const value=$(id).value;if(!value.trim())throw new Error('数值不能为空');const n=Number(value);if(!Number.isFinite(n))throw new Error('请输入有效数值');return n;}
  function persist(){try{localStorage.setItem(KEY,JSON.stringify(scene));}catch{message('自动保存不可用，请保存场景 JSON。');}}
  function commit(next){const checked=P.validate(next);history.push(P.clone(scene));if(history.length>40)history.shift();scene=checked;selected=scene.obstacles.some(o=>o.id===selected)?selected:null;message('');calculate();sync();persist();document.dispatchEvent(new Event('field-scene-change'));}
  function calculate(){offlineResult=H.plan(scene);deviceResult=null;source='offline';result=offlineResult;stageIndex=Math.min(stageIndex,result.stages.length-1);drawBase();renderResults();syncSelection();drawLive();}
  function sync(){
    $('field-zone').value=String(scene.zone);$('field-mode').value=scene.mode;$('field-target-wrap').hidden=scene.mode!=='single';
    $('field-target').innerHTML=scene.map.nodes.map(n=>`<option value="${n.id}">N${n.id} · ${escape(nodeName(n))}</option>`).join('');$('field-target').value=String(scene.target);
    for(const key of ['length','width','margin','yaw'])$('field-'+key).value=String(scene.robot[key]);
    syncSelection();
  }
  function syncSelection(){
    const o=scene.obstacles.find(o=>o.id===selected);$('field-update').disabled=$('field-delete').disabled=!o;
    $('field-selection').textContent=o?'已选择障碍 #'+o.id:'未选中障碍';
    if(o){$('field-ob-x').value=String(Math.round(o.x));$('field-ob-y').value=String(Math.round(o.y));$('field-ob-r').value=String(o.r);}
    $('field-count').textContent=scene.obstacles.length+' / 64';$('field-undo').disabled=!history.length;
    $('field-obstacle-list').innerHTML=scene.obstacles.map(o=>`<button type="button" data-obstacle-select="${o.id}" aria-pressed="${o.id===selected}">#${o.id}</button>`).join('');
  }
  function setTool(value){tool=value;$('field-select').setAttribute('aria-pressed',String(value==='select'));$('field-add-tool').setAttribute('aria-pressed',String(value==='add'));$('field-map').classList.toggle('add-mode',value==='add');}
  function nextId(){return Math.max(0,...scene.obstacles.map(o=>o.id))+1;}
  function add(o){const next=P.clone(scene);next.obstacles.push(o);P.validate(next);selected=o.id;commit(next);}
  function remove(){if(selected===null)return;const next=P.clone(scene);next.obstacles=next.obstacles.filter(o=>o.id!==selected);commit(next);}
  function form(id){return {id,x:number('field-ob-x'),y:number('field-ob-y'),r:number('field-ob-r')};}
  function clamp(p,r){return {x:Math.max(r,Math.min(2400-r,Math.round(p.x))),y:Math.max(r,Math.min(2400-r,Math.round(p.y)))};}
  function point(event){const p=$('field-map').createSVGPoint();p.x=event.clientX;p.y=event.clientY;return p.matrixTransform($('field-world').getScreenCTM().inverse());}
  function text(x,y,value,attributes=''){return `<text transform="translate(${x} ${y}) scale(1 -1)" ${attributes}>${escape(value)}</text>`;}
  function points(values){return values.map(p=>p.x+','+p.y).join(' ');}
  function activeRoads(){
    const stage=result.stages[stageIndex],phase=Number($('field-heading-phase').value);
    return phase===1?stage.roadsAfter:stage.roadsBefore;
  }
  function actionLabel(action,index,stage){
    const p=F.odomToMap(scene.zone,action),node=scene.map.nodes.find(n=>Math.hypot(n.x-p.x,n.y-p.y)<.002);
    const atParking=H.returnToParking(scene,stage)&&action.x===0&&action.y===0;
    const where=atParking?'停车位':node?'N'+node.id:'折线点';
    const label=index===0&&H.departure(scene,stage)?'出库至 ':atParking&&action.type===1?'回库至 ':({1:'平移至 ',2:'原地转向 ',3:'到达确认 '}[action.type]);
    return String(index+1).padStart(2,'0')+' '+label+where+' · '+action.yaw+'°';
  }
  function renderActions(){
    const stage=result.stages[stageIndex],key=source+'-'+stageIndex+'-'+(result.sceneId||'local');
    if(key!==actionStageKey){actionStageKey=key;actionIndex=Math.max(0,stage.actions.findIndex(a=>a.type===2));}
    actionIndex=Math.min(actionIndex,Math.max(0,stage.actions.length-1));
    $('field-heading-summary').textContent='里程计航向 '+stage.fromYaw+'° → '+stage.targetYaw+'° · '+(stage.ok?(stage.turnIndex===0?'出库后在 N'+stage.turnNode+' 调向':stage.turnIndex===1?'在首个中间节点 N'+stage.turnNode+' 调向':'保持航向，无需调向'):'无可行路线')+'。同距优先远离障碍，再比较转向余量。';
    $('field-action-select').innerHTML=stage.actions.map((a,i)=>'<option value="'+i+'">'+escape(actionLabel(a,i,stage))+'</option>').join('');
    $('field-action-select').disabled=!stage.actions.length;$('field-action-select').value=String(actionIndex);
    const action=stage.actions[actionIndex];
    $('field-action-description').textContent=action?({1:'保持该航向平移至世界坐标点',2:'停车后原地转到目标航向',3:'位置与航向到位后才允许工位动作'}[action.type])+' · 里程计 ('+action.x+', '+action.y+') mm':'没有可预览动作。';
    drawPreview();
  }
  function drawPreview(){
    if(!result||!$('field-preview'))return;
    for(const label of $('field-base').querySelectorAll('[data-node] text'))label.style.visibility='';
    const stage=result.stages[stageIndex],action=stage.actions[actionIndex];
    if(!action){$('field-preview').innerHTML='';return;}
    const mapped=F.odomToMap(scene.zone,action),previewNode=scene.map.nodes.find(n=>Math.hypot(n.x-mapped.x,n.y-mapped.y)<.002);
    if(previewNode)for(const label of $('field-base').querySelectorAll('[data-node="'+previewNode.id+'"] text'))label.style.visibility='hidden';
    const p=mapped,yaw=F.odomYawToMap(scene.zone,action.yaw),rad=yaw*Math.PI/180;
    const previewPlace=previewNode?'N'+previewNode.id:H.returnToParking(scene,stage)&&action.x===0&&action.y===0?'停车位':'';
    const poly=P.footprint(p,{...scene.robot,margin:0,yaw}),endX={x:p.x+100*Math.cos(rad),y:p.y+100*Math.sin(rad)},endY={x:p.x-100*Math.sin(rad),y:p.y+100*Math.cos(rad)};
    let html='<g data-action-preview="true" data-type="'+action.type+'" data-yaw="'+action.yaw+'" pointer-events="none">';
    if(action.type===2){const ghost=P.footprint(p,{...scene.robot,margin:0,yaw:F.odomYawToMap(scene.zone,stage.fromYaw)});html+='<circle data-turn-envelope="true" cx="'+p.x+'" cy="'+p.y+'" r="'+H.radius(scene.robot)+'" fill="#efad65" fill-opacity=".07" stroke="#eeb56f" stroke-width="4" stroke-dasharray="18 12"/><polygon points="'+points(ghost)+'" fill="none" stroke="#d5b992" stroke-width="3" stroke-dasharray="12 9"/>';}
    html+='<polygon points="'+points(poly)+'" fill="#eeb56f" fill-opacity=".14" stroke="#ffcd8e" stroke-width="5"/><circle cx="'+p.x+'" cy="'+p.y+'" r="11" fill="#ffdcac"/><line x1="'+p.x+'" y1="'+p.y+'" x2="'+endX.x+'" y2="'+endX.y+'" stroke="#ffcd8e" stroke-width="8" marker-end="url(#start-axis-arrow)"/><line x1="'+p.x+'" y1="'+p.y+'" x2="'+endY.x+'" y2="'+endY.y+'" stroke="#ffcd8e" stroke-width="5"/>';
    html+=text(endX.x+25,endX.y,'X','fill="#ffe0af" text-anchor="middle"')+text(endY.x+25,endY.y,'Y','fill="#ffe0af" text-anchor="middle"')+text(p.x,p.y-H.radius(scene.robot)-80,(previewPlace?previewPlace+' · ':'')+'预览 '+action.yaw+'°','fill="#ffcc88" text-anchor="middle" paint-order="stroke" stroke="#25343b" stroke-width="10"')+'</g>';
    $('field-preview').innerHTML=html;
  }
  function renderResults(){
    const roads=activeRoads(),stage=result.stages[stageIndex],short=['1区','扫码','2区','加工','原料','中心','暂存','N7','N8'];
    $('field-result-status').textContent=result.ok?(scene.mode==='mission'?'8 段参考路线可达':'参考路线可达'):'存在不可达路段';$('field-result-status').className=result.ok?'':'bad';
    const maneuverLength=result.stages.reduce((sum,s)=>{
      const exit=H.departure(scene,s),parking=H.returnToParking(scene,s);
      return sum+(exit?P.distance(...exit):0)+(parking?P.distance(...parking):0);
    },0);
    $('field-stats').textContent=(source==='mcu'?'MCU总长 ':'离线总长 ')+(result.ok?((result.total+maneuverLength)/1000).toFixed(2)+' m':'—')+' · 本航向封路 '+roads.filter(e=>e.blocked).length+'/'+roads.length;
    $('field-stages').innerHTML=result.stages.map(s=>`<button type="button" class="${s.ok?'':'failed'}" data-field-stage="${s.index}" aria-pressed="${s.index===stageIndex}">${String(s.index+1).padStart(2,'0')} ${short[s.from]} → ${short[s.to]}</button>`).join('');
    const exit=H.departure(scene,stage),parking=H.returnToParking(scene,stage);
    $('field-route').textContent=stage.ok?(exit?'停车位 → ':'')+stage.nodes.map((n,i)=>'N'+n+(stage.turnIndex===i?'〔转至 '+stage.targetYaw+'°〕':'')).join(' → ')+(parking?' → 停车位':'')+' / '+stage.edges.map(e=>'E'+Math.abs(e)+(e<0?'−':'+')).join(' → ')+' / '+Math.round(stage.distance)+' mm 路网'+(exit?' + '+Math.round(P.distance(...exit))+' mm 出库':'')+(parking?' + '+Math.round(P.distance(...parking))+' mm 回库':''):stage.reason;
    $('field-odom-route').hidden=source!=='mcu';$('field-odom-route').textContent=source==='mcu'?'MCU里程计点：'+(stage.ok?stage.odomPoints.map(p=>'('+p.x+', '+p.y+')').join(' → '):'无可行路径'):'';
    $('field-blocked').innerHTML=roads.filter(e=>e.blocked).map(e=>`<div><b>E${e.id} / N${e.a} ↔ N${e.b}</b> · ${e.reasons.map(escape).join('；')}</div>`).join('')||'当前参考模型没有封路。';
    $('field-plan-source').textContent=source==='mcu'?'规划：MCU 回传结果':'规划：浏览器离线计算';
    $('field-plan-source').dataset.tone=source==='mcu'?'good':'warn';
    $('field-source-select').value=source;$('field-source-select').querySelector('[value=mcu]').disabled=!deviceResult;
    $('field-map').dataset.mapVersion=scene.map.version;renderActions();
    const select=$('field-stage-select');if(select){select.innerHTML=result.stages.map(s=>`<option value="${s.index}">${String(s.index+1).padStart(2,'0')} ${short[s.from]} → ${short[s.to]}</option>`).join('');select.value=String(stageIndex);}
  }
  function drawBase(){
    if(!result)return;
    const roads=activeRoads(),stage=result.stages[stageIndex],routeIds=new Set(stage.edges.map(Math.abs));
    let html='<rect width="2400" height="2400" fill="#25343b" stroke="#6b8490" stroke-width="4"/><rect width="2400" height="2400" fill="url(#field-grid)"/>';
    for(const [i,f] of scene.map.forbidden.entries())html+=`<rect x="${f.x}" y="${f.y}" width="${f.w}" height="${f.h}" fill="${i<4?'#73643a':'#1a252c'}" stroke="${i<4?'#ad9655':'#4a606b'}" stroke-width="3"/>`+(i<4?text(f.x+f.w/2,f.y+f.h/2,'禁行','fill="#ded3a8" font-size="41" text-anchor="middle" dominant-baseline="middle"'):'');
    html+='<rect x="2100" y="2100" width="300" height="300" fill="#284f79" stroke="#6496c2" stroke-width="3"/><rect x="2100" y="0" width="300" height="300" fill="#284f79" stroke="#6496c2" stroke-width="3"/>';
    html+=text(2360,2335,'1 区','fill="#d8e8f7" font-size="45" text-anchor="end"')+text(2360,65,'2 区','fill="#d8e8f7" font-size="45" text-anchor="end"');
    for(const zone of [1,2]){
      const p=window.StartFrames.profile(zone),ex=window.StartFrames.localToMap(zone,{x:230,y:0}),ey=window.StartFrames.localToMap(zone,{x:0,y:230});
      html+=`<g data-start-zone="${zone}" pointer-events="none" opacity="${zone===scene.zone?1:.55}"><circle cx="${p.x}" cy="${p.y}" r="15" fill="#ffd3a4"/><line x1="${p.x}" y1="${p.y}" x2="${ex.x}" y2="${ex.y}" stroke="#f1a28e" stroke-width="5" marker-end="url(#start-axis-arrow)"/><line x1="${p.x}" y1="${p.y}" x2="${ey.x}" y2="${ey.y}" stroke="#f1a28e" stroke-width="5" marker-end="url(#start-axis-arrow)"/>`+text(ex.x-43,ex.y+6,'X'+zone,'fill="#ffc0ac" text-anchor="middle"')+text(ey.x,ey.y+36,'Y'+zone,'fill="#ffc0ac" text-anchor="middle"')+'</g>';
    }
    if($('field-envelope').checked)for(const road of roads)for(const poly of road.envelopes)html+=`<polygon points="${points(poly)}" fill="${road.blocked?'#ed9d84':'#7fb0bc'}" fill-opacity=".11" stroke="${road.blocked?'#bd806e':'#7297a4'}" stroke-opacity=".3" stroke-width="2"/>`;
    for(const e of roads)html+=`<polyline points="${points(e.points)}" fill="none" stroke="${e.blocked?'#ef947e':'#7696a3'}" stroke-width="${e.blocked?9:7}" ${e.blocked?'stroke-dasharray="25 17"':''}/>`;
    const exit=H.departure(scene,stage),parking=H.returnToParking(scene,stage);
    if(exit)html+=`<polyline data-start-departure="true" points="${points(exit)}" fill="none" stroke="#77ddd8" stroke-width="13" marker-end="url(#field-arrow)"/>`;
    if(stage.ok)for(const signed of stage.edges){const road=roads.find(e=>e.id===Math.abs(signed)),p=signed>0?road.points:road.points.slice().reverse();html+=`<polyline points="${points(p)}" fill="none" stroke="#77ddd8" stroke-width="13" marker-end="url(#field-arrow)"/>`;}
    if(parking)html+=`<polyline data-parking-return="true" points="${points(parking)}" fill="none" stroke="#77ddd8" stroke-width="13" marker-end="url(#field-arrow)"/>`;
    for(const road of roads){const a=road.points[0],b=road.points.at(-1);html+=`<polyline data-road="${road.id}" points="${points(road.points)}" fill="none" stroke="transparent" stroke-width="65"/>`+text((a.x+b.x)/2+32,(a.y+b.y)/2-24,'E'+road.id,`pointer-events="none" fill="${road.blocked?'#ffb39f':routeIds.has(road.id)?'#b2f2e5':'#adc1cb'}" font-size="34" paint-order="stroke" stroke="#25343b" stroke-width="12"`);}
    for(const n of scene.map.nodes){const chosen=n.id===stage.from||n.id===stage.to;html+=`<g data-node="${n.id}"><circle cx="${n.x}" cy="${n.y}" r="${chosen?34:25}" fill="${chosen?'#77ddd8':'#22323b'}" stroke="${chosen?'#bafbe4':'#b2c6cf'}" stroke-width="4"/>`+text(n.x,n.y,n.id,'pointer-events="none" fill="'+(chosen?'#17372c':'#dae6ed')+'" font-size="31" text-anchor="middle" dominant-baseline="central"')+text(n.x,n.y-65,nodeName(n),'pointer-events="none" fill="#d2dee4" font-size="34" text-anchor="middle" paint-order="stroke" stroke="#25343b" stroke-width="11"')+'</g>';}
    for(const o of scene.obstacles)html+=`<g class="field-obstacle" data-field-obstacle="${o.id}"><circle cx="${o.x}" cy="${o.y}" r="${Math.max(o.r,52)}" fill="transparent"/>${o.id===selected?`<circle cx="${o.x}" cy="${o.y}" r="${o.r+22}" fill="none" stroke="#f9c970" stroke-width="5"/>`:''}<circle cx="${o.x}" cy="${o.y}" r="${o.r}" fill="#030a0f" stroke="#e4b675" stroke-width="5"/>${text(o.x+o.r+24,o.y-o.r-21,'#'+o.id,'fill="#f0c78a" font-size="34" paint-order="stroke" stroke="#25343b" stroke-width="10" pointer-events="none"')}</g>`;
    if(stage.ok&&stage.turnIndex>=0){const n=scene.map.nodes[stage.turnNode];html+='<circle data-turn-node="'+stage.turnNode+'" cx="'+n.x+'" cy="'+n.y+'" r="57" fill="none" stroke="#ffc27c" stroke-width="6"/>'; }
    $('field-base').innerHTML=html;
    let axes='';for(let v=0;v<=2400;v+=400)axes+=`<text x="2440" y="${2400-v+10}" fill="#91a7b2" font-size="32">${v}</text><text x="${v}" y="2480" text-anchor="middle" fill="#91a7b2" font-size="32">${v}</text>`;
    $('field-axes').innerHTML=axes+'<text x="2440" y="-40" fill="#b0c4cd" font-size="36">Y↑</text><text x="2500" y="2480" fill="#b0c4cd" font-size="36">X→</text>';
  }
  function transformed(values){const t=display.yaw*Math.PI/180,c=Math.cos(t),s=Math.sin(t);return {x:display.x+c*values[0]-s*values[1],y:display.y+s*values[0]+c*values[1],yaw:(values[2]||0)+display.yaw};}
  function drawLive(){
    const state=live.status,available=Boolean(live.connected&&state&&state.valid);
    $('field-overlay').disabled=!available;
    if(!available){aligned=false;$('field-overlay').checked=false;}
    $('field-live-source').textContent=available?'车辆：MCU 里程计':'车辆：'+(live.connected?'等待有效反馈':'未连接');
    $('field-live-source').dataset.tone=available?'good':'';
    $('field-live').innerHTML='';
    if(!available||!aligned){$('map-hint').textContent='参考地图 · X→ / Y↑ · '+(available?'未叠加设备位姿':'等待设备反馈');$('field-alignment').textContent=available?'已收到设备位姿；核对显示变换后勾选叠加。':'未连接或反馈无效；不显示模拟车辆。';return;}
    const pose=transformed(state.pose),inside=pose.x>=0&&pose.x<=2400&&pose.y>=0&&pose.y<=2400;
    $('field-alignment').textContent=(startAligned?'出发区对齐 · 场地 X ':'仅显示变换 · 场地 X ')+pose.x.toFixed(1)+' / Y '+pose.y.toFixed(1)+' / 航向 '+pose.yaw.toFixed(1)+'°'+(inside?'':' · 反馈超出场地');
    $('map-hint').textContent=(source==='mcu'?'设备轨迹已叠加 · 路线来自MCU，仅计算':'设备轨迹已叠加 · 绿色方案为离线计算');
    const trace=live.trace.map(transformed);let html='';
    if(trace.length)html+=`<polyline data-device-trace="true" points="${points(trace)}" fill="none" stroke="#9bcaef" stroke-width="7" stroke-dasharray="14 10"/>`;
    if(live.goal){const goal=transformed(live.goal);html+=`<rect data-device-goal="true" x="${goal.x-20}" y="${goal.y-20}" width="40" height="40" fill="none" stroke="#f0c47e" stroke-width="6"/>`;}
    if(inside){const poly=P.footprint(pose,{...scene.robot,margin:0,yaw:pose.yaw});const angle=pose.yaw*Math.PI/180,front={x:pose.x+Math.cos(angle)*scene.robot.length*.38,y:pose.y+Math.sin(angle)*scene.robot.length*.38};html+=`<g data-device-pose="true" data-x="${pose.x}" data-y="${pose.y}" data-yaw="${pose.yaw}"><polygon points="${points(poly)}" fill="#7fbde6" fill-opacity=".18" stroke="#b7def6" stroke-width="5"/><line x1="${pose.x}" y1="${pose.y}" x2="${front.x}" y2="${front.y}" stroke="#d5efff" stroke-width="12"/><circle cx="${front.x}" cy="${front.y}" r="14" fill="#e6f7ff"/></g>`;}
    $('field-live').innerHTML=html;
  }
  function invalidateAlignment(){startAligned=false;aligned=false;$('field-overlay').checked=false;drawLive();}
  function clearDevicePlan(){deviceResult=null;source='offline';if(offlineResult){result=offlineResult;stageIndex=Math.min(stageIndex,result.stages.length-1);drawBase();renderResults();drawLive();}}
  function setDevicePlan(data){
    const stages=data.stages.map((stage,i)=>{
      const base=offlineResult.stages[i],roads=phase=>(phase?base.roadsAfter:base.roadsBefore).map(e=>({...e,blocked:stage.blocked[phase].includes(e.id),reasons:stage.blocked[phase].includes(e.id)?['MCU判定该航向封锁']:[]}));
      return {...base,...stage,roadsBefore:roads(0),roadsAfter:roads(1)};
    });
    deviceResult={...offlineResult,stages,ok:stages.every(s=>s.ok),failed:stages.filter(s=>!s.ok).map(s=>s.index),total:stages.reduce((n,s)=>n+(s.ok?s.distance:0),0),sceneId:data.sceneId};
    source='mcu';result=deviceResult;stageIndex=Math.min(stageIndex,result.stages.length-1);drawBase();renderResults();drawLive();
  }
  function setOdomFrame(zone){
    if(zone===null){display={x:0,y:0,yaw:0};invalidateAlignment();return;}
    const p=window.StartFrames.profile(zone);display={x:p.x,y:p.y,yaw:F.odomMapYaw};startAligned=true;aligned=true;
    $('field-origin-x').value=String(p.x);$('field-origin-y').value=String(p.y);$('field-origin-yaw').value=String(F.odomMapYaw);$('field-overlay').checked=true;drawLive();
  }
  window.FieldView=Object.freeze({setOdomFrame,update(value){live=value;drawLive();},invalidateAlignment,getScene:()=>P.clone(scene),clearDevicePlan,setDevicePlan});
  $('field-source-select').addEventListener('change',()=>{source=$('field-source-select').value;result=source==='mcu'&&deviceResult?deviceResult:offlineResult;drawBase();renderResults();drawLive();});

  document.addEventListener('change',event=>{if(event.target.id==='field-stage-select'){stageIndex=Number(event.target.value);drawBase();renderResults();}});
  $('field-zone').addEventListener('change',guard(()=>{const zone=Number($('field-zone').value),yaw=F.wrap(scene.robot.yaw-F.profile(scene.zone).yaw+F.profile(zone).yaw);commit({...scene,zone,robot:{...scene.robot,yaw}});}));
  $('field-mode').addEventListener('change',guard(()=>{stageIndex=0;commit({...scene,mode:$('field-mode').value});}));
  $('field-target').addEventListener('change',guard(()=>commit({...scene,target:Number($('field-target').value)})));
  $('field-plan').addEventListener('click',guard(()=>{calculate();message('浏览器离线规划完成；未向 MCU 发送指令。');}));
  $('field-select').addEventListener('click',()=>setTool('select'));$('field-add-tool').addEventListener('click',()=>setTool('add'));
  $('field-add').addEventListener('click',guard(()=>add(form(nextId()))));
  $('field-update').addEventListener('click',guard(()=>{if(selected===null)return;const next=P.clone(scene);next.obstacles=next.obstacles.map(o=>o.id===selected?form(o.id):o);commit(next);}));
  $('field-delete').addEventListener('click',guard(remove));
  $('field-obstacle-list').addEventListener('click',event=>{const b=event.target.closest('[data-obstacle-select]');if(!b)return;selected=Number(b.dataset.obstacleSelect);setTool('select');syncSelection();drawBase();});
  $('field-stages').addEventListener('click',event=>{const b=event.target.closest('[data-field-stage]');if(!b)return;stageIndex=Number(b.dataset.fieldStage);drawBase();renderResults();});
  $('field-envelope').addEventListener('change',drawBase);
  $('field-heading-phase').addEventListener('change',()=>{drawBase();renderResults();});
  $('field-action-select').addEventListener('change',()=>{actionIndex=Number($('field-action-select').value);renderActions();});
  $('field-apply-robot').addEventListener('click',guard(()=>{const next=P.clone(scene);for(const key of ['length','width','margin','yaw'])next.robot[key]=number('field-'+key);commit(next);}));
  $('field-reset').addEventListener('click',guard(()=>{selected=null;stageIndex=0;commit(P.defaultScene());setTool('select');}));
  $('field-undo').addEventListener('click',()=>{if(!history.length)return;scene=history.pop();selected=null;stageIndex=0;calculate();sync();persist();document.dispatchEvent(new Event('field-scene-change'));});
  document.querySelectorAll('[data-field-example]').forEach(button=>button.addEventListener('click',guard(()=>{const next=P.clone(scene),kind=button.dataset.fieldExample;const qr=next.map.nodes[1];next.obstacles=kind==='clear'?[]:[{id:1,x:kind==='road'?1650:kind==='junction'?1200:qr.x,y:kind==='unreachable'?qr.y:1200,r:25}];selected=null;commit(next);})));
  $('field-export').addEventListener('click',()=>{const blob=new Blob([JSON.stringify(scene,null,2)],{type:'application/json'}),url=URL.createObjectURL(blob),a=document.createElement('a');a.href=url;a.download='27gongxun-场景.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),2000);});
  $('field-import').addEventListener('click',()=>{$('field-file').value='';$('field-file').click();});
  $('field-file').addEventListener('change',async()=>{const file=$('field-file').files[0];if(!file)return;try{if(file.size>300000)throw new Error('场景文件最多300 KB');const next=P.validate(P.upgradeScene(JSON.parse(await file.text())));selected=null;stageIndex=0;commit(next);message('场景已导入；X→ / Y↑，底层坐标未改变。');}catch(e){message('导入失败：'+e.message);}});
  $('field-overlay').addEventListener('change',()=>{aligned=$('field-overlay').checked;drawLive();});
  $('field-apply-display').addEventListener('click',guard(()=>{const next={x:number('field-origin-x'),y:number('field-origin-y'),yaw:number('field-origin-yaw')};if(Math.abs(next.x)>10000||Math.abs(next.y)>10000||Math.abs(next.yaw)>180)throw new Error('显示原点范围±10000 mm，旋转范围±180°');document.dispatchEvent(new Event('start-frame-display-override'));display=next;startAligned=false;drawLive();message('显示变换已应用，未发送设备命令。');}));
  $('field-map').addEventListener('pointerdown',guard(event=>{
    if(event.button!==0)return;const p=point(event);if(p.x<0||p.x>2400||p.y<0||p.y>2400)return;
    const obstacle=event.target.closest('[data-field-obstacle]');
    if(obstacle){selected=Number(obstacle.dataset.fieldObstacle);const o=scene.obstacles.find(v=>v.id===selected);drag={id:selected,pointer:event.pointerId,start:P.clone(scene),dx:o.x-p.x,dy:o.y-p.y,moved:false};$('field-map').setPointerCapture(event.pointerId);syncSelection();drawBase();event.preventDefault();return;}
    if(tool==='add'){const r=number('field-ob-r');if(r<5||r>200)throw new Error('半径范围5～200 mm');add({id:nextId(),...clamp(p,r),r});return;}
    const road=event.target.closest('[data-road]'),node=event.target.closest('[data-node]');
    if(road){const e=activeRoads().find(e=>e.id===Number(road.dataset.road));$('field-detail').textContent='E'+e.id+' · '+Math.round(e.length)+' mm · '+(e.blocked?e.reasons.join('；'):'当前模型可通行');}
    else if(node){const n=scene.map.nodes[Number(node.dataset.node)];$('field-detail').textContent='N'+n.id+' '+n.name+' · X '+n.x+' / Y '+n.y+' mm';}
    else{selected=null;syncSelection();drawBase();}
  }));
  $('field-map').addEventListener('pointermove',event=>{const p=point(event);$('field-cursor').textContent=p.x>=0&&p.x<=2400&&p.y>=0&&p.y<=2400?'X '+Math.round(p.x)+' / Y '+Math.round(p.y)+' mm':'X — / Y — mm';if(!drag||event.pointerId!==drag.pointer)return;const o=scene.obstacles.find(o=>o.id===drag.id),pos=clamp({x:p.x+drag.dx,y:p.y+drag.dy},o.r);if(pos.x===o.x&&pos.y===o.y)return;if(!drag.moved){history.push(drag.start);if(history.length>40)history.shift();drag.moved=true;}o.x=pos.x;o.y=pos.y;calculate();syncSelection();document.dispatchEvent(new Event('field-scene-change'));});
  function endDrag(event){if(!drag||event.pointerId!==drag.pointer)return;const pointer=drag.pointer;drag=null;if($('field-map').hasPointerCapture(pointer))$('field-map').releasePointerCapture(pointer);persist();}
  for(const type of ['pointerup','pointercancel','lostpointercapture'])$('field-map').addEventListener(type,endDrag);
  document.addEventListener('keydown',event=>{if(event.target.closest?.('input,select,textarea'))return;if(event.key==='Delete'&&selected!==null){event.preventDefault();remove();}if((event.ctrlKey||event.metaKey)&&event.key.toLowerCase()==='z'){event.preventDefault();$('field-undo').click();}});
  calculate();sync();
})();
