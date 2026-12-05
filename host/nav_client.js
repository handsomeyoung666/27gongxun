/* Shares the original SerialLink. The MCU runs routes after one explicit start. */
(function(){
  'use strict';
  const $=id=>document.getElementById(id),P=window.Planner,H=window.HeadingPlanner,N=window.NavProtocol;
  let hooks=null,live={connected:false,stationary:false},capability=null,probing=false,busy=false,epoch=0,session=0,activeId=null,uploaded=null;
  let automatic=false,executing=false;
  let nextId=Date.now()%999999998+1;
  const errors=['','输入无效','地图不一致','障碍未收齐','场景校验失败','存在无路任务段','规划或上传超时','规划已取消','底盘不处于静止失能状态','通信会话已结束'];
  function status(text,showRun=automatic){
    $('nav-client-status').textContent=text;
    if(showRun)$('field-run-progress').textContent=text;
  }
  function emit(){queueMicrotask(()=>document.dispatchEvent(new Event('nav-client-state')));}
  function scene(){return P.validate(N.normalize(window.FieldView.getScene()));}
  function matches(){try{return capability&&N.mapChecksum(scene())===capability.map;}catch{return false;}}
  function buttons(){
    const can=live.connected&&live.stationary&&!live.manualBusy&&!!capability&&matches();
    $('field-upload').disabled=busy||automatic||!can;
    $('field-mcu-plan').disabled=busy||automatic||!can||!uploaded;
    $('field-run').disabled=busy||automatic||!can||!capability.run||!live.valid;
    $('field-run').textContent=executing?'正在跑图…':automatic?'正在准备…':'一键跑图';
    $('field-cancel-nav').disabled=!live.connected||(!automatic&&!busy&&!uploaded);
  }
  function invalidate(text,send=false){
    const old=activeId,wasAutomatic=automatic;
    epoch++;busy=automatic=executing=false;activeId=null;uploaded=null;
    if(wasAutomatic)window.StartFrameUI.cancelPending();
    window.FieldView.clearDevicePlan();
    if(text)status(text,wasAutomatic);
    buttons();emit();
    if(send&&old&&live.connected&&hooks)void hooks.request('NAVCANCEL '+old).catch(()=>{});
  }
  async function probe(){
    if(probing||!hooks||!live.connected)return;probing=true;const token=session;
    try{const values=await hooks.request('NAVINFO','NAVINFO');if(token!==session)return;if(values.length!==8||values[0]!==3||values[5]!==1||values[6]!==9||values[7]!==66||values.some(n=>!Number.isInteger(n))||values[1]<0||values[1]>65535||values[2]<0||values[2]>65535||values[3]!==64||values[4]!==8)throw new Error('导航接口不匹配，请使用含出库动作的配套 v3 固件');const policy=await hooks.request('NAVPOLICY','NAVPOLICY');if(token!==session)return;if(policy.length!==1||policy[0]!==H.policyVersion)throw new Error('规划规则不匹配，请更新配套固件');let run=false;
      try{const info=await hooks.request('NAVRUNINFO','NAVRUNINFO');run=info.length===1&&info[0]===1;}
      catch(error){if(error.deviceCode!==6)throw error;}
      if(token!==session)return;
      capability={map:((values[1]<<16)|values[2])>>>0,run};status(matches()?'导航及同距择优接口已就绪；底盘失能、空闲后可上传。':'网页与固件地图不同，请恢复默认地图或更新固件地图。');}
    catch(error){if(token===session){capability=false;status(error.deviceCode===6?'当前固件不支持配套导航/同距择优接口，请更新固件。':'导航能力查询失败：'+error.message);}}
    finally{if(token===session){probing=false;buttons();}}
  }
  function check(token){if(token!==epoch||!live.connected)throw new Error('本次规划操作已失效');}
  const delay=ms=>new Promise(resolve=>setTimeout(resolve,ms));
  async function request(command,expected='OK',token=epoch){
    for(let attempt=0;attempt<3;attempt++){
      check(token);
      try{const values=await hooks.request(command,expected);check(token);return values;}
      catch(error){check(token);if(attempt===2||(error.deviceCode!==9&&!error.message.includes('超时')))throw error;await delay(40);}
    }
  }
  async function uploadScene(snapshot,token){
    const id=nextId;
    nextId=nextId===999999999?1:nextId+1;
    activeId=id;uploaded=null;window.FieldView.clearDevicePlan();
    status('上传场景 #'+id+' · 0 / '+snapshot.obstacles.length);
    await request(N.begin(id,snapshot),'OK',token);
    for(const [i,o] of snapshot.obstacles.entries()){
      await request(N.obstacle(id,i,o,snapshot.zone),'OK',token);
      status('上传场景 #'+id+' · '+(i+1)+' / '+snapshot.obstacles.length);
    }
    await request(N.commit(id,snapshot),'OK',token);
    uploaded={id,scene:snapshot};
  }
  async function upload(){
    if($('field-upload').disabled)return;
    const token=epoch;
    busy=true;buttons();emit();
    try{
      await uploadScene(scene(),token);
      status('障碍已完整提交并校验，可请求 MCU 规划。');
    }catch(error){if(token===epoch)invalidate('上传失败：'+error.message,true);}
    finally{if(token===epoch){busy=false;buttons();emit();}}
  }
  async function planScene(token){
      const {id,scene:snapshot}=uploaded;
      await request(['NAVPLAN',id,snapshot.mode==='mission'?1:0,snapshot.target].join(' '),'OK',token);
      const deadline=performance.now()+7000;let progress;
      for(;;){
        progress=N.state(await request('NAVSTATE '+id,'NAVSTATE',token),id);status('MCU计算 · '+progress.completed+' / '+progress.total);
        if(progress.state===4||progress.state===5)break;
        if(progress.state===6)throw new Error(errors[progress.error]||'MCU取消了规划');
        if(performance.now()>=deadline)throw new Error('等待MCU规划完成超时');
        await delay(100);check(token);
      }
      const total=snapshot.mode==='mission'?8:1;
      if(!progress.valid||progress.completed!==total||progress.total!==total||![0,5].includes(progress.error))throw new Error(errors[progress.error]||'MCU没有有效完整结果');
      const stages=[];for(let index=0;index<total;index++){
        const blocked=[];for(const phase of [0,1])blocked.push(N.block(await request('NAVBLOCK '+id+' '+index+' '+phase,'NAVBLOCK',token),id,index,phase,snapshot));
        const stage=N.route(await request('NAVPATH '+id+' '+index,'NAVPATH',token),id,index,snapshot,blocked);
        stage.odomPoints=[];let offset=0;
        do{
          const page=N.points(await request('NAVPOINTS '+id+' '+index+' '+offset,'NAVPOINTS',token),id,index,offset,stage,snapshot);
          stage.odomPoints.push(...page.points);offset+=page.points.length;
          if(offset>=page.total)break;
        }while(true);
        stage.actions=[];offset=0;
        do{const page=N.actions(await request('NAVACTS '+id+' '+index+' '+offset,'NAVACTS',token),id,index,offset,stage,snapshot);stage.actions.push(...page.actions);offset+=page.actions.length;if(offset>=page.total)break;}while(true);
        stages.push(stage);
      }
      const failed=stages.reduce((bits,s,i)=>bits|(s.ok?0:1<<i),0);
      if(failed!==progress.failed||(failed?progress.state!==5||progress.error!==5:progress.state!==4||progress.error!==0))throw new Error('MCU任务完成状态与路线不一致');
      check(token);
      const local=H.plan(snapshot),same=stages.every((s,i)=>{const t=local.stages[i];return s.ok===t.ok&&s.turnIndex===t.turnIndex&&Math.abs(s.distance-t.distance)<.002&&JSON.stringify(s.blocked)===JSON.stringify(t.blocked)&&JSON.stringify(s.edges)===JSON.stringify(t.edges);});
      if(!same)throw new Error('MCU与离线的路线或同距择优结果不一致');
      window.FieldView.setDevicePlan({sceneId:id,stages});
      hooks.log?.('MCU规划结果 scene='+id+' failed='+failed);
      return !failed;
  }
  async function plan(){
    if($('field-mcu-plan').disabled||!uploaded)return;
    const token=epoch;
    busy=true;buttons();emit();
    try{
      const ok=await planScene(token);
      status((ok?'MCU规划完成，路线与动作已校验。':'MCU完整结果：存在无路任务段。')+' 未执行运动。');
    }catch(error){if(token===epoch)invalidate('MCU规划失败：'+error.message,true);}
    finally{if(token===epoch){busy=false;buttons();emit();}}
  }

  async function runOnce(){
    if($('field-run').disabled||document.hidden)return;
    let snapshot;
    try{
      snapshot=scene();
      const F=window.StartFrames;
      if(Math.abs(F.wrap(F.mapYawToOdom(snapshot.zone,snapshot.robot.yaw)-F.startYaw(snapshot.zone)))>0.5){
        throw new Error('初始航向与所选停车位不一致，请恢复该区的初始航向。');
      }
    }catch(error){status(error.message,true);return;}
    const zero=window.StartFrameUI.confirm();
    const token=epoch;
    automatic=true;buttons();emit();
    status('正在确认停车位并归零…');
    try{
      if(!await zero)throw new Error('未收到归零确认，车辆未启动。');
      check(token);
      await uploadScene(snapshot,token);
      if(!await planScene(token)){
        status('存在无路任务段，本次未使能底盘。');
        return;
      }
      check(token);
      const id=uploaded.id;
      executing=true;buttons();
      status('规划通过，正在等待底盘使能…');
      await request('NAVRUN '+id,'OK',token);
      for(;;){
        const result=await request('NAVRUNSTATE '+id,'NAVRUNSTATE',token);
        if(result.length!==6||result[0]!==id||result.some(n=>!Number.isInteger(n)))throw new Error('MCU执行状态无效');
        const [,state,error,stage,total,action]=result;
        if(state===4){status('跑图完成，底盘已到达终点。');return;}
        if(state===5){status('MCU已取消跑图。');return;}
        if(state===6){status('MCU已中止跑图，错误 '+error+'。');return;}
        if(state===1)status('规划通过，正在等待底盘使能…');
        else if(state===7)status('已到工位 · 第 '+(stage+1)+' / '+total+' 段 · 等待机械臂动作');
        else if(state===2||state===3)status('跑图中 · 第 '+(stage+1)+' / '+total+' 段 · 动作 '+(action+1));
        else throw new Error('未知的 MCU 执行状态');
        await delay(200);check(token);
      }
    }catch(error){
      if(token===epoch){
        const text='一键跑图中止：'+error.message;
        if(executing&&live.connected)await hooks.stop(text);
        else invalidate(text,true);
      }
    }finally{
      if(token===epoch){
        automatic=executing=false;uploaded=null;activeId=null;
        buttons();emit();
      }
    }
  }
  $('field-run').addEventListener('click',()=>void runOnce());
  $('field-upload').addEventListener('click',()=>void upload());$('field-mcu-plan').addEventListener('click',()=>void plan());
  function cancelFromPage(text){
    if(executing&&live.connected&&hooks)void hooks.stop(text);
    else invalidate(text,true);
  }
  $('field-cancel-nav').addEventListener('click',()=>cancelFromPage('本次任务已取消。'));
  document.addEventListener('field-scene-change',()=>{
    cancelFromPage('场景已修改，本次任务已取消。');
    if(capability&&!matches())status('网页与固件地图不同；当前场景仅可离线规划。');
  });
  window.NavClient=Object.freeze({
    bind(value){hooks=value;},isBusy(){return busy||automatic;},
    cancel(text='规划已取消。'){invalidate(text,false);},
    sessionReset(){session++;capability=null;probing=false;invalidate('等待查询MCU导航能力。',false);},
    update(value){const previous=live.connected;live={connected:!!value.connected,stationary:value.mode===1&&value.phase===0&&!value.shutdown,valid:!!value.valid,manualBusy:!!value.manualBusy};if(previous&&!live.connected){session++;capability=null;probing=false;invalidate('通信已断开，规划结果已失效。');}else if(live.connected&&!live.stationary&&activeId&&!executing){invalidate('底盘状态改变，本次静止规划已取消。',true);}buttons();if(live.connected&&capability===null&&!probing)void probe();}
  });
  status('连接后查询 MCU 规划能力；上传和计算仅在静止失能状态进行。');buttons();
})();
