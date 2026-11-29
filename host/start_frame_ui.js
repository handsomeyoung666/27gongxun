/* Aligns the selected parking position and waits for a fresh zero-pose report. */
(function(){
  'use strict';
  const F=window.StartFrames,$=id=>document.getElementById(id);
  let hooks=null,live={connected:false},calibrated=null,pending=null,epoch=0;
  let selectedZone=window.FieldView.getScene().zone;
  const card=document.createElement('section');card.className='card start-card';
  card.innerHTML=`<div class="card-head"><h2>出发区坐标</h2><span class="badge" id="start-frame-state">未确认</span></div>
    <div class="start-summary"><strong id="start-frame-profile"></strong><span id="start-map-origin"></span></div>
    <div class="start-actions"><button id="start-apply" type="button" disabled>确认停车位置并归零</button><button id="start-forget" class="quiet" type="button" disabled>取消对齐</button></div>
    <p id="start-frame-status" class="hint" role="status">按图摆车后确认。两区初始里程计均为 (0, 0, 0°)。</p>
    <p id="start-frame-pose" class="hint start-pose">局部 X — / Y — · 地图 X — / Y —</p>`;
  $('panel-control').prepend(card);
  const coord=document.createElement('div');coord.className='target-coordinate';
  coord.innerHTML=`<label>目标坐标<select id="target-frame"><option value="odom">MCU 里程计</option><option value="local">出发区局部</option><option value="map">固定地图</option></select></label><span id="target-frame-hint">直接使用 MCU 坐标。</span>`;
  document.querySelector('.target-fields').before(coord);
  document.querySelector('[aria-labelledby="nav-title"] .field-disabled-note').textContent='局部/地图目标经起点变换后发送；手动前进、左移仍按车体方向。';

  function zone(){return window.FieldView.getScene().zone;}
  function valid(){return calibrated!==null&&calibrated===zone();}
  function invalidate(text='起点对齐已取消。'){
    epoch++;calibrated=null;
    pending?.resolve(false);pending=null;window.FieldView.setOdomFrame(null);
    $('start-frame-status').textContent=text;render();
  }
  function mode(){return $('target-frame').value;}
  function canTarget(){return mode()==='odom'||valid();}
  function render(){
    const p=F.profile(zone()),available=valid()&&live.connected&&live.valid;
    $('start-frame-profile').textContent=p.name;
    $('start-map-origin').textContent=`地图中心 (${p.x}, ${p.y}) mm · 初始航向 0°（里程计）`;
    $('start-frame-state').textContent=pending?'等待回读':valid()?'已对齐':'未确认';
    $('start-frame-state').dataset.tone=valid()?'good':pending?'warn':'';
    $('start-apply').disabled=!!pending||!hooks||!live.connected||live.mode!==1||live.phase!==0||live.shutdown||live.busy||window.NavClient.isBusy();
    $('start-forget').disabled=!calibrated&&!pending;
    const kind=mode(),label=kind==='map'?'地图':kind==='local'?'局部':'里程计';
    document.querySelector('label[for="target-x"]').firstChild.nodeValue=`${label} X `;
    document.querySelector('label[for="target-y"]').firstChild.nodeValue=`${label} Y `;
    document.querySelector('label[for="target-yaw"]').firstChild.nodeValue=`${label}航向 `;
    $('target-yaw').title=kind==='local'?'局部 X 正方向为 0°，朝局部 Y 正方向为正；将按出发区换算。':kind==='map'?'地图 X 正方向为 0°，逆时针为正。':'里程计初始车头为 0°，逆时针为正。';
    $('target-frame-hint').textContent=kind==='odom'?'直接使用 MCU 坐标。':!valid()?'请先确认当前出发区的停车位置。':kind==='local'?`${p.name}；航向从局部 +X 朝 +Y 为正。`:'地图 X→ / Y↑；航向逆时针为正。';
    if(available){
      const o={x:live.pose[0],y:live.pose[1]},l=F.odomToLocal(calibrated,o),m=F.odomToMap(calibrated,o);
      $('start-frame-pose').textContent=`局部 X ${l.x.toFixed(1)} / Y ${l.y.toFixed(1)} · 地图 X ${m.x.toFixed(1)} / Y ${m.y.toFixed(1)} mm`;
    }else $('start-frame-pose').textContent='局部 X — / Y — · 地图 X — / Y —';
  }
  function update(value){
    live=value;
    if((pending||calibrated)&&!value.connected){invalidate('连接已结束，请重新确认停车位置。');return;}
    if(calibrated&&(!value.world||!value.valid)){invalidate('里程计基准已失效，请重新确认停车位置。');return;}
    if(pending){
      if(performance.now()>pending.deadline){invalidate('归零回读未确认，请核对车辆位置后重试。');return;}
      if(pending.acked&&value.valid&&value.world&&value.seq!==pending.sequence&&value.phase===0&&
          Math.hypot(value.pose[0],value.pose[1])<=1&&Math.abs(F.wrap(value.pose[2]))<=0.5){
        calibrated=pending.zone;pending.resolve(true);pending=null;window.FieldView.setOdomFrame(calibrated);
        $('start-frame-status').textContent='已收到归零后的有效里程计；按所选出发区对齐地图。车辆实际摆放由你核对。';
      }
    }
    render();
  }
  async function apply(){
    if($('start-apply').disabled)return false;
    const token=++epoch;calibrated=null;
    const confirmed=new Promise(resolve=>{
      pending={zone:zone(),sequence:live.seq,acked:false,deadline:performance.now()+4000,resolve};
    });
    const timer=setTimeout(()=>{if(token===epoch&&pending)invalidate('等待归零回读超时。');},4000);
    void confirmed.then(()=>clearTimeout(timer));
    window.FieldView.setOdomFrame(null);window.NavClient.cancel('起点已重新确认，请重新上传规划场景。');
    $('start-frame-status').textContent='正在请求 POSE (0,0,0°)，等待固件接收及新里程计回读……';render();
    const accepted=await hooks.zero();if(token!==epoch)return false;
    if(!accepted){invalidate('归零未确认，本次坐标对齐无效。');return false;}
    pending.acked=true;update(live);hooks.refresh();
    return confirmed;
  }
  function target(x,y,yaw){
    const kind=mode();if(!canTarget())throw new Error('请先确认出发区停车位置，再使用局部或地图目标');
    const point={x,y},result=kind==='map'?F.mapToOdom(calibrated,point):kind==='local'?F.localToOdom(calibrated,point):point;
    return {...result,yaw:yaw===null?null:kind==='map'?F.mapYawToOdom(calibrated,yaw):kind==='local'?F.localYawToOdom(calibrated,yaw):yaw};
  }
  $('start-apply').addEventListener('click',()=>void apply());
  $('start-forget').addEventListener('click',()=>{invalidate();hooks?.refresh();});
  $('target-frame').addEventListener('change',()=>{render();hooks?.refresh();});
  document.addEventListener('field-scene-change',()=>{
    if(selectedZone!==zone()){selectedZone=zone();invalidate('出发区已切换；尚未发送设备指令，请按新出发区摆车后确认。');hooks?.refresh();}
  });
  document.addEventListener('start-frame-display-override',()=>{invalidate('已改用手动显示变换；出发区目标对齐已取消。');hooks?.refresh();});
  window.StartFrameUI=Object.freeze({bind(value){hooks=value;render();},update,invalidate,confirm:apply,target,canTarget,isPending:()=>!!pending,isAligned:valid,zone:()=>calibrated,cancelPending(){if(pending)invalidate('本次归零对齐已取消。');}});
  render();
})();
