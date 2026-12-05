/* Navigation wire contract v3: obstacles, robot yaw and NAVPOINTS use odometry coordinates. */
(function(root,factory){const value=factory(typeof module==='object'&&module.exports?require('./start_frames.js'):root.StartFrames,typeof module==='object'&&module.exports?require('./heading_planner.js'):root.HeadingPlanner);if(typeof module==='object'&&module.exports)module.exports=value;else root.NavProtocol=value;})(globalThis,function(F,H){
  'use strict';
  const q=n=>n<0?-Math.round(-n*1000):Math.round(n*1000);
  function crc32(words){let crc=0xffffffff;for(let word of words){word>>>=0;for(let byte=0;byte<4;byte++){crc^=word&255;word>>>=8;for(let bit=0;bit<8;bit++)crc=(crc>>>1)^((crc&1)?0xedb88320:0);}}return (crc^0xffffffff)>>>0;}
  function halves(value){return [value>>>16,value&65535];}
  function mapChecksum(scene){const m=scene.map,words=[3,q(m.size),m.nodes.length];for(const n of m.nodes)words.push(n.id,q(n.x),q(n.y));words.push(m.edges.length);for(const e of m.edges){words.push(e.id,e.a,e.b,e.points.length);for(const p of e.points)words.push(q(p.x),q(p.y));}words.push(m.forbidden.length);for(const a of m.forbidden)words.push(q(a.x),q(a.y),q(a.w),q(a.h));words.push(0,0,q(m.size),q(m.size),2);for(const zone of [1,2]){const f=F.profile(zone);words.push(zone,q(f.x),q(f.y),q(f.yaw));}words.push(q(F.odomMapYaw),F.stationHeadings.length);for(const h of F.stationHeadings)words.push(h.node,q(h.yaw));return crc32(words);}
  function normalize(scene){const copy=JSON.parse(JSON.stringify(scene));for(const key of ['length','width','margin','yaw'])copy.robot[key]=q(copy.robot[key])/1000;for(const o of copy.obstacles)for(const key of ['x','y','r'])o[key]=q(o[key])/1000;return copy;}
  function wireObstacle(zone,o){const p=F.mapToOdom(zone,o);return {x:q(p.x)/1000,y:q(p.y)/1000,r:q(o.r)/1000};}
  function checksum(id,scene){const r=scene.robot,words=[3,id,mapChecksum(scene),scene.zone,1,scene.obstacles.length,q(r.length),q(r.width),q(r.margin),q(F.mapYawToOdom(scene.zone,r.yaw))];scene.obstacles.forEach((o,i)=>{const p=wireObstacle(scene.zone,o);words.push(i,q(p.x),q(p.y),q(p.r));});return crc32(words);}
  function begin(id,scene){const r=scene.robot;return ['NAVBEGIN',id,...halves(mapChecksum(scene)),scene.zone,1,scene.obstacles.length,q(r.length),q(r.width),q(r.margin),q(F.mapYawToOdom(scene.zone,r.yaw))].join(' ');}
  function obstacle(id,index,o,zone){const p=wireObstacle(zone,o);return ['NAVOBS',id,index,q(p.x),q(p.y),q(p.r)].join(' ');}
  function commit(id,scene){return ['NAVCOMMIT',id,...halves(checksum(id,scene))].join(' ');}
  function state(values,id){if(values.length!==7||values[0]!==id||values.some(n=>!Number.isSafeInteger(n))||values[1]<0||values[1]>6||values[2]<0||values[2]>9||values[3]<0||values[3]>8||values[4]<0||values[4]>values[3]||values[5]<0||values[5]>255||![0,1].includes(values[6]))throw new Error('MCU规划状态字段无效');return {id,state:values[1],error:values[2],total:values[3],completed:values[4],failed:values[5],valid:!!values[6]};}
  function block(values,id,index,phase,scene){
    if(values.length<4||values.some(n=>!Number.isSafeInteger(n))||values[0]!==id||values[1]!==index||values[2]!==phase||values[3]!==values.length-4)throw new Error('MCU分段航向封路字段无效');
    const ids=values.slice(4);if(new Set(ids).size!==ids.length||ids.some(id=>!scene.map.edges.some(e=>e.id===id)))throw new Error('MCU封路列表无效');return ids;
  }
  function route(values,id,index,scene,blocked){
    if(values.length<10||values.some(n=>!Number.isSafeInteger(n))||values[0]!==id||values[1]!==index)throw new Error('MCU路线编号无效');
    const [,,from,to,ok,length,count,turnIndex,entry,target]=values,start=scene.zone===1?0:2,chain=scene.mode==='mission'?[start,1,4,3,6,4,3,6,start]:[start,scene.target];
    let expected=F.mapYawToOdom(scene.zone,scene.robot.yaw);for(let i=1;i<=index;i++)expected=F.targetYaw(chain[i],expected);
    const wanted=F.targetYaw(to,expected);
    if(from!==chain[index]||to!==chain[index+1]||![0,1].includes(ok)||count<0||count>9||values.length!==10+count||length<0||entry!==q(expected)||target!==q(wanted))throw new Error('MCU路线或工位航向不一致');
    const base={index,from,to,fromYaw:entry/1000,targetYaw:target/1000,turnIndex,blocked};
    if(!ok){if(count||length||turnIndex!==-1)throw new Error('MCU失败路线不能含有效路径');return {...base,ok:false,nodes:[],edges:[],points:[],distance:0,turnNode:null,reason:'MCU判定没有满足首个路口调向规则的路线'};}
    const turns=Math.abs(F.wrap(wanted-expected))>1e-7;
    const expectedTurn=turns?(H.turnAtDeparture(scene,index,to)?0:1):-1;
    if(turnIndex!==expectedTurn||(turnIndex===1&&count<2))throw new Error('MCU调向节点与任务规则不一致');
    const edges=values.slice(10),nodes=[from],points=[];let node=from,actual=0;
    for(const [i,signed] of edges.entries()){
      const e=scene.map.edges.find(e=>e.id===Math.abs(signed)),phase=turnIndex>=0&&i>=turnIndex?1:0;
      if(!e||!signed||blocked[phase].includes(e.id)||(signed>0?e.a:e.b)!==node)throw new Error('MCU路线不连续或经过该航向下封锁的道路');
      const part=signed>0?e.points:e.points.slice().reverse();for(let j=1;j<part.length;j++)actual+=Math.hypot(part[j].x-part[j-1].x,part[j].y-part[j-1].y);
      points.push(...part.slice(points.length?1:0));node=signed>0?e.b:e.a;nodes.push(node);
    }
    if(node!==to||Math.abs(actual-length/1000)>.002)throw new Error('MCU路线终点或长度不一致');
    if(turnIndex===1&&(nodes[1]===from||nodes[1]===to))throw new Error('MCU首个中间节点调向位置无效');
    if(!points.length)points.push({x:scene.map.nodes[from].x,y:scene.map.nodes[from].y});
    return {...base,ok:true,nodes,edges,points,distance:length/1000,turnNode:turnIndex>=0?nodes[turnIndex]:null};
  }
  function points(values,id,index,offset,stage,scene){
    if(values.length<5||values.some(n=>!Number.isSafeInteger(n))||values[0]!==id||values[1]!==index||values[3]!==offset)throw new Error('MCU里程计路径分页编号无效');
    const total=stage.ok?stage.points.length:0,count=Math.min(4,total-offset);
    if(offset<0||offset>total||(total&&offset===total)||values[2]!==total||values[4]!==count||values.length!==5+2*count)throw new Error('MCU里程计路径分页长度无效');
    const result=[];
    for(let i=0;i<count;i++){
      const expected=F.mapToOdom(scene.zone,stage.points[offset+i]),x=values[5+2*i],y=values[6+2*i];
      if(x!==q(expected.x)||y!==q(expected.y))throw new Error('MCU里程计路径点与所选出发区不一致');
      result.push({x:x/1000,y:y/1000});
    }
    return {total,points:result};
  }
  function actions(values,id,index,offset,stage,scene){
    const expected=H.actions(scene,stage),total=expected.length,count=Math.min(4,total-offset);
    if(values.length<5||values.some(n=>!Number.isSafeInteger(n))||values[0]!==id||values[1]!==index||values[2]!==total||values[3]!==offset||values[4]!==count||values.length!==5+count*4||offset<0||offset>total||(total&&offset===total))throw new Error('MCU动作分页不一致，请使用含出库和回库动作的配套固件');
    const result=[];for(let i=0;i<count;i++){
      const a=expected[offset+i],received=values.slice(5+4*i,9+4*i),wanted=[a.type,q(a.x),q(a.y),q(a.yaw)];
      if(received.some((v,j)=>v!==wanted[j]))throw new Error('MCU动作顺序或航向不一致');
      result.push({type:received[0],x:received[1]/1000,y:received[2]/1000,yaw:received[3]/1000});
    }
    return {total,actions:result};
  }
  return {block,actions,crc32,mapChecksum,halves,normalize,checksum,begin,obstacle,commit,state,route,points,wireObstacle};
});
