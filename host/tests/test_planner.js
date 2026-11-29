'use strict';
const assert=require('node:assert/strict');
const P=require('../field_planner.js');
let checks=0;
function test(name,fn){fn();checks++;console.log('PASS',name);}
function example(x,y){const s=P.defaultScene();s.obstacles=[{id:1,x,y,r:25}];return s;}
test('默认地图两区完整任务可达且无封路',()=>{for(const zone of [1,2]){const s=P.defaultScene();s.zone=zone;const r=P.plan(s);assert.equal(r.ok,true);assert.equal(r.stages.length,8);assert.deepEqual(r.blocked,[]);}});
test('障碍封锁E4后任务走替代道路',()=>{const r=P.plan(example(1650,1200));assert.deepEqual(r.blocked,[4]);assert(r.ok);for(const stage of r.stages)assert(!stage.edges.some(e=>Math.abs(e)===4));});
test('中心障碍封锁全部四条受影响道路且外围可达',()=>{const r=P.plan(example(1200,1200));assert.deepEqual(r.blocked,[4,6,7,9]);assert(r.ok);});
test('扫码节点被占用时完整任务失败',()=>{const r=P.plan(example(2105,1200));assert(!r.ok);assert(r.failed.includes(0));assert(r.failed.includes(1));});
test('零长度路线仍检查车身包络',()=>{const s=example(2105,2120);s.mode='single';s.target=0;assert(!P.plan(s).ok);s.obstacles=[];assert(P.plan(s).ok);assert.equal(P.plan(s).total,0);});
test('车身宽度变化影响窄通道封锁',()=>{const s=P.defaultScene();s.robot.width=450;s.robot.yaw=0;const r=P.plan(s);assert(r.blocked.includes(4));});
test('边界、禁行区和圆障碍相切按碰撞处理',()=>{const s=P.defaultScene();s.robot.margin=0;const poly=P.footprint({x:1000,y:1000},{length:200,width:200,margin:0,yaw:0});assert(P.circleOverlap(poly,{x:1125,y:1000,r:25}));assert(!P.circleOverlap(poly,{x:1126,y:1000,r:25}));s.map.nodes[0].x=50;s.map.edges.filter(e=>e.a===0).forEach(e=>e.points[0].x=50);assert(P.plan(s).blocked.includes(1));});
test('旋转矩形扫掠和斜向道路包含真实端点车身',()=>{for(const yaw of [0,45,90,-90,179]){const robot={length:300,width:270,margin:10,yaw};const a={x:900,y:1200},b={x:1500,y:1220},poly=P.swept(a,b,robot);assert(P.circleOverlap(poly,{...a,r:1}));assert(P.circleOverlap(poly,{...b,r:1}));assert(!P.circleOverlap(poly,{x:1200,y:1800,r:25}));}});
test('多段折线道路按每段检查障碍',()=>{const s=P.defaultScene(),e=s.map.edges[3];e.points.splice(1,0,{x:1650,y:1200});assert(P.plan(s).ok);s.obstacles=[{id:1,x:1650,y:1200,r:25}];assert(P.plan(s).blocked.includes(4));});
test('坏版本、缺字段、越界、重复ID及非有限数被拒绝',()=>{
  const mutations=[s=>s.schema='x',s=>s.obstacles=null,s=>s.robot.length=NaN,s=>s.robot.width='270',s=>s.zone=0,s=>s.map.nodes[0].x=-1,s=>s.map.edges[0].points[0].x=1000,s=>s.map.edges[1].id=1,s=>s.map.forbidden[0].w=2401,s=>s.obstacles=[{id:1,x:20,y:20,r:25}],s=>s.obstacles=[{id:1,x:500,y:500,r:25},{id:1,x:600,y:600,r:25}]];
  for(const mutate of mutations){const s=P.defaultScene();mutate(s);assert.throws(()=>P.validate(s));}
});
test('JSON场景往返不改变规划结果',()=>{const s=example(1650,1200);assert.deepEqual(P.plan(JSON.parse(JSON.stringify(s))),P.plan(s));});
function oldBandsScene(){
  const s=example(1650,1200);s.map.version='reference-2027-v2';
  const prior=[[2100,2050],[2100,1160],[2100,350],[1200,370],[1170,2060],[1200,1200],[400,1200],[400,2080],[400,370]];
  prior.forEach(([x,y],i)=>Object.assign(s.map.nodes[i],{x,y}));
  for(const e of s.map.edges)e.points=[e.a,e.b].map(i=>({x:prior[i][0],y:prior[i][1]}));
  s.map.forbidden.splice(4,2,
    {x:0,y:0,w:150,h:2400,name:'左侧工位带（保守参考）'},
    {x:150,y:0,w:1340,h:150,name:'下侧工位带（保守参考）'});
  return s;
}
function legacyScene(){const s=oldBandsScene();s.map.version='reference-2027-v1';s.map.nodes[8].x=300;s.map.nodes[8].y=350;for(const e of s.map.edges)if(e.b===8)e.points[e.points.length-1]={x:300,y:350};return s;}
test('旧默认场景升级后保留障碍、任务和参数，路线使用对齐后的道路',()=>{
  const old=legacyScene();old.zone=2;old.mode='single';old.target=6;old.robot.margin=12;
  const before=P.clone(old),next=P.validate(P.upgradeScene(old));assert.deepEqual(old,before);
  assert.deepEqual(next.obstacles,old.obstacles);assert.deepEqual(next.robot,old.robot);assert.equal(next.zone,2);assert.equal(next.mode,'single');assert.equal(next.target,6);
  const expected=P.defaultScene();expected.obstacles=old.obstacles;expected.robot=old.robot;expected.zone=2;expected.mode='single';expected.target=6;
  assert.deepEqual(P.plan(next),P.plan(expected));assert.deepEqual(P.upgradeScene(next),next);
});
test('旧默认地图同时升级工位和路网并保留场景参数',()=>{
  const old=oldBandsScene(),next=P.upgradeScene(old);
  assert.equal(next.map.version,'reference-2027-v6');
  assert.deepEqual(next.map.forbidden.slice(4).map(({x,y,w,h})=>[x,y,w,h]),[[0,910,150,580],[910,0,580,150]]);
  assert.deepEqual(next.map.forbidden.slice(0,4),old.map.forbidden.slice(0,4));
  assert.deepEqual(next.map.nodes,P.defaultScene().map.nodes);assert.deepEqual(next.map.edges,P.defaultScene().map.edges);
  const priorV3=P.clone(old);priorV3.map.version='reference-2027-v3';
  priorV3.map.forbidden=P.defaultScene().map.forbidden;
  assert.deepEqual(P.upgradeScene(priorV3),next);
  priorV3.map.edges[0].points.splice(1,0,{x:2100,y:1700});
  assert.deepEqual(P.upgradeScene(priorV3),priorV3);
  const priorV5=P.clone(next);
  priorV5.map.version='reference-2027-v5';
  priorV5.map.nodes[3].y=370;
  for(const e of priorV5.map.edges){
    if(e.a===3)e.points[0].y=370;
    if(e.b===3)e.points.at(-1).y=370;
  }
  assert.deepEqual(P.upgradeScene(priorV5),next);
  const priorV4=P.clone(priorV5);
  priorV4.map.version='reference-2027-v4';
  priorV4.map.nodes[8].y=370;
  for(const e of priorV4.map.edges)if(e.b===8)e.points.at(-1).y=370;
  assert.deepEqual(P.upgradeScene(priorV4),next);
  priorV4.map.nodes[8].x=325;
  for(const e of priorV4.map.edges)if(e.b===8)e.points.at(-1).x=325;
  assert.deepEqual(P.upgradeScene(priorV4),priorV4);
  assert.deepEqual(next.obstacles,old.obstacles);
  old.map.forbidden[4].h=2300;
  assert.deepEqual(P.upgradeScene(old),old);
});
test('升级不会覆盖自定义左下节点或折线，也不会修复非法输入',()=>{
  const moved=legacyScene();moved.map.nodes[8].x=310;for(const e of moved.map.edges)if(e.b===8)e.points[e.points.length-1].x=310;
  assert.deepEqual(P.upgradeScene(moved),moved);
  const bent=legacyScene();bent.map.edges.find(e=>e.id===10).points.splice(1,0,{x:800,y:360});assert.deepEqual(P.upgradeScene(bent),bent);
  const bad=legacyScene();bad.obstacles=null;assert.throws(()=>P.validate(P.upgradeScene(bad)));
});
test('有向道路重建连续、反向序列正确且路径点无跳跃',()=>{for(const zone of [1,2]){const s=P.defaultScene();s.zone=zone;for(const stage of P.plan(s).stages){assert.equal(stage.nodes[0],stage.from);assert.equal(stage.nodes.at(-1),stage.to);let length=0;for(let i=0;i<stage.edges.length;i++){const signed=stage.edges[i],e=s.map.edges.find(e=>e.id===Math.abs(signed));assert.equal(signed>0?e.a:e.b,stage.nodes[i]);assert.equal(signed>0?e.b:e.a,stage.nodes[i+1]);}for(let i=1;i<stage.points.length;i++)length+=P.distance(stage.points[i-1],stage.points[i]);assert(Math.abs(length-stage.distance)<1e-6);}}});
let seed=20271123;const random=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296;};
test('128种封路组合与独立最短路参考结果一致',()=>{
  for(let test=0;test<128;test++){
    const s=P.defaultScene(),roads=P.classify(s).map(e=>({...e,blocked:random()<.3}));
    for(let start=0;start<9;start++){
      const d=Array(9).fill(Infinity);d[start]=0;
      for(let it=0;it<8;it++)for(const e of roads)if(!e.blocked){d[e.b]=Math.min(d[e.b],d[e.a]+e.length);d[e.a]=Math.min(d[e.a],d[e.b]+e.length);}
      for(let goal=0;goal<9;goal++){const r=P.astar(s.map.nodes,roads,start,goal);assert.equal(r.ok,Number.isFinite(d[goal]));if(r.ok)assert(Math.abs(r.distance-d[goal])<1e-6);}
    }
  }
});
console.log('PASS',checks,'test groups');
