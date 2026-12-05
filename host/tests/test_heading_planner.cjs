const assert=require('node:assert/strict'),P=require('../field_planner.js'),F=require('../start_frames.js'),H=require('../heading_planner.js'),N=require('../nav_protocol.js');
for(const zone of [1,2]){
 const s=P.defaultScene();s.zone=zone;s.robot.yaw=F.profile(zone).yaw;
 const complete=H.plan(s);assert(complete.ok);
 const yaw=F.startYaw(zone),start=zone===1?0:2,first=complete.stages[0],access=F.mapToOdom(zone,s.map.nodes[start]);
 assert.deepEqual(first.actions[0],{type:1,...access,yaw});
 assert.equal(first.turnIndex,zone===1?0:-1);
 if(zone===1)assert.deepEqual(first.actions[1],{type:2,...access,yaw:0});
 assert.deepEqual(first.actions[zone===1?2:1],{type:1,...F.mapToOdom(zone,s.map.nodes[1]),yaw:0});
 const last=complete.stages.at(-1);
 assert.deepEqual(last.actions.slice(-3),[
   {type:1,...access,yaw},{type:1,x:0,y:0,yaw},{type:3,x:0,y:0,yaw},
 ]);
 assert.equal(P.distance(...H.returnToParking(s,last)),Math.hypot(zone===1?130:190,145));
 assert(complete.stages.every(stage=>stage.blocked.every(ids=>!ids.includes(11)&&!ids.includes(12))));
 assert(complete.stages.every(stage=>!stage.turnNode||![3,4,6].includes(stage.turnNode)));
 assert.deepEqual(complete.stages[1].actions,H.leg(s,1,4,0,90).actions);
 const exitOnly=P.clone(s);exitOnly.mode='single';exitOnly.target=start;
 exitOnly.obstacles=[{id:1,x:2250,y:zone===1?2350:50,r:25}];
 assert.deepEqual(H.plan(exitOnly).stages[0].actions,[{type:1,...access,yaw},{type:3,...access,yaw}]);
 assert.deepEqual(complete.stages.map(s=>s.targetYaw),[0,90,-90,-180,90,-90,-180,yaw]);
 const leg=H.leg(s,1,4,0,90);assert.deepEqual(leg.nodes,[1,5,4]);assert.equal(leg.turnIndex,1);
 assert.deepEqual(leg.actions.map(a=>[a.type,a.yaw]),[[1,0],[2,90],[1,90],[3,90]]);
 const obstacle={id:1,x:1020,y:1280,r:5};s.obstacles=[obstacle];
 const next=H.leg(s,1,4,0,90);assert(H.turnClearance(s,5,false)<0);assert(next.ok);assert.equal(next.nodes[1],0);
 assert(!P.classify({...s,robot:{...s.robot,yaw:F.odomYawToMap(zone,0)}}).find(e=>e.id===4).blocked);
 assert(!P.classify({...s,robot:{...s.robot,yaw:F.odomYawToMap(zone,90)}}).find(e=>e.id===6).blocked);
 s.obstacles.push({id:2,x:2105,y:2120,r:25},{id:3,x:2105,y:340,r:25});
 assert.deepEqual(H.leg(s,1,4,0,90).nodes,[1,5,4]);
 s.obstacles.push({id:4,x:1650,y:1180,r:25});
 assert(!H.leg(s,1,4,0,90).ok); // A blocked straight segment still removes the route.
 s.obstacles=[];assert.equal(H.leg(s,1,4,0,0).turnIndex,-1);
 const zero=H.leg(s,1,1,0,0);assert(zero.ok);assert.equal(zero.actions.length,1);assert.equal(zero.actions[0].type,3);
 for(const stage of complete.stages){
   if(stage.turnIndex===1){assert(stage.nodes[1]!==stage.to);assert.equal(stage.actions.filter(a=>a.type===2).length,1);}
   else assert.equal(stage.actions.filter(a=>a.type===2).length,stage.turnIndex===0?1:0);
   assert.equal(stage.actions.at(-1).yaw,stage.targetYaw);
 }
}
assert.equal(N.mapChecksum(P.defaultScene()),0x7d77a904);
{
 const s=P.defaultScene(),edge=s.map.edges.find(e=>e.id===4),a=edge.points[0],b=edge.points[1];
 edge.points.splice(1,0,{x:(a.x+b.x)/2,y:(a.y+b.y)/2});
 const leg=H.leg(s,1,4,0,90);assert(leg.ok);assert.equal(leg.turnIndex,1);
 assert.equal(leg.actions.findIndex(a=>a.type===2),2); // An internal polyline sample is not the next graph node.
}
console.log('PASS heading reference: both zones, inherited headings, first-next-node only, rotation clearance ranking only, straight road blockage, MOVE/TURN/ARRIVE, zero length and policy CRC.');
for(const zone of [1,2]){
 const s=P.defaultScene();s.zone=zone;s.robot.yaw=F.profile(zone).yaw;
 // Match the two lengths on a local test map so clearance ranking is exercised regardless of the live field geometry.
 for(const id of [6,8])s.map.nodes[id].x=400;
 s.map.nodes[3].y=s.map.nodes[8].y=370;
 for(const e of s.map.edges)e.points=[e.a,e.b].map(i=>({x:s.map.nodes[i].x,y:s.map.nodes[i].y}));
 s.obstacles=[{id:1,x:440,y:1600,r:25},{id:2,x:1170,y:1550,r:25}];
 const safer=H.leg(s,3,6,-90,-180);assert.deepEqual(safer.nodes,[3,8,6]);assert.equal(safer.distance,1630);
 assert.deepEqual(H.leg(s,3,6,0,0).nodes,[3,8,6]); // Full fixed-heading search also breaks ties by clearance.
 s.obstacles=[];const room=H.leg(s,3,6,-90,-180);assert.deepEqual(room.nodes,[3,5,6]);assert(room.turnClearance>H.turnClearance(s,8,true));
 s.obstacles=[{id:1,x:650,y:650,r:25}];assert.deepEqual(H.leg(s,3,6,-90,-180).nodes,[3,5,6]);
 const e=s.map.edges.find(e=>e.id===7);e.points.splice(1,0,{x:1190,y:785});
 const shorter=H.leg(s,3,6,-90,-180);assert.deepEqual(shorter.nodes,[3,8,6]);assert.equal(shorter.distance,1630);
}
console.log('PASS equal-distance policy: obstacle clearance, fixed-heading tails, turn room as second tie, strict shortest-distance priority in both zones.');

const bypass=require('../examples/绕行示例_N3-N8-N6.json');
const bypassStages=H.plan(bypass).stages;
assert.deepEqual(bypassStages[3].nodes,[3,8,6]);
assert(bypassStages[3].blocked[0].includes(7));
