/* Offline reference for first-next-node turning. Does not issue device commands. */
(function(root,factory){
 const common=typeof module==='object'&&module.exports;
 const api=factory(common?require('./field_planner.js'):root.Planner,common?require('./start_frames.js'):root.StartFrames);
 if(common)module.exports=api;else root.HeadingPlanner=api;
})(globalThis,function(P,F){
 'use strict';const EPS=1e-7,INF=1e100,policyVersion=2;
 const rectangle=a=>[{x:a.x,y:a.y},{x:a.x+a.w,y:a.y},{x:a.x+a.w,y:a.y+a.h},{x:a.x,y:a.y+a.h}];
 const radius=robot=>Math.hypot(robot.length/2+robot.margin,robot.width/2+robot.margin);
 function analyze(scene,yaw,cache){
   const key=String(yaw);if(cache.has(key))return cache.get(key);
   const robot={...scene.robot,yaw:F.odomYawToMap(scene.zone,yaw)},roads=P.classify({...scene,robot});
   for(const road of roads)road.clearance=road.blocked?-INF:Math.min(INF,...road.envelopes.map(poly=>obstacleClearance(poly,scene.obstacles)));
   const blockedNodes=scene.map.nodes.map(node=>{const poly=P.footprint(node,robot);return poly.some(p=>p.x< -EPS||p.y< -EPS||p.x>2400+EPS||p.y>2400+EPS)||scene.map.forbidden.some(a=>P.polygonsOverlap(poly,rectangle(a)))||scene.obstacles.some(o=>P.circleOverlap(poly,o));});
   const result={roads,blockedNodes};cache.set(key,result);return result;
 }
 const failed=()=>({ok:false,nodes:[],edges:[],points:[],distance:0,reason:'没有满足首个路口调向规则的可行路线'});
 function obstacleClearance(poly,obstacles){
   let gap=INF;
   for(const o of obstacles){let nearest=INF;for(let i=0;i<poly.length;i++){const a=poly[i],b=poly[(i+1)%poly.length],dx=b.x-a.x,dy=b.y-a.y,den=dx*dx+dy*dy,t=Math.max(0,Math.min(1,den?((o.x-a.x)*dx+(o.y-a.y)*dy)/den:0));nearest=Math.min(nearest,Math.hypot(o.x-a.x-t*dx,o.y-a.y-t*dy));}gap=Math.min(gap,nearest-o.r);}
   return gap;
 }
 function turnClearance(scene,node,includeStatic){
   const p=scene.map.nodes[node],r=radius(scene.robot);let gap=INF;
   for(const o of scene.obstacles)gap=Math.min(gap,Math.hypot(p.x-o.x,p.y-o.y)-r-o.r);
   if(includeStatic){gap=Math.min(gap,p.x-r,p.y-r,2400-p.x-r,2400-p.y-r);for(const a of scene.map.forbidden){const x=Math.max(a.x,Math.min(p.x,a.x+a.w)),y=Math.max(a.y,Math.min(p.y,a.y+a.h));gap=Math.min(gap,Math.hypot(p.x-x,p.y-y)-r);}}
   return gap;
 }
 function search(scene,analysis,start,goal){
   if(analysis.blockedNodes[start]||analysis.blockedNodes[goal])return failed();
   const nodes=scene.map.nodes,n=nodes.length,g=Array(n).fill(INF),clear=Array(n).fill(-INF),closed=Array(n).fill(false),parent=Array(n).fill(null);
   g[start]=0;clear[start]=INF;
   for(let it=0;it<n;it++){
     let u=-1;for(let i=0;i<n;i++)if(!closed[i]&&g[i]<INF&&(u<0||g[i]<g[u]-EPS||(Math.abs(g[i]-g[u])<=EPS&&clear[i]>clear[u]+EPS)))u=i;
     if(u<0)return failed();
     if(u===goal){const path=[goal],edges=[],points=[];let current=goal;while(current!==start){const p=parent[current];if(!p)return failed();edges.unshift(p.signed);path.unshift(p.from);current=p.from;}
       if(!edges.length)points.push({...nodes[start]});for(const signed of edges){const e=analysis.roads.find(e=>e.id===Math.abs(signed)),part=signed>0?e.points:e.points.slice().reverse();points.push(...part.slice(points.length?1:0).map(p=>({...p})));}
       return {ok:true,nodes:path,edges,points,distance:g[goal],obstacleClearance:clear[goal]};
     }
     closed[u]=true;
     for(const e of analysis.roads){if(e.blocked)continue;const v=e.a===u?e.b:e.b===u?e.a:-1;if(v<0||closed[v])continue;const length=g[u]+e.length,gap=Math.min(clear[u],e.clearance);
       if(length<g[v]-EPS||(Math.abs(length-g[v])<=EPS&&gap>clear[v]+EPS)){g[v]=length;clear[v]=gap;parent[v]={from:u,signed:e.a===u?e.id:-e.id};}
     }
   }
   return failed();
 }
 function departure(scene,stage){
   return stage.ok&&stage.index===0?[F.profile(scene.zone),scene.map.nodes[stage.from]]:null;
 }
 function returnToParking(scene,stage){
   const access=scene.zone===1?0:2;
   return stage.ok&&scene.mode==='mission'&&stage.index>0&&stage.to===access?[scene.map.nodes[access],F.profile(scene.zone)]:null;
 }
 function actions(scene,stage){
   if(!stage.ok)return [];
   const result=[],exit=departure(scene,stage);
   if(exit){
     const access=F.mapToOdom(scene.zone,exit[1]);
     result.push({type:1,...access,yaw:stage.fromYaw});
     if(stage.turnIndex===0)result.push({type:2,...access,yaw:stage.targetYaw});
   }
   for(const [i,signed] of stage.edges.entries()){
     const road=scene.map.edges.find(e=>e.id===Math.abs(signed)),part=signed>0?road.points:road.points.slice().reverse();
     for(const p of part.slice(1))result.push({type:1,...F.mapToOdom(scene.zone,p),yaw:stage.turnIndex>=0&&i>=stage.turnIndex?stage.targetYaw:stage.fromYaw});
     if(i+1===stage.turnIndex)result.push({type:2,...F.mapToOdom(scene.zone,part.at(-1)),yaw:stage.targetYaw});
   }
   const parking=returnToParking(scene,stage);
   const finish=F.mapToOdom(scene.zone,parking?parking[1]:scene.map.nodes[stage.to]);
   if(parking)result.push({type:1,...finish,yaw:stage.targetYaw});
   result.push({type:3,...finish,yaw:stage.targetYaw});return result;
 }
 function turnAtDeparture(scene,index,to){return scene.zone===1&&index===0&&to===1;}
 function leg(scene,from,to,entry,target,cache=new Map(),turnAtStart=false){
   entry=F.wrap(entry);target=F.wrap(target);
   const before=analyze(scene,entry,cache),after=analyze(scene,target,cache),turns=Math.abs(F.wrap(target-entry))>EPS;
   let route=failed(),turnIndex=-1,bestGap=-INF,bestTurn=-INF;
   if(!turns)route=search(scene,before,from,to);
   else if(turnAtStart){
     if(!before.blockedNodes[from]){
       route=search(scene,after,from,to);
       if(route.ok)turnIndex=0;
     }
   }else if(!before.blockedNodes[from]&&!after.blockedNodes[to]){
     for(const edge of before.roads){
       const next=edge.a===from?edge.b:edge.b===from?edge.a:-1;
       if(next<0||next===to||edge.blocked)continue;
       const tail=search(scene,after,next,to);if(!tail.ok)continue;
       const length=edge.length+tail.distance,gap=Math.min(edge.clearance,tail.obstacleClearance,turnClearance(scene,next,false)),turn=turnClearance(scene,next,true);
       if(route.ok&&(length>route.distance+EPS||(Math.abs(length-route.distance)<=EPS&&(gap<bestGap-EPS||(Math.abs(gap-bestGap)<=EPS&&turn<=bestTurn+EPS)))))continue;
       bestGap=gap;bestTurn=turn;
       const signed=edge.a===from?edge.id:-edge.id,part=signed>0?edge.points:edge.points.slice().reverse();
       route={ok:true,nodes:[from,...tail.nodes],edges:[signed,...tail.edges],points:[...part.map(p=>({...p})),...tail.points.slice(1)],distance:length,obstacleClearance:gap,turnClearance:turn};turnIndex=1;
     }
   }
   const result={...route,from,to,fromYaw:entry,targetYaw:target,turnIndex,turnNode:route.ok&&turnIndex>=0?route.nodes[turnIndex]:null,
     blocked:[before.roads.filter(e=>e.blocked).map(e=>e.id),after.roads.filter(e=>e.blocked).map(e=>e.id)],roadsBefore:before.roads,roadsAfter:after.roads};
   result.odomPoints=result.points.map(p=>F.mapToOdom(scene.zone,p));result.actions=actions(scene,result);return result;
 }
 function plan(input){
   const scene=P.validate(input),start=scene.zone===1?0:2,chain=scene.mode==='mission'?[start,1,4,3,6,4,3,6,start]:[start,scene.target],cache=new Map(),stages=[];
   let yaw=F.mapYawToOdom(scene.zone,scene.robot.yaw);
   const initial=analyze(scene,yaw,cache);
   for(let i=1;i<chain.length;i++){const target=F.targetYaw(chain[i],yaw),stage=leg(scene,chain[i-1],chain[i],yaw,target,cache,turnAtDeparture(scene,i-1,chain[i]));stage.index=i-1;if(departure(scene,stage)||returnToParking(scene,stage))stage.actions=actions(scene,stage);stages.push(stage);yaw=target;}
   return {scene,roads:initial.roads,stages,ok:stages.every(s=>s.ok),blocked:initial.roads.filter(e=>e.blocked).map(e=>e.id),failed:stages.filter(s=>!s.ok).map(s=>s.index),total:stages.reduce((n,s)=>n+(s.ok?s.distance:0),0)};
 }
 return Object.freeze({plan,leg,actions,departure,returnToParking,turnAtDeparture,radius,turnClearance,policyVersion});
});
