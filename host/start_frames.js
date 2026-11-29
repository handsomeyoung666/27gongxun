/* Map, startup odometry, and the user-defined departure coordinates. Millimetres/degrees. */
(function(root,factory){
  'use strict';
  const api=factory();
  if(typeof module==='object'&&module.exports)module.exports=api;
  else root.StartFrames=api;
})(typeof window==='object'?window:globalThis,function(){
  'use strict';
  const profiles=Object.freeze({
    1:Object.freeze({zone:1,x:2250,y:2250,yaw:-90,name:'1 区 · X↓ / Y→'}),
    2:Object.freeze({zone:2,x:2250,y:150,yaw:90,name:'2 区 · X↑ / Y←'})
  });
  const stationHeadings=Object.freeze([Object.freeze({node:3,yaw:-90}),Object.freeze({node:4,yaw:90}),Object.freeze({node:6,yaw:-180})]);
  function targetYaw(node,incoming){const rule=stationHeadings.find(v=>v.node===node);return rule?rule.yaw:[0,1,2].includes(node)?0:wrap(incoming);}
  function profile(zone){const p=profiles[zone];if(!p)throw new Error('出发区必须为 1 或 2');return p;}
  function point(p){if(!p||!Number.isFinite(p.x)||!Number.isFinite(p.y))throw new Error('坐标须为有限数值');return p;}
  function wrap(angle){if(!Number.isFinite(angle))throw new Error('航向须为有限数值');return ((angle+180)%360+360)%360-180;}
  function localToOdom(zone,value){profile(zone);const v=point(value);return {x:v.x+0,y:v.y+0};}
  function odomToLocal(zone,value){return localToOdom(zone,value);}
  function odomToMap(zone,value){
    const p=profile(zone),v=point(value),s=zone==1?-1:1;
    return {x:p.x-s*v.y,y:p.y+s*v.x};
  }
  function mapToOdom(zone,value){
    const p=profile(zone),v=point(value),s=zone==1?-1:1;
    return {x:s*(v.y-p.y)+0,y:-s*(v.x-p.x)+0};
  }
  function localToMap(zone,value){return odomToMap(zone,localToOdom(zone,value));}
  function mapToLocal(zone,value){return odomToLocal(zone,mapToOdom(zone,value));}
  function odomYawToMap(zone,yaw){return wrap(profile(zone).yaw+yaw);}
  function mapYawToOdom(zone,yaw){return wrap(yaw-profile(zone).yaw);}
  function localYawToOdom(zone,yaw){profile(zone);return wrap(yaw);}
  return Object.freeze({profile,wrap,localToOdom,odomToLocal,odomToMap,mapToOdom,localToMap,mapToLocal,odomYawToMap,mapYawToOdom,localYawToOdom,stationHeadings,targetYaw});
});
