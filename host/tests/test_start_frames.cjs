const assert=require('node:assert/strict'),F=require('../start_frames.js');
// Independent expected points: forward is inward; left is up in zone 1, down in zone 2.
assert.deepEqual(F.localToMap(1,{x:0,y:0}),{x:2250,y:2250});
assert.deepEqual(F.localToMap(2,{x:0,y:0}),{x:2250,y:150});
assert.deepEqual(F.localToMap(1,{x:100,y:200}),{x:2450,y:2150});
assert.deepEqual(F.localToMap(2,{x:100,y:200}),{x:2050,y:250});
assert.deepEqual(F.mapToOdom(1,{x:2050,y:2150}),{x:-100,y:200});
assert.deepEqual(F.mapToOdom(2,{x:2050,y:250}),{x:100,y:200});
for(const zone of [1,2]){
  for(const p of [{x:0,y:0},{x:123.25,y:-456.5},{x:-88,y:99}]){
    assert.deepEqual(F.mapToLocal(zone,F.localToMap(zone,p)),p);
    assert.deepEqual(F.mapToOdom(zone,F.odomToMap(zone,p)),p);
    assert.deepEqual(F.odomToLocal(zone,F.localToOdom(zone,p)),p);
  }
  for(const a of [-180,-90,0,30,179,360])assert.equal(F.mapYawToOdom(zone,F.odomYawToMap(zone,a)),F.wrap(a));
  assert.equal(F.localYawToOdom(zone,30),zone===1?-150:30);
}
assert.equal(F.startYaw(1),-180);assert.equal(F.startYaw(2),0);
assert.equal(F.odomYawToMap(1,-180),-90);assert.equal(F.odomYawToMap(1,0),90);assert.equal(F.odomYawToMap(2,0),90);
assert.throws(()=>F.profile(3));assert.throws(()=>F.localToMap(1,{x:NaN,y:0}));
console.log('PASS departure coordinates: measured-direction examples, centers, signed points, round trips, yaw offsets.');
