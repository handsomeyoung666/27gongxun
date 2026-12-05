const {spawn}=require('node:child_process'),assert=require('node:assert/strict'),path=require('node:path');
const root=path.resolve(__dirname,'..');
const P=require(path.join(root,'field_planner.js')),N=require(path.join(root,'nav_protocol.js')),H=require(path.join(root,'heading_planner.js')),Frames=require(path.join(root,'start_frames.js'));
function crc(s){let c=65535;for(const b of Buffer.from(s)){c^=b<<8;for(let bit=0;bit<8;bit++)c=((c<<1)^((c&32768)?0x1021:0))&65535;}return c;}
const child=spawn((process.env.NAV_TEST_RUNNER||path.join(__dirname,'native-build/protocol_runner.exe')),[],{stdio:['pipe','pipe','inherit'],windowsHide:true});
let partial='',next=1,calls=0,maxFrame=0;const pending=new Map();let metaResolve;
child.stdout.on('data',chunk=>{partial+=chunk;for(;;){const i=partial.indexOf('\n');if(i<0)break;const line=partial.slice(0,i).replace(/\r$/,'');partial=partial.slice(i+1);if(line.startsWith('!')){metaResolve?.(line);metaResolve=null;continue;}maxFrame=Math.max(maxFrame,line.length+1);const m=/^@(.+)\*([0-9A-F]{4})$/.exec(line);assert(m);assert.equal(crc(m[1]),parseInt(m[2],16));const [id,verb,...words]=m[1].split(' '),callback=pending.get(Number(id));if(callback&&callback({verb,values:words.map(Number)}))pending.delete(Number(id));}});
function raw(command,id,expected){return new Promise((resolve,reject)=>{const t=setTimeout(()=>{pending.delete(id);reject(new Error('No reply: '+command));},2000);pending.set(id,v=>{if(expected&&v.verb!==expected)return false;clearTimeout(t);resolve(v);return true;});const body=id+' '+command;child.stdin.write('@'+body+'*'+crc(body).toString(16).toUpperCase().padStart(4,'0')+'\n');});}
async function req(command,expected='OK'){if(++calls%15===0&&command!=='HELLO')await raw('PING',0);const r=await raw(command,next++);assert.equal(r.verb,expected,command+' => '+JSON.stringify(r));return r.values;}
function meta(command){return new Promise(resolve=>{metaResolve=resolve;child.stdin.write(command+'\n');});}
async function upload(id,scene){await req(N.begin(id,scene));for(const [i,o] of scene.obstacles.entries())await req(N.obstacle(id,i,o,scene.zone));await req(N.commit(id,scene));}
(async()=>{try{
 assert.equal((await req('HELLO','HELLO')).length,3);await raw('PING',0);
 assert.deepEqual(await req('GOTOTURN 100000 0 1','ERR'),[6]);
 assert.deepEqual(await req('GOTOYAW 100000 0 90000','ERR'),[6]);
 assert.deepEqual(await req('NAVPOLICY','NAVPOLICY'),[2]);
 assert.deepEqual(await req('NAVINFO','NAVINFO'),[3,...N.halves(N.mapChecksum(P.defaultScene())),64,8,1,9,66]);
 const tuning=await req('TUNE TURN','TUNE'),bounds=await req('LIMITS TURN','LIMITS');
 assert.equal(tuning.length,15);assert.equal(bounds.length,30);
 assert.equal(tuning[8],100);assert.equal(bounds[16],100);
 const cases=[[],[{id:1,x:1650,y:1200,r:25}],[{id:1,x:1200,y:1200,r:25}],[{id:1,x:2105,y:1200,r:25}],
 [{id:1,x:1020,y:1280,r:5}],[{id:1,x:1020,y:1280,r:5},{id:2,x:2105,y:2120,r:25},{id:3,x:2105,y:340,r:25}],
 [{id:1,x:440,y:1600,r:25},{id:2,x:1170,y:1550,r:25}],[{id:1,x:650,y:650,r:25}]];
 let scenes=0,turns=0;
 for(const zone of [1,2])for(const obstacles of cases){
  const id=100+scenes++,s=P.defaultScene();s.zone=zone;s.robot.yaw=zone===1?-90:90;s.obstacles=obstacles;
  await upload(id,s);await req('NAVPLAN '+id+' 1 3');await req('NAVPLAN '+id+' 1 3');await meta('!step');await raw('PING',0);
  const status=N.state(await req('NAVSTATE '+id,'NAVSTATE'),id),local=H.plan(s);assert.equal(status.state,local.ok?4:5);assert(status.valid);assert.equal(status.completed,8);
  for(let i=0;i<8;i++){
   const blocked=[];for(const phase of [0,1]){blocked.push(N.block(await req('NAVBLOCK '+id+' '+i+' '+phase,'NAVBLOCK'),id,i,phase,s));assert.deepEqual(blocked[phase],local.stages[i].blocked[phase]);}
   const stage=N.route(await req('NAVPATH '+id+' '+i,'NAVPATH'),id,i,s,blocked);assert.equal(stage.ok,local.stages[i].ok);
   if(stage.ok){assert(Math.abs(stage.distance-local.stages[i].distance)<.002);assert.equal(stage.turnIndex,local.stages[i].turnIndex);assert.deepEqual(stage.edges,local.stages[i].edges);if(stage.turnIndex===1){assert.equal(stage.nodes[1],local.stages[i].nodes[1]);turns++;}}
   let offset=0;do{const page=N.points(await req('NAVPOINTS '+id+' '+i+' '+offset,'NAVPOINTS'),id,i,offset,stage,s);offset+=page.points.length;if(offset>=page.total)break;}while(true);
   offset=0;do{const page=N.actions(await req('NAVACTS '+id+' '+i+' '+offset,'NAVACTS'),id,i,offset,stage,s);offset+=page.actions.length;if(offset>=page.total)break;}while(true);
  }
 }
 assert.equal(await meta('!motion'),'!MOTION 0');
 const s=P.defaultScene();s.obstacles=[{id:1,x:1650,y:1200,r:25}];await req(N.begin(200,s));await req(N.commit(200,s),'ERR');
 await req('NAVOBS 200 64 1000000 1000000 25000','ERR');await req('NAVOBS -1 0 1000000 1000000 25000','ERR');
 await req(N.obstacle(200,0,s.obstacles[0],s.zone));await req(N.obstacle(200,0,s.obstacles[0],s.zone));await req(N.commit(200,s));await req(N.commit(200,s));
 await req('NAVPLAN 200 1 3');await req('ARM','ERR');await req('POSE 0 0 0','ERR');await req('NAVCANCEL 200');
 const cancelled=N.state(await req('NAVSTATE 200','NAVSTATE'),200);assert.equal(cancelled.state,6);assert(!cancelled.valid);await req('NAVACTS 200 0 0','ERR');
 await req(N.begin(201,s));await meta('!tick 351');const stale=await raw('NAVSTATE 201',next++);assert.equal(stale.verb,'ERR');assert.equal(stale.values[0],7);
 await req('HELLO','HELLO');await raw('PING',0);assert.equal(N.state(await req('NAVSTATE 201','NAVSTATE'),201).state,6);
 const old=N.begin(202,s).split(' ');old.splice(5,1);await req(old.join(' '),'ERR');const bad=N.begin(202,s).split(' ');bad[5]='0';await req(bad.join(' '),'ERR');
 const single=P.defaultScene();single.mode='single';single.target=0;await upload(203,single);await req('NAVPLAN 203 0 0');await meta('!step');
 assert.deepEqual(await req('NAVPOINTS 203 0 0','NAVPOINTS'),[203,0,1,0,1,-130000,145000]);
 assert.deepEqual(await req('NAVACTS 203 0 0','NAVACTS'),[203,0,2,0,2,1,-130000,145000,-180000,3,-130000,145000,-180000]);
 await req('NAVACTS 203 0 2','ERR');await req('NAVACTS 203 8 0','ERR');await req('NAVBLOCK 203 0 2','ERR');await req('NAVBLOCK 203','ERR');
 assert.deepEqual(await req('AXINFO','AXINFO'),[1,5,6,3000,255,999999999,500,300]);
 await req('AXEN 1 1','ERR');await req('AXSPD 5 3001 0','ERR');await req('AXPOS 6 3 100 100 0','ERR');
 await req('AXEN 5 1','AXACK');await raw('PING',0);await raw('PING',0);await meta('!step');let ax=await req('AXGET 5','AXSTATE');assert.equal(ax.length,16);assert.equal(ax[15],1);assert.equal((await req('AXGET 6','AXSTATE'))[15],0);
 const counts=await meta('!auxcounts');await raw('PING',0);await meta('!step');assert.equal(await meta('!auxcounts'),counts);
 await req('AXSPD 5 -100 0','AXACK');await raw('PING',0);await meta('!step');assert.equal((await req('AXGET 5','AXSTATE'))[2],3);
 await raw('PING',0);await meta('!tick 300');ax=await req('AXGET 5','AXSTATE');assert.equal(ax[2],6);assert.equal(ax[3],2);
 await req('AXPOS 5 2 -1200 100 0','AXACK');await meta('!auxpos 5 -9007199254740993');await meta('!auxflags 5 3');await req('AXREAD 5');await raw('PING',0);await meta('!step');ax=await req('AXGET 5','AXSTATE');assert.equal(ax[2],7);assert.equal(((BigInt(ax[7])<<32n)|BigInt(ax[8]))-(1n<<64n),-9007199254740993n);
 await req('STOP');await raw('PING',0);await meta('!step');assert.equal((await req('AXGET 5','AXSTATE'))[2],5);
 assert.deepEqual(await req('FAULTGET 1 0','ERR'),[6]);
 const F=require(path.join(root,'fault_log.js'));
 const faultInfo=async()=>F.info((await raw('DIAG',0,'FAULTINFO')).values);
 assert.equal((await faultInfo()).sequence,0);
 await meta('!fault 6');
 const wheelFault=await faultInfo();
 assert.deepEqual(wheelFault,{sequence:1,time:wheelFault.time,source:6,error:10,slot:2});
 await meta('!fault 14');
 const groupFault=await faultInfo();
 assert.deepEqual(groupFault,{sequence:2,time:groupFault.time,source:14,error:10,slot:255});
 assert.deepEqual(await req('NAVRUNINFO','NAVRUNINFO'),[1]);
 const runState=id=>req('NAVRUNSTATE '+id,'NAVRUNSTATE');
 async function prepare(id,scene,zero=true){
   await req('HELLO','HELLO');await raw('PING',0);await meta('!drive-init');
   if(zero)await req('POSE 0 0 '+Frames.startYaw(scene.zone)*1000);
   await upload(id,scene);await req('NAVPLAN '+id+' '+(scene.mode==='mission'?1:0)+' '+scene.target);
   await meta('!step');await raw('PING',0);
 }
 for(const zone of [1,2]){
   const id=300+zone,scene=P.defaultScene();scene.zone=zone;scene.robot.yaw=zone===1?-90:90;
   await prepare(id,scene,zone!==1);
   if(zone===1){
     assert.deepEqual(await req('NAVRUN '+id,'ERR'),[10]);
     await req('POSE 0 0 0');
     assert.deepEqual(await req('NAVRUN '+id,'ERR'),[10]);
     await req('POSE 0 0 -180000');
   }
   await req('NAVRUN '+id);await req('NAVRUN '+id);
   assert.equal((await runState(id))[1],1);
   assert.equal(await meta('!drive'),'!DRIVE IDLE');
   assert.deepEqual(await req('GOTO 0 0','ERR'),[9]);
   assert.deepEqual(await req('POSE 0 0 0','ERR'),[9]);
   await meta('!mode 3');await meta('!step');
   for(const stage of H.plan(scene).stages){
     for(let i=0;i<stage.actions.length;i++){
       const move=stage.actions[i];if(move.type===3)continue;
       const nextAction=stage.actions[i+1],turn=nextAction?.type===2;
       if(turn)i++;
       const line=await meta('!drive');
       assert.deepEqual(line.split(' ').slice(1).map(Number),[move.x,move.y,turn?nextAction.yaw:move.yaw,Number(turn),move.yaw]);
       assert.equal((await runState(id))[1],3);
       // A previous DONE remains visible here until the test chassis accepts the new movement.
       assert.equal(await meta('!drive'),line);
       await raw('PING',0);await meta('!drive-done');await meta('!step');
     }
   }
   assert.deepEqual(await runState(id),[id,4,0,8,8,0]);
   assert.equal(await meta('!drive'),'!DRIVE IDLE');
   await req('NAVRUN '+id);assert.equal(await meta('!drive'),'!DRIVE IDLE');
 }
 const noPath=P.defaultScene();noPath.obstacles=[{id:1,x:2105,y:1200,r:25}];
 await prepare(303,noPath);
 assert.equal((await req('NAVSTATE 303','NAVSTATE'))[1],5);
 assert.deepEqual(await req('NAVRUN 303','ERR'),[3]);
 assert.equal(await meta('!drive'),'!DRIVE IDLE');
 await prepare(304,P.defaultScene());await req('NAVRUN 304');await req('STOP');
 assert.equal((await runState(304))[1],5);
 assert.equal(await meta('!drive'),'!DRIVE IDLE');
 await prepare(305,P.defaultScene());await req('NAVRUN 305');await meta('!mode 3');await meta('!step');
 assert.equal((await runState(305))[1],3);
 await meta('!tick 351');
 await req('HELLO','HELLO');await raw('PING',0);
 assert.equal((await runState(305))[1],5);
 assert.equal(await meta('!drive'),'!DRIVE IDLE');
 await prepare(306,P.defaultScene());await req('NAVRUN 306');await meta('!mode 3');await meta('!step');
 for(let i=0;i<4;i++){await raw('PING',0);await meta('!tick 300');}
 assert.equal((await runState(306))[1],6);
 assert.equal((await runState(306))[2],2);
 assert.equal(await meta('!drive'),'!DRIVE IDLE');
 const headingDrift=P.defaultScene();headingDrift.mode='single';headingDrift.target=1;
 await prepare(307,headingDrift);
 await meta('!yaw -175');
 assert.deepEqual(await req('NAVRUN 307','ERR'),[10]);
 await req('POSE 0 0 -180000');await req('NAVRUN 307');await meta('!mode 3');await meta('!step');
 assert.equal(await meta('!drive'),'!DRIVE -130.000 145.000 0.000 1 -180.000');
 await raw('PING',0);await meta('!drive-done');await meta('!yaw 5');await meta('!step');
 assert.equal(await meta('!drive'),'!DRIVE -1050.000 145.000 0.000 0 0.000');
 await meta('!drive-done');await meta('!step');
 assert.deepEqual(await runState(307),[307,4,0,1,1,0]);
 console.log('PASS heading drift: parking alignment still checked; the next move corrects a 5-degree drift towards the planned heading.');
 console.log('PASS route execution: both zones, all stages, compound turns, stop, no route, stale completion, heartbeat and action acknowledgement timeout.');
 assert(maxFrame<256);console.log('PASS actual C v3: '+scenes+' full scenarios; '+turns+' first-node turns; AX cache/control; compact fault summaries and wheel mapping; max reply '+maxFrame+' bytes. No physical hardware.');
 }finally{child.stdin.end();child.kill();}})().catch(e=>{console.error(e);child.kill();process.exitCode=1;});
