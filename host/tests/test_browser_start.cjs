/* Mock serial only; verifies the web control boundary without hardware. */
const {chromium}=require(process.env.NAV_PLAYWRIGHT||'playwright');
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict'),{createServer}=require('node:http');
const root=path.resolve(__dirname,'..');
const server=createServer((req,res)=>{
 const name=new URL(req.url,'http://localhost').pathname.slice(1)||'index.html';
 if(!/^[a-z_]+\.(html|js|css)$/.test(name)){res.writeHead(404).end();return;}
 try{res.setHeader('Content-Type',name.endsWith('.html')?'text/html; charset=utf-8':name.endsWith('.css')?'text/css':'text/javascript');res.end(fs.readFileSync(path.join(root,name)));}catch{res.writeHead(404).end();}
});
function fixture(){
 window.sent=[];
 window.board={mode:1,phase:0,seq:10,valid:1,world:0,pose:[125000,-25200,9000],poseBehavior:'ok',freeze:false};
 const tuning=[300000,500000,300000,2000,3000,120000,360000,360000,20000,2000,15000,5000,3000,15000,1000];
 const bounds=[1000,800000,1000,2000000,1000,2000000,0,20000,0,20000,1000,240000,1000,1800000,1000,1800000,1000,100000,100,15000,100,50000,100,15000,1000,20000,1000,45000,100,15000];
 let controller,cancelled=false;
 const port={async open(){cancelled=false;this.readable=new ReadableStream({start(c){controller=c;},cancel(){cancelled=true;}});this.writable=new WritableStream({write(chunk){
   const body=new TextDecoder().decode(chunk).slice(1).split('*')[0].split(' '),id=Number(body.shift()),verb=body[0],b=window.board;window.sent.push(body);let answer='OK';
   if(verb==='HELLO')answer='HELLO 1 350 100000000';
   else if(verb==='PING'){if(!b.freeze)b.seq=(b.seq+1)>>>0;answer=['STATE',b.mode,b.phase,0,0,b.seq,b.valid,b.world,0,...b.pose,0,0,0].join(' ');}
   else if(verb==='LIMITS')answer='LIMITS '+bounds.join(' ');
   else if(verb==='TUNE')answer='TUNE '+tuning.join(' ');
   else if(verb==='NAVINFO')answer=['NAVINFO',3,...NavProtocol.halves(NavProtocol.mapChecksum(Planner.defaultScene())),64,8,1,9,66].join(' ');
   else if(verb==='NAVPOLICY')answer='NAVPOLICY 2';
   else if(verb==='NAVRUNINFO')answer='ERR 6';
   else if(verb==='ARM')b.mode=3;
   else if(verb==='DISARM')b.mode=1;
   else if(verb==='POSE'){
     if(b.poseBehavior==='reject')answer='ERR 9';
     else if(b.poseBehavior==='ok'){b.pose=[0,0,0];b.world=1;}
   }
   else if(verb==='DIAG')return;
   if(!cancelled)controller.enqueue(encodeFrame(id,answer));
 }});},async close(){}};
 Object.defineProperty(navigator,'serial',{configurable:true,value:{requestPort:async()=>port}});
}
(async()=>{
 await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));
 const browser=await chromium.launch({headless:true,executablePath:process.env.NAV_BROWSER||'C:/Program Files/Google/Chrome/Application/chrome.exe'});
 try{
 const page=await browser.newPage({viewport:{width:1536,height:900}}),errors=[];
 page.on('pageerror',e=>errors.push(e.message));await page.addInitScript(fixture);await page.goto('http://127.0.0.1:'+server.address().port);
 await page.waitForSelector('#start-apply');assert(await page.locator('#start-apply').isDisabled());
 assert.equal(await page.locator('[data-start-zone]').count(),2);
 await page.selectOption('#field-zone','2');assert.deepEqual(await page.evaluate(()=>sent),[]);
 await page.selectOption('#field-zone','1');await page.click('#connect');await page.waitForFunction(()=>!document.getElementById('start-apply').disabled);
 await page.selectOption('#target-frame','local');assert(await page.locator('#goto').isDisabled());
 // STOP cancels a pending calibration; late zero telemetry cannot revive it.
 await page.evaluate(()=>board.poseBehavior='ack-only');await page.click('#start-apply');await page.waitForTimeout(120);await page.click('#stop');
 await page.evaluate(()=>{board.pose=[0,0,0];board.world=1;});await page.waitForTimeout(180);assert(!await page.evaluate(()=>StartFrameUI.isAligned()));
 await page.evaluate(()=>{board.pose=[125000,-25200,9000];board.world=0;});await page.waitForTimeout(120);
 // ACK alone, or old zero telemetry with an unchanged sequence, cannot establish alignment.
 await page.evaluate(()=>board.poseBehavior='ack-only');await page.click('#start-apply');await page.waitForTimeout(250);
 assert.equal(await page.textContent('#start-frame-state'),'等待回读');assert.equal(await page.locator('[data-device-pose]').count(),0);
 await page.waitForFunction(()=>document.getElementById('start-frame-status').textContent.includes('未确认'),{},{timeout:6000});
 await page.evaluate(()=>{board.poseBehavior='ok';board.pose=[0,0,0];board.world=1;board.freeze=true;});await page.waitForTimeout(120);
 await page.click('#start-apply');await page.waitForTimeout(200);assert.equal(await page.textContent('#start-frame-state'),'等待回读');
 await page.evaluate(()=>board.freeze=false);await page.waitForFunction(()=>StartFrameUI.isAligned());
 let pose=page.locator('[data-device-pose]');await pose.waitFor();assert.equal(await pose.getAttribute('data-x'),'2250');assert.equal(await pose.getAttribute('data-y'),'2250');assert.equal(await pose.getAttribute('data-yaw'),'-90');
 assert.equal(await page.textContent('#pose-yaw'),'0.0');assert.match(await page.textContent('#start-frame-profile'),/Y→/);
 // Explicit movement tests only exercise a mock device; check exact command bytes after conversion.
 await page.click('#arm');await page.waitForFunction(()=>!document.getElementById('goto').disabled);
 await page.fill('#target-x','100');await page.fill('#target-y','-200');await page.fill('#target-yaw','30');await page.click('#goto');
 await page.waitForFunction(()=>sent.some(row=>row.join(' ')==='GOTOYAW 100000 -200000 30000'));
 await page.selectOption('#target-frame','map');await page.fill('#target-x','2050');await page.fill('#target-y','2150');await page.fill('#target-yaw','-60');await page.click('#goto');
 await page.waitForFunction(()=>sent.filter(row=>row.join(' ')==='GOTOYAW 100000 -200000 30000').length===2);
 const commandsBefore=await page.evaluate(()=>sent.filter(row=>['POSE','GOTO','GOTOYAW','JOG','TURN'].includes(row[0])).length);
 await page.selectOption('#field-zone','2');assert.equal(await page.textContent('#start-frame-state'),'未确认');assert(await page.locator('#goto').isDisabled());
 assert.equal(await page.evaluate(()=>sent.filter(row=>['POSE','GOTO','GOTOYAW','JOG','TURN'].includes(row[0])).length),commandsBefore);
 await page.click('#disarm');await page.waitForFunction(()=>!document.getElementById('start-apply').disabled);await page.click('#start-apply');await page.waitForFunction(()=>StartFrameUI.isAligned());
 await page.locator('[data-device-pose]').waitFor();assert.equal(await pose.getAttribute('data-y'),'150');assert.equal(await pose.getAttribute('data-yaw'),'90');assert.equal(await page.textContent('#pose-yaw'),'0.0');
 await page.click('#arm');await page.waitForFunction(()=>!document.getElementById('goto').disabled);await page.fill('#target-x','2050');await page.fill('#target-y','250');await page.fill('#target-yaw','120');await page.click('#goto');
 await page.waitForFunction(()=>sent.some(row=>row.join(' ')==='GOTOYAW 100000 200000 30000'));
 await page.click('#origin');await page.waitForFunction(()=>!StartFrameUI.isAligned());assert(await page.locator('#goto').isDisabled());
 await page.click('#disarm');await page.waitForFunction(()=>!document.getElementById('start-apply').disabled);await page.evaluate(()=>board.poseBehavior='reject');await page.click('#start-apply');
 await page.waitForFunction(()=>document.getElementById('start-frame-status').textContent.includes('未确认'));assert.equal(await page.textContent('#start-frame-state'),'未确认');
 await page.evaluate(()=>board.poseBehavior='ok');await page.click('#start-apply');await page.waitForFunction(()=>StartFrameUI.isAligned());
 await page.click('#tab-field');await page.locator('#field-apply-display').evaluate(e=>e.closest('details').open=true);await page.click('#field-apply-display');assert(!await page.evaluate(()=>StartFrameUI.isAligned()));
 await page.click('#tab-control');await page.click('#start-apply');await page.waitForFunction(()=>StartFrameUI.isAligned());await page.click('#connect');await page.waitForFunction(()=>document.getElementById('connect').textContent==='连接串口');assert(!await page.evaluate(()=>StartFrameUI.isAligned()));
 for(const [width,height] of [[1536,900],[1360,800],[1280,720],[1024,768]]){
   await page.setViewportSize({width,height});await page.waitForTimeout(60);assert(await page.evaluate(()=>document.documentElement.scrollHeight<=innerHeight+1));assert(await page.locator('#stop').isVisible());
 }
 await page.setViewportSize({width:1536,height:900});await page.selectOption('#field-zone','1');await page.reload();await page.waitForSelector('#start-apply');await page.screenshot({path:path.join(root,'preview.png'),fullPage:true});
 assert.deepEqual(errors,[]);
 console.log('PASS dual-start browser (mock): ACK/readback/fresh sequence, two zero headings, map/local payloads, zone switch, origin reset, rejected POSE, manual override, disconnect, one-screen layout. No hardware.');
 }finally{await browser.close();server.close();}
})().catch(e=>{console.error(e);server.close();process.exitCode=1;});
