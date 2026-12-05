/* Test-only serial adapter to the compiled actual C parser/service; no hardware access. */
const {chromium}=require(process.env.NAV_PLAYWRIGHT||'playwright');
const {spawn}=require('node:child_process'),{createServer}=require('node:http'),fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const root=path.resolve(__dirname,'..');
const native=spawn((process.env.NAV_TEST_RUNNER||path.join(__dirname,'native-build/protocol_runner.exe')),[],{windowsHide:true,stdio:['pipe','pipe','inherit']});
let output='',waiting=null,queue=Promise.resolve();
native.stdout.on('data',chunk=>{output+=chunk;if(waiting){clearTimeout(waiting.idle);waiting.idle=setTimeout(()=>{const w=waiting;waiting=null;clearTimeout(w.deadline);const text=output;output='';w.resolve(text);},5);}});
function rpc(text){const task=queue.then(()=>new Promise((resolve,reject)=>{const deadline=setTimeout(()=>{waiting=null;reject(new Error('native C runner timed out'));},1500);waiting={resolve,reject,deadline,idle:null};native.stdin.write(text);}));queue=task.catch(()=>{});return task;}
const server=createServer(async(req,res)=>{
 try{const url=new URL(req.url,'http://localhost');if(url.pathname==='/native'&&req.method==='POST'){let body='';for await(const chunk of req)body+=chunk;if(body.length>256)throw new Error('oversized test frame');res.setHeader('Content-Type','text/plain');res.end(await rpc(body));return;}
 const name=url.pathname.slice(1)||'index.html';if(!/^[a-z_]+\.(html|js|css)$/.test(name)){res.writeHead(404).end();return;}res.setHeader('Content-Type',name.endsWith('.html')?'text/html; charset=utf-8':name.endsWith('.css')?'text/css':'text/javascript');res.end(fs.readFileSync(path.join(root,name)));}
 catch(e){res.writeHead(500).end(e.message);}
});
function fixture(){
 let controller,cancelled=false;window.testSent=[];window.testPorts=0;
 const port={async open(){cancelled=false;this.readable=new ReadableStream({start(c){controller=c;},cancel(){cancelled=true;}});this.writable=new WritableStream({async write(chunk){const text=new TextDecoder().decode(chunk),[id,verb,...args]=text.slice(1).split('*')[0].split(' ');window.testSent.push([verb,...args]);let answer;
 if(window.noPolicy&&verb==='NAVPOLICY')answer=new TextDecoder().decode(encodeFrame(Number(id),'ERR 6'));
 else if(window.v2Firmware&&verb==='NAVINFO')answer=new TextDecoder().decode(encodeFrame(Number(id),'NAVINFO 2 58248 60171 64 8 1'));
 else if(window.v1Firmware&&verb==='NAVINFO')answer=new TextDecoder().decode(encodeFrame(Number(id),'NAVINFO 1 32755 30440 64 8'));
 else if(window.oldFirmware&&verb==='NAVINFO')answer=new TextDecoder().decode(encodeFrame(Number(id),'ERR 6'));
 else answer=await fetch('/native',{method:'POST',body:text}).then(r=>r.text());
 if(window.corruptPoints&&verb==='NAVPOINTS'){const body=answer.slice(1).split('*')[0].split(' ');if(Number(body[6])>0){body[7]=String(Number(body[7])+1000);answer=new TextDecoder().decode(encodeFrame(Number(body[0]),body.slice(1).join(' ')));}}
 if(window.corruptActions&&verb==='NAVACTS'){const body=answer.slice(1).split('*')[0].split(' ');if(Number(body[6])>0){body[10]=String(Number(body[10])+90000);answer=new TextDecoder().decode(encodeFrame(Number(body[0]),body.slice(1).join(' ')));}}
 if(window.corruptTurn&&verb==='NAVPATH'){const body=answer.slice(1).split('*')[0].split(' ');body[9]='2';answer=new TextDecoder().decode(encodeFrame(Number(body[0]),body.slice(1).join(' ')));}
 if(window.corruptRoute&&verb==='NAVPATH'){const body=answer.slice(1).split('*')[0].split(' ');body[7]=String(Number(body[7])+1000);answer=new TextDecoder().decode(encodeFrame(Number(body[0]),body.slice(1).join(' ')));}
 if(answer&&!cancelled)controller.enqueue(new TextEncoder().encode(answer));}});},async close(){}};
 Object.defineProperty(navigator,'serial',{configurable:true,value:{requestPort:async()=>{window.testPorts++;return port;}}});
}
(async()=>{
 await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));const url='http://127.0.0.1:'+server.address().port;
 const browser=await chromium.launch({headless:true,executablePath:process.env.NAV_BROWSER||'C:/Program Files/Google/Chrome/Application/chrome.exe'});
 try{
 const context=await browser.newContext({viewport:{width:1536,height:900}}),page=await context.newPage(),errors=[];page.on('pageerror',e=>errors.push(e.message));
 await page.addInitScript(fixture);await page.goto(url);await page.waitForSelector('#field-stage-select');assert(await page.locator('#field-upload').isDisabled());await page.screenshot({path:path.join(root,'preview.png'),fullPage:true});
 await page.click('#connect');await page.waitForFunction(()=>!document.getElementById('field-upload').disabled);assert.equal(await page.evaluate(()=>testPorts),1);
 await page.click('#tab-field');await page.locator('#field-mcu-section summary').click();
 let cases=0;
 for(const zone of ['1','2'])for(const kind of ['clear','road','junction','unreachable']){
   await page.selectOption('#field-zone',zone);await page.click('[data-field-example="'+kind+'"]');
   await page.click('#field-upload');await page.waitForFunction(()=>!document.getElementById('field-mcu-plan').disabled);
   await page.click('#field-mcu-plan');await page.waitForFunction(()=>document.getElementById('field-source-select').value==='mcu',{},{timeout:10000});
   assert.match(await page.locator('#field-plan-source').innerText(),/MCU/);assert.match(await page.locator('#field-odom-route').innerText(),/MCU里程计点/);assert.equal((await page.locator('#field-result-status').getAttribute('class')).includes('bad'),kind==='unreachable');
   await page.waitForFunction(()=>!window.NavClient.isBusy());assert.match(await page.locator('#nav-client-status').innerText(),/未执行运动/);
   await page.selectOption('#field-source-select','offline');assert.match(await page.locator('#field-plan-source').innerText(),/离线/);await page.selectOption('#field-source-select','mcu');cases++;
 }
 await page.selectOption('#field-zone','1');await page.click('[data-field-example="clear"]');await page.click('#field-upload');await page.waitForFunction(()=>!document.getElementById('field-mcu-plan').disabled);await page.click('#field-mcu-plan');await page.waitForFunction(()=>document.getElementById('field-source-select').value==='mcu');
 assert.match(await page.textContent('#field-route'),/N0〔转至 0°〕/);
 assert.equal(await page.locator('[data-turn-node]').getAttribute('data-turn-node'),'0');
 assert.equal(await page.locator('[data-action-preview]').getAttribute('data-yaw'),'0');
 await page.selectOption('#field-stage-select','1');await page.waitForFunction(()=>document.getElementById('field-route').textContent.includes('N5〔转至 90°〕'));
 assert.equal(await page.locator('[data-turn-node]').getAttribute('data-turn-node'),'5');assert.equal(await page.locator('[data-action-preview]').getAttribute('data-type'),'2');assert.equal(await page.locator('[data-action-preview]').getAttribute('data-yaw'),'90');assert.equal(await page.locator('[data-turn-envelope]').count(),1);
 await page.selectOption('#field-action-select','0');assert.equal(await page.locator('[data-action-preview]').getAttribute('data-yaw'),'0');await page.selectOption('#field-action-select','2');assert.equal(await page.locator('[data-action-preview]').getAttribute('data-yaw'),'90');
 await page.selectOption('#field-heading-phase','1');assert.match(await page.locator('#field-heading-summary').innerText(),/首个中间节点 N5/);
 assert.equal((await rpc('!motion\n')).trim(),'!MOTION 0');
 await page.setInputFiles('#field-file',path.join(root,'examples','绕行示例_N3-N8-N6.json'));
 await page.click('#field-upload');await page.waitForFunction(()=>!document.getElementById('field-mcu-plan').disabled);await page.click('#field-mcu-plan');await page.waitForFunction(()=>document.getElementById('field-source-select').value==='mcu');await page.waitForFunction(()=>!window.NavClient.isBusy());
 await page.selectOption('#field-stage-select','3');assert.match(await page.textContent('#field-route'),/N3 → N8〔转至 -180°〕 → N6/);
 await page.selectOption('#field-source-select','offline');assert.match(await page.textContent('#field-route'),/N3 → N8〔转至 -180°〕 → N6/);await page.selectOption('#field-source-select','mcu');
 await page.screenshot({path:process.env.NAV_TEST_SCREENSHOT||path.join(require('node:os').tmpdir(),'27gongxun-clearance-policy.png'),fullPage:true});
 // Freeze/CRC across a maximum-size upload, with heartbeats continuing in the original session.
 const big=await page.evaluate(()=>{const s=Planner.defaultScene();s.obstacles=Array.from({length:64},(_,i)=>({id:i+1,x:1650,y:1200,r:25}));return s;});
 await page.setInputFiles('#field-file',{name:'64.json',mimeType:'application/json',buffer:Buffer.from(JSON.stringify(big))});await page.waitForFunction(()=>document.getElementById('field-count').textContent.includes('64 / 64'));
 await page.click('#field-upload');await page.waitForFunction(()=>!document.getElementById('field-mcu-plan').disabled,{},{timeout:15000});await page.click('#field-mcu-plan');await page.waitForFunction(()=>document.getElementById('field-source-select').value==='mcu',{},{timeout:10000});
 // Semantic result validation: valid frame CRC cannot hide an incorrect path length.
 await page.evaluate(()=>window.corruptRoute=true);await page.click('#field-mcu-plan');await page.waitForFunction(()=>document.getElementById('nav-client-status').textContent.includes('规划失败'),{},{timeout:10000});assert.equal(await page.inputValue('#field-source-select'),'offline');await page.evaluate(()=>window.corruptRoute=false);
 await page.click('#field-upload');await page.waitForFunction(()=>!document.getElementById('field-mcu-plan').disabled);await page.evaluate(()=>window.corruptPoints=true);await page.click('#field-mcu-plan');await page.waitForFunction(()=>document.getElementById('nav-client-status').textContent.includes('规划失败'),{},{timeout:10000});assert.equal(await page.inputValue('#field-source-select'),'offline');await page.evaluate(()=>window.corruptPoints=false);
 for(const flag of ['corruptActions','corruptTurn']){await page.click('#field-upload');await page.waitForFunction(()=>!document.getElementById('field-mcu-plan').disabled);await page.evaluate(name=>window[name]=true,flag);await page.click('#field-mcu-plan');await page.waitForFunction(()=>document.getElementById('nav-client-status').textContent.includes('规划失败'),{},{timeout:10000});assert.equal(await page.inputValue('#field-source-select'),'offline');await page.evaluate(name=>window[name]=false,flag);}

 // Upload invalidation and map identity checks.
 await page.click('[data-field-example="clear"]');await page.click('#field-upload');await page.waitForFunction(()=>!document.getElementById('field-mcu-plan').disabled);await page.click('[data-field-example="road"]');assert(await page.locator('#field-mcu-plan').isDisabled());
 const changed=await page.evaluate(()=>{const s=FieldView.getScene();s.map.nodes[8].x=410;for(const e of s.map.edges)if(e.b===8)e.points[e.points.length-1].x=410;return s;});
 await page.setInputFiles('#field-file',{name:'changed-map.json',mimeType:'application/json',buffer:Buffer.from(JSON.stringify(changed))});await page.waitForFunction(()=>document.getElementById('nav-client-status').textContent.includes('地图不同'));assert(await page.locator('#field-upload').isDisabled());
 await page.locator('#field-reset').evaluate(e=>e.closest('details').open=true);await page.click('#field-reset');await page.waitForFunction(()=>!document.getElementById('field-upload').disabled);
 await page.click('#field-upload');await page.waitForFunction(()=>!document.getElementById('field-mcu-plan').disabled);await page.click('#field-mcu-plan');await page.waitForFunction(()=>document.getElementById('field-source-select').value==='mcu');await page.click('#stop');assert.equal(await page.inputValue('#field-source-select'),'offline');
 for(const [width,height] of [[1536,900],[1360,800],[1280,720],[1024,768]]){await page.setViewportSize({width,height});await page.waitForTimeout(50);assert(await page.evaluate(()=>document.documentElement.scrollHeight<=innerHeight+1));for(const tab of ['control','field','motors','tuning']){await page.click('#tab-'+tab);assert(await page.locator('#stop').isVisible());}}
 await page.click('#connect');await page.waitForFunction(()=>document.getElementById('connect').textContent==='连接串口');assert(await page.locator('#field-upload').isDisabled());assert.equal(await page.inputValue('#field-source-select'),'offline');
 // The old HELLO remains usable with legacy firmware; an unsupported extension is nonfatal.
 await page.evaluate(()=>window.v2Firmware=true);await page.click('#connect');await page.waitForFunction(()=>document.getElementById('nav-client-status').textContent.includes('导航接口不匹配'));assert(await page.locator('#field-upload').isDisabled());await page.click('#connect');await page.waitForFunction(()=>document.getElementById('connect').textContent==='连接串口');await page.evaluate(()=>window.v2Firmware=false);
 await page.evaluate(()=>window.v1Firmware=true);await page.click('#connect');await page.waitForFunction(()=>document.getElementById('nav-client-status').textContent.includes('导航接口不匹配'));assert(await page.locator('#field-upload').isDisabled());assert.match(await page.locator('#link-state').innerText(),/通信正常/);await page.click('#connect');await page.waitForFunction(()=>document.getElementById('connect').textContent==='连接串口');
 await page.evaluate(()=>{window.v1Firmware=false;window.oldFirmware=true;});await page.click('#connect');await page.waitForFunction(()=>document.getElementById('nav-client-status').textContent.includes('不支持'));assert(await page.locator('#field-upload').isDisabled());assert.match(await page.locator('#link-state').innerText(),/通信正常/);await page.click('#connect');
 await page.evaluate(()=>{window.oldFirmware=false;window.noPolicy=true;});await page.click('#connect');await page.waitForFunction(()=>document.getElementById('nav-client-status').textContent.includes('同距择优'));assert(await page.locator('#field-upload').isDisabled());assert.match(await page.locator('#link-state').innerText(),/通信正常/);await page.click('#connect');
 assert.deepEqual(errors,[]);console.log('PASS browser ↔ actual native C: '+cases+' complete scenarios, 64 obstacles, checksums, live heartbeat, MCU first-node turns/actions/heading preview, odometry points, source switching, bad path/coordinate/action/turn-index rejection, scene invalidation, map mismatch, STOP, reconnect/old firmware, single-screen tabs. No physical hardware.');
 }finally{await browser.close();native.kill();server.close();}
})().catch(e=>{console.error(e);native.kill();server.close();process.exitCode=1;});
