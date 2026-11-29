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
 if(window.v2Firmware&&verb==='NAVINFO')answer=new TextDecoder().decode(encodeFrame(Number(id),'NAVINFO 2 58248 60171 64 8 1'));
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
let clockTimer;
(async()=>{
 await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));const url='http://127.0.0.1:'+server.address().port;
 const browser=await chromium.launch({headless:true,executablePath:process.env.NAV_BROWSER||'C:/Program Files/Google/Chrome/Application/chrome.exe'});
 try{
 const page=await browser.newPage({viewport:{width:1536,height:900}}),errors=[];page.on('pageerror',e=>errors.push(e.message));await page.addInitScript(fixture);await page.goto(url);await page.waitForSelector('#aux-5-enable',{state:'attached'});
 assert(await page.locator('#aux-5-enable').isDisabled());assert.equal(await page.evaluate(()=>testSent.filter(r=>r[0]==='AXEN').length),0);
 await page.click('#connect');await page.waitForFunction(()=>!document.getElementById('aux-5-enable').disabled);await page.click('#tab-motors');
 clockTimer=setInterval(()=>void rpc('!tick 20\n').catch(()=>{}),20);
 await page.click('#aux-5-enable');await page.waitForFunction(()=>document.getElementById('aux-5-enabled').textContent.includes('已确认'));
 assert.match(await page.textContent('#aux-6-enabled'),/未知|失能/);assert(await page.locator('#aux-6-position').isDisabled());
 const counts=await rpc('!auxcounts\n');await page.waitForTimeout(1000);const counts2=await rpc('!auxcounts\n');assert.deepEqual(counts2.split(' ').slice(0,3),counts.split(' ').slice(0,3));
 assert.equal(await page.evaluate(()=>testSent.filter(r=>r[0]==='AXREAD').length),0);
 await page.fill('#aux-5-rpm','12.3');await page.locator('#aux-5-positive').hover();await page.mouse.down();
 await page.waitForFunction(()=>testSent.some(r=>r.join(' ')==='AXSPD 5 123 0'));await page.waitForTimeout(700);
 assert.match(await page.textContent('#aux-5-message'),/速度命令已下发/);await page.mouse.up();
 await page.waitForFunction(()=>testSent.some(r=>r.join(' ')==='AXSTOP 5'));await page.waitForFunction(()=>!document.getElementById('aux-5-position').disabled);
 await page.fill('#aux-5-pulse','-1200');await page.click('#aux-5-position');await page.waitForFunction(()=>testSent.some(r=>r.join(' ')==='AXPOS 5 2 -1200 123 0'));
 await rpc('!auxpos 5 -9007199254740993\n');await rpc('!auxflags 5 3\n');await page.click('#aux-5-read');
 await page.waitForFunction(()=>document.getElementById('aux-5-feedback').textContent.includes('-9007199254740993'));await page.waitForFunction(()=>document.getElementById('aux-5-message').textContent.includes('位置到位已确认'));
 await page.click('#aux-6-enable');await page.waitForFunction(()=>document.getElementById('aux-6-enabled').textContent.includes('已确认'));
 await page.locator('#aux-6-negative').hover();await page.mouse.down();await page.waitForFunction(()=>testSent.some(r=>r.join(' ')==='AXSPD 6 -100 0'));
 await page.keyboard.press('Escape');await page.mouse.up();await page.waitForFunction(()=>document.getElementById('aux-6-message').textContent.includes('停止命令已下发'));
 assert.equal(await page.evaluate(()=>testSent.filter(r=>r[0]==='AXEN'&&r[1]==='1').length),0);
 const queries=await page.evaluate(()=>testSent.filter(r=>r[0]==='AXREAD').length);await page.waitForTimeout(500);assert.equal(await page.evaluate(()=>testSent.filter(r=>r[0]==='AXREAD').length),queries);
 for(const [w,h] of [[1536,900],[1280,720],[1024,768]]){await page.setViewportSize({width:w,height:h});assert(await page.evaluate(()=>document.documentElement.scrollHeight<=innerHeight+1));assert(await page.locator('#stop').isVisible());}
 clearInterval(clockTimer);clockTimer=null;await page.click('#connect');await page.waitForFunction(()=>document.getElementById('connect').textContent==='连接串口');assert(await page.locator('#aux-5-enable').isDisabled());
 await page.setViewportSize({width:1536,height:900});await page.reload();await page.waitForSelector('#aux-5-enable',{state:'attached'});await page.click('#tab-motors');await page.screenshot({path:path.join(root,'preview.png'),fullPage:true});
 assert.deepEqual(errors,[]);console.log('PASS 05/06 browser to actual C: independent enable, no steady flags/AXREAD polling, hold/release speed, signed position and int64 feedback, manual read, global STOP, disconnect, layout. No physical hardware.');
 }finally{if(clockTimer)clearInterval(clockTimer);await browser.close();native.kill();server.close();}
})().catch(e=>{console.error(e);if(clockTimer)clearInterval(clockTimer);native.kill();server.close();process.exitCode=1;});
