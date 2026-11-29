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
 if(window.corruptFault&&verb==='FAULTGET'&&args[1]==='2'){const body=answer.slice(1).split('*')[0].split(' ');body[2]=String(Number(body[2])+1);answer=new TextDecoder().decode(encodeFrame(Number(body[0]),body.slice(1).join(' ')));}
 if(answer&&!cancelled)controller.enqueue(new TextEncoder().encode(answer));}});},async close(){}};
 Object.defineProperty(navigator,'serial',{configurable:true,value:{requestPort:async()=>{window.testPorts++;return port;}}});
}

let clockTimer;
(async()=>{
 await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));const url='http://127.0.0.1:'+server.address().port;
 const browser=await chromium.launch({headless:true,executablePath:process.env.NAV_BROWSER||'C:/Program Files/Google/Chrome/Application/chrome.exe'});
 try{
  const page=await browser.newPage({viewport:{width:1536,height:900}}),errors=[];page.on('pageerror',e=>errors.push(e.message));await page.addInitScript(fixture);await page.goto(url);await page.click('#tab-motors');
  assert.match(await page.textContent('#fault-summary'),/连接配套固件/);assert.equal(await page.evaluate(()=>testSent.filter(r=>r[0]==='FAULTGET').length),0);
  await page.click('#connect');await page.waitForFunction(()=>document.getElementById('fault-state').textContent==='接口已就绪');
  clockTimer=setInterval(()=>void rpc('!tick 20\n').catch(()=>{}),20);
  await rpc('!fault 5\n');await page.waitForFunction(()=>document.getElementById('fault-state').textContent==='已保存 #1');
  assert.match(await page.textContent('#fault-summary'),/里程计轮位计数跳变.*右前轮/);
  assert.match(await page.textContent('#fault-detail'),/-9007199254740993/);assert.match(await page.textContent('#fault-detail'),/100000/);assert.match(await page.textContent('#fault-detail'),/0xFFFFFFFF/);
  assert.match(await page.textContent('#fault-detail'),/最小累计窗 20 ms/);await page.click('.fault-times summary');assert.match(await page.textContent('.fault-times'),/1002 → 1022 ms，间隔 20 ms/);
  let saved=await page.evaluate(()=>motorLog.records.flat().filter(r=>r[2]==='故障快照').length);assert.equal(saved,4);
  const gets=await page.evaluate(()=>testSent.filter(r=>r[0]==='FAULTGET').length);assert.equal(gets,5);await page.waitForTimeout(600);assert.equal(await page.evaluate(()=>testSent.filter(r=>r[0]==='FAULTGET').length),gets);
  await page.evaluate(()=>{window.corruptFault=true;});await rpc('!fault 14\n');await page.waitForTimeout(700);
  assert.equal(await page.evaluate(()=>motorLog.records.flat().filter(r=>r[2]==='故障快照').length),4);assert(!/已保存 #2/.test(await page.textContent('#fault-state')));
  await page.evaluate(()=>{window.corruptFault=false;});await page.waitForFunction(()=>document.getElementById('fault-state').textContent==='已保存 #2');
  assert.match(await page.textContent('#fault-summary'),/整组轮速发送失败.*轮位未指定/);
  assert.equal(await page.evaluate(()=>motorLog.records.flat().filter(r=>r[2]==='故障快照').length),8);
  const csv=await page.evaluate(()=>motorLog.csv());assert.match(csv,/具体故障原因/);assert.match(csv,/里程计轮位计数跳变/);assert.match(csv,/整组轮速发送失败/);assert.match(csv,/'-9007199254740993/);
  for(const [w,h] of [[1536,900],[1280,720],[1024,768]]){await page.setViewportSize({width:w,height:h});assert(await page.evaluate(()=>document.documentElement.scrollHeight<=innerHeight+1));assert(await page.locator('#stop').isVisible());}
  await page.setViewportSize({width:1536,height:900});await page.locator('.fault-card').scrollIntoViewIfNeeded();await page.screenshot({path:process.env.NAV_TEST_SCREENSHOT||path.join(require('node:os').tmpdir(),'27gongxun-odom-window-test.png'),fullPage:true});
  clearInterval(clockTimer);clockTimer=null;await page.click('#connect');await page.waitForFunction(()=>document.getElementById('connect').textContent==='连接串口');
  assert.match(await page.textContent('#fault-summary'),/离线缓存/);assert.match(await page.evaluate(()=>motorLog.csv()),/整组轮速发送失败/);assert(await page.locator('#export-log').isEnabled());
  assert.equal(await page.evaluate(()=>testSent.filter(r=>r[0]==='AXREAD').length),0);assert.deepEqual(errors,[]);
  console.log('PASS browser to actual C FAULT parser: auto five-page read, exact int64, atomic rejection/recovery, no duplicate CSV snapshot, disconnect export, one-screen layout. Chassis feedback fixture; no hardware.');
 }finally{if(clockTimer)clearInterval(clockTimer);await browser.close();native.kill();server.close();}
})().catch(e=>{console.error(e);if(clockTimer)clearInterval(clockTimer);native.kill();server.close();process.exitCode=1;});
