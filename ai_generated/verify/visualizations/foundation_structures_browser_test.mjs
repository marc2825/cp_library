import assert from 'node:assert/strict';
import {spawn} from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import {fileURLToPath,pathToFileURL} from 'node:url';

const browserIndex=process.argv.indexOf('--browser');
if(browserIndex<0)throw Error('--browser /path/to/chromium is required');
const root=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'../..');
const temporary=fs.mkdtempSync(path.join(os.tmpdir(),'cp-foundation-structures-browser-'));
const browser=spawn(process.argv[browserIndex+1],['--headless','--no-sandbox','--disable-gpu','--disable-dev-shm-usage','--no-first-run','--disable-breakpad','--remote-debugging-port=0',`--user-data-dir=${temporary}`,'about:blank'],{stdio:['ignore','ignore','pipe']});
let socket,closeBrowser;
try{
  const endpoint=await new Promise((resolve,reject)=>{
    let error='';const timeout=setTimeout(()=>reject(Error(`Chromium startup timeout: ${error}`)),10000);
    browser.on('error',reject);browser.on('exit',code=>{clearTimeout(timeout);reject(Error(`Chromium exited ${code}: ${error}`));});
    browser.stderr.on('data',data=>{error+=data;const match=error.match(/DevTools listening on (ws:\/\/\S+)/);if(match){clearTimeout(timeout);resolve(match[1]);}});
  });
  socket=new WebSocket(endpoint);await new Promise((resolve,reject)=>{socket.addEventListener('open',resolve,{once:true});socket.addEventListener('error',reject,{once:true});});
  let id=0;const pending=new Map(),errors=[];
  socket.addEventListener('message',event=>{const m=JSON.parse(event.data);if(m.method==='Runtime.exceptionThrown')errors.push(m.params.exceptionDetails.text);if(m.id){const r=pending.get(m.id);pending.delete(m.id);m.error?r.reject(Error(JSON.stringify(m.error))):r.resolve(m.result);}});
  const send=(method,params={},sessionId)=>new Promise((resolve,reject)=>{const next=++id;pending.set(next,{resolve,reject});socket.send(JSON.stringify({id:next,method,params,...(sessionId?{sessionId}:{})}));});
  closeBrowser=()=>send('Browser.close');
  const {targetId}=await send('Target.createTarget',{url:'about:blank'}),{sessionId}=await send('Target.attachToTarget',{targetId,flatten:true});
  const command=(method,params={})=>send(method,params,sessionId);await command('Page.enable');await command('Runtime.enable');
  const evaluate=async expression=>{const r=await command('Runtime.evaluate',{expression,returnByValue:true,awaitPromise:true});if(r.exceptionDetails)throw Error(JSON.stringify(r.exceptionDetails));return r.result.value;};
  const check=async expression=>assert.equal(await evaluate(expression),true,expression);
  const click=async id=>evaluate(`document.getElementById(${JSON.stringify(id)}).click()`);
  const wait=async expression=>{for(let i=0;i<100;i++){if(await evaluate(expression))return;await new Promise(resolve=>setTimeout(resolve,50));}throw Error(`timeout: ${expression}`);};
  const shot=async suffix=>{const i=process.argv.indexOf('--screenshot');if(i>=0){const screenshot=await command('Page.captureScreenshot',{format:'png'});fs.writeFileSync(process.argv[i+1].replace(/\.png$/,`-${suffix}.png`),Buffer.from(screenshot.data,'base64'));}};
  // 図解は 5 件とも新しい UI の分野ごとのページへ移した（visualizations/assets/moved.js）。旧ページは移した先の一覧だけを出す。
  // 移した先の図解（例・手順・入力の変更・C++ との一致）は basic_utility_browser_test.mjs・basic_utility_model_test.js などの移した先のテストが確かめる。
  // 旧ページのモデル（foundation_structures/model.js）は foundation_structures_model_test.js が引き続き確かめる
  const require=(await import('node:module')).createRequire(import.meta.url);
  const redirects=require('../../visualizations/assets/moved.js'),model=require('../../visualizations/foundation_structures/model.js');
  const page=pathToFileURL(path.join(root,'visualizations/foundation_structures/index.html')).href,modes=model.modes.map(m=>m.id);
  assert.equal(modes.length,5);
  assert.ok(modes.every(mode=>!redirects.kept('foundation_structures',mode)&&redirects.target('foundation_structures',mode)));
  await command('Emulation.setDeviceMetricsOverride',{width:1280,height:1000,deviceScaleFactor:1,mobile:false});
  await command('Page.navigate',{url:page});
  await wait("document.readyState==='complete'&&!!document.getElementById('moved-notice')");
  assert.equal(await evaluate("document.querySelectorAll('#moved-list a').length"),modes.length);
  for(const href of await evaluate("[...document.querySelectorAll('a[href]')].map(a=>a.href)"))assert.ok(fs.existsSync(fileURLToPath(href.split('#')[0])),href);
  await command('Emulation.setDeviceMetricsOverride',{width:390,height:844,deviceScaleFactor:1,mobile:true});
  await check('document.documentElement.scrollWidth<=391');await shot('moved');
  await command('Emulation.setDeviceMetricsOverride',{width:1280,height:1000,deviceScaleFactor:1,mobile:false});
  // 旧 URL は移した先へ転送する（名前の変わったモードは新しい名前へ）
  for(const mode of modes){
    const target=redirects.target('foundation_structures',mode),renamed=redirects.renamed('foundation_structures',mode);
    await command('Page.navigate',{url:`${page}?case=${mode}#${mode}`});
    await wait(`location.pathname.endsWith('/${target}/index.html')&&location.hash===${JSON.stringify('#'+renamed)}&&!!window.Viewer&&Viewer.current.mode===${JSON.stringify(renamed)}`);
  }
  assert.deepEqual(errors,[]);
  console.log(`共通基盤 F-08〜F-10 browser: all ${modes.length} modes moved; moved-notice list, local links, 390px layout and ${modes.length} redirects passed`);
}finally{
  if(closeBrowser&&socket?.readyState===WebSocket.OPEN){await Promise.race([closeBrowser(),new Promise(resolve=>setTimeout(resolve,1500))]).catch(()=>{});socket.close();}
  if(browser.exitCode===null)browser.kill('SIGKILL');
  await new Promise(resolve=>setTimeout(resolve,100));fs.rmSync(temporary,{recursive:true,force:true});
}
