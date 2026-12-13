import assert from 'node:assert/strict';
import {spawn} from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import {fileURLToPath,pathToFileURL} from 'node:url';
import {createRequire as requireFrom} from 'node:module';

// 新しい UI のページへ移した図解は、旧ページの選択肢から外れる（visualizations/assets/moved.js）。構文解析の 3 件は parsing のページへ移した。
const moved=requireFrom(import.meta.url)('../../visualizations/assets/moved.js');

const browserIndex=process.argv.indexOf('--browser');
if(browserIndex<0)throw Error('--browser /path/to/chromium is required');
const root=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'../..');
const temporary=fs.mkdtempSync(path.join(os.tmpdir(),'cp-search-parsing-browser-'));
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
  const all=JSON.parse(fs.readFileSync(path.join(root,'verify/search_parsing_extensions/manifest.json'),'utf8')).algorithms,entries=all.filter(e=>moved.kept('search_parsing_extensions',e.mode));
  const expected=JSON.parse(fs.readFileSync(path.join(root,'verify/search_parsing_extensions/visualization_expected.json'),'utf8'));
  await command('Emulation.setDeviceMetricsOverride',{width:1280,height:1000,deviceScaleFactor:1,mobile:false});
  for(const {mode} of entries){
    await command('Page.navigate',{url:pathToFileURL(path.join(root,'visualizations/search_parsing_extensions/index.html')).href+'#'+mode});
    await wait(`document.readyState==='complete'&&document.getElementById('mode')?.value===${JSON.stringify(mode)}&&document.getElementById('step-title')?.textContent.length>0`);
    await check("document.getElementById('input-error').textContent===''");
    assert.deepEqual(JSON.parse(await evaluate("document.getElementById('result').textContent")),expected[mode]);
    await click('finish');await check("document.getElementById('next').disabled");
    await click('previous');await click('first');await check("document.getElementById('previous').disabled");
    await click('next');await check("!document.getElementById('previous').disabled");
    await click('play');await new Promise(resolve=>setTimeout(resolve,750));await click('play');
    for(const href of await evaluate("[...document.querySelectorAll('a[href]')].map(a=>a.href)"))assert.ok(fs.existsSync(fileURLToPath(href)),href);
    await evaluate("document.getElementById('input').value='{' ");await click('run');
    await check("document.getElementById('input-error').textContent.length>0");await click('sample');
    await check("document.getElementById('input-error').textContent===''");
    if(['tsp_neighborhood','delta_beam_search','regex_nfa'].includes(mode)){await click('finish');await click('previous');await evaluate("document.querySelector('.viewer').scrollIntoView()");await check("document.getElementById('forest').children.length>0");await shot(mode);}
    await command('Emulation.setDeviceMetricsOverride',{width:390,height:844,deviceScaleFactor:1,mobile:true});
    await check('document.documentElement.scrollWidth<=391');
    if(mode==='regex_nfa'){await click('finish');await click('previous');await evaluate("document.querySelector('.viewer').scrollIntoView()");await shot(`${mode}-mobile`);}
    await command('Emulation.setDeviceMetricsOverride',{width:1280,height:1000,deviceScaleFactor:1,mobile:false});
  }
  const changes={undo_manager:x=>x.rollback=false,index_set:x=>x.operations.push(['insert',5]),tsp_neighborhood:x=>x.last=2,fast_annealing_acceptance:x=>x.loss=2,delta_beam_search:x=>x.width=1,chokudai_search:x=>x.max_expansions=2,parallel_search:x=>x.seed=17,distribution_sampling:x=>x.weights=[2,1,5],expression_parser:x=>x.expression='2^3^2',automata:x=>x.accepting=[1],regex_nfa:x=>x.pattern='a*b?'};
  const {createRequire}=await import('node:module');const require=createRequire(import.meta.url),model=require('../../visualizations/search_parsing_extensions/model.js');
  const edited=model.modes.filter(m=>moved.kept('search_parsing_extensions',m.id)).map(m=>{const input=structuredClone(m.sample);changes[m.id](input);return [m.id,input,model.trace(m.id,input).result];});
  for(const [mode,input,want] of edited){
    await evaluate(`document.getElementById('mode').value=${JSON.stringify(mode)};document.getElementById('mode').dispatchEvent(new Event('change'));document.getElementById('input').value=${JSON.stringify(JSON.stringify(input))}`);
    await click('run');await check("document.getElementById('input-error').textContent===''");
    assert.deepEqual(JSON.parse(await evaluate("document.getElementById('result').textContent")),want);
  }
  // 移したモードの古い URL は移動先へ転送する
  const movedModes=all.filter(e=>!moved.kept('search_parsing_extensions',e.mode)).map(e=>e.mode);
  for(const mode of movedModes){
    await command('Page.navigate',{url:pathToFileURL(path.join(root,'visualizations/search_parsing_extensions/index.html')).href+'#'+mode});
    const target=moved.target('search_parsing_extensions',mode);
    await wait(`location.pathname.endsWith('/${target}/index.html')&&location.hash===${JSON.stringify('#'+moved.renamed('search_parsing_extensions',mode))}`);
  }
  if(entries.length){
    // 選択肢は移していないモードだけで、既定はその先頭
    await command('Page.navigate',{url:pathToFileURL(path.join(root,'visualizations/search_parsing_extensions/index.html')).href+'?case=kept'});
    await wait("document.readyState==='complete'&&document.getElementById('mode')?.value.length>0");
    assert.deepEqual(await evaluate("[...document.getElementById('mode').options].map(o=>o.value)"),entries.map(e=>e.mode));
    assert.equal(await evaluate("document.getElementById('mode').value"),entries[0].mode);
  }else{
    // すべて移したあとは、移した先の一覧を出す
    await command('Emulation.setDeviceMetricsOverride',{width:1280,height:1000,deviceScaleFactor:1,mobile:false});
    await command('Page.navigate',{url:pathToFileURL(path.join(root,'visualizations/search_parsing_extensions/index.html')).href});
    await wait("document.readyState==='complete'&&!!document.getElementById('moved-notice')");
    assert.equal(await evaluate("document.querySelectorAll('#moved-list a').length"),new Set(all.map(e=>e.mode)).size);
    for(const href of await evaluate("[...document.querySelectorAll('#moved-list a')].map(a=>a.href)"))assert.ok(fs.existsSync(fileURLToPath(href.split('#')[0])),href);
    await command('Emulation.setDeviceMetricsOverride',{width:390,height:844,deviceScaleFactor:1,mobile:true});
    await check('document.documentElement.scrollWidth<=391');await shot('moved');
  }
  assert.deepEqual(errors,[]);
  console.log(entries.length?`search/parsing browser: ${entries.length} modes (moved modes left out), ${edited.length} edited inputs, ${movedModes.length} redirects, editable input, navigation, autoplay, errors, kept options, local links and 390px layout passed`:`search/parsing browser: every mode moved to the new pages; ${movedModes.length} redirects, moved-notice list, its links and 390px layout passed`);
}finally{
  if(closeBrowser&&socket?.readyState===WebSocket.OPEN){await Promise.race([closeBrowser(),new Promise(resolve=>setTimeout(resolve,1500))]).catch(()=>{});socket.close();}
  if(browser.exitCode===null)browser.kill('SIGKILL');
  await new Promise(resolve=>setTimeout(resolve,100));fs.rmSync(temporary,{recursive:true,force:true});
}
