// 追加パッケージ不要。Chromium と Node.js 22 以降で、数値解析の図解（新しい共通 UI、11 件）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/numerical_analysis_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
import assert from "node:assert/strict";
import {spawn} from "node:child_process";
import fs from "node:fs";
import {createRequire} from "node:module";
import os from "node:os";
import path from "node:path";
import {fileURLToPath,pathToFileURL} from "node:url";

const browserIndex=process.argv.indexOf("--browser");
if (browserIndex<0 || !process.argv[browserIndex+1]) throw new Error("--browser /path/to/chromium is required");
const root=path.resolve(path.dirname(fileURLToPath(import.meta.url)),"../..");
const pageUrl=pathToFileURL(path.join(root,"visualizations/numerical_analysis/index.html")).href;
// 最初の例の結果は、同じモデルを Node.js で動かした値と比べる（モデルと C++ の一致は numerical_analysis_model_test.js で確かめる）
const require=createRequire(import.meta.url),V="../../visualizations/";
globalThis.NTModular=require(V+"number_theory_basic/modular_model.js");
globalThis.LongDouble=require(V+"numerical_analysis/long_double.js");
globalThis.NACommon=require(V+"numerical_analysis/common_model.js");
for(const [name,file] of [["NARoots","roots_model"],["NAIntegration","integration_model"],["NAArithmetic","arithmetic_model"]])globalThis[name]=require(V+"numerical_analysis/"+file+".js");
let nodePage;globalThis.Viewer={start:p=>{nodePage=p;}};globalThis.Figures={};globalThis.location={hash:""};globalThis.history={replaceState(){}};
require(V+"numerical_analysis/app.js");delete globalThis.Viewer;delete globalThis.location;delete globalThis.history;
const temporary=fs.mkdtempSync(path.join(os.tmpdir(),"cp-visualization-"));
const browser=spawn(process.argv[browserIndex+1],["--headless","--no-sandbox","--disable-gpu","--disable-dev-shm-usage","--no-first-run","--disable-breakpad","--remote-debugging-port=0",`--user-data-dir=${temporary}`,"about:blank"],{stdio:["ignore","ignore","pipe"]});
let socket, closeBrowser;
async function bounded(promise, milliseconds) {
  let timeout;
  try { return await Promise.race([promise, new Promise(resolve=>{timeout=setTimeout(resolve,milliseconds);})]); }
  finally { clearTimeout(timeout); }
}
try {
  const endpoint=await new Promise((resolve,reject)=>{
    let error="";
    const timeout=setTimeout(()=>reject(new Error(`Chromium startup timeout: ${error}`)),10000);
    browser.on("error",reject);
    browser.on("exit",code=>{clearTimeout(timeout);reject(new Error(`Chromium exited ${code}: ${error}`));});
    browser.stderr.on("data",data=>{error+=data;const match=error.match(/DevTools listening on (ws:\/\/\S+)/);if(match){clearTimeout(timeout);resolve(match[1]);}});
  });
  socket=new WebSocket(endpoint);
  await new Promise((resolve,reject)=>{socket.addEventListener("open",resolve,{once:true});socket.addEventListener("error",reject,{once:true});});
  let id=0;
  const pending=new Map(),errors=[];
  socket.addEventListener("message",event=>{
    const message=JSON.parse(event.data);
    if(message.method==="Runtime.exceptionThrown") errors.push(message.params.exceptionDetails.exception?.description||message.params.exceptionDetails.text);
    if(message.id){const request=pending.get(message.id);pending.delete(message.id);message.error?request.reject(new Error(JSON.stringify(message.error))):request.resolve(message.result);}
  });
  const send=(method,params={},sessionId)=>new Promise((resolve,reject)=>{const next=++id;pending.set(next,{resolve,reject});socket.send(JSON.stringify({id:next,method,params,...(sessionId?{sessionId}:{})}));});
  closeBrowser=()=>send("Browser.close");
  const {targetId}=await send("Target.createTarget",{url:"about:blank"});
  const {sessionId}=await send("Target.attachToTarget",{targetId,flatten:true});
  const command=(method,params={})=>send(method,params,sessionId);
  await command("Page.enable");await command("Runtime.enable");
  const evaluate=async expression=>{
    const result=await command("Runtime.evaluate",{expression,returnByValue:true,awaitPromise:true});
    if(result.exceptionDetails) throw new Error(JSON.stringify(result.exceptionDetails));
    return result.result.value;
  };
  const check=async expression=>assert.equal(await evaluate(expression),true,expression);
  const click=async selector=>evaluate(`document.querySelector(${JSON.stringify(selector)}).click()`);
  const set=async(selector,value)=>evaluate(`(el=>{el.value=${JSON.stringify(String(value))};el.dispatchEvent(new Event("change"));})(document.querySelector(${JSON.stringify(selector)}))`);
  const text=async selector=>evaluate(`document.querySelector(${JSON.stringify(selector)})?.textContent ?? null`);
  const current=()=>evaluate("Viewer.current");
  const key=async(keyName,options={})=>evaluate(`document.body.dispatchEvent(new KeyboardEvent("keydown",{key:${JSON.stringify(keyName)},bubbles:true,cancelable:true,shiftKey:${!!options.shift},ctrlKey:${!!options.ctrl}}))`);
  const waitFor=async expression=>{for(let i=0;i<200;++i){if(await evaluate(expression))return;await new Promise(resolve=>setTimeout(resolve,50));}throw new Error(`timeout: ${expression}`);};
  const desktop=()=>command("Emulation.setDeviceMetricsOverride",{width:1280,height:1000,deviceScaleFactor:1,mobile:false});
  const mobile=()=>command("Emulation.setDeviceMetricsOverride",{width:390,height:844,deviceScaleFactor:1,mobile:true});
  const screenshotIndex=process.argv.indexOf("--screenshot");
  const shot=async suffix=>{if(screenshotIndex<0)return;const image=await command("Page.captureScreenshot",{format:"png"});fs.writeFileSync(process.argv[screenshotIndex+1].replace(/\.png$/,`${suffix?`-${suffix}`:""}.png`),Buffer.from(image.data,"base64"));};
  let revision=0;
  const load=async(hash,{url=pageUrl}={})=>{
    await command("Page.navigate",{url:`${url}?case=${++revision}#${hash}`});
    await waitFor("document.readyState==='complete' && !!window.Viewer && Viewer.current.steps>0 && document.getElementById('figure').childElementCount>0");
  };
  const errorsShown=async()=>evaluate("['fields-error','ops-error','add-error'].map(id=>document.getElementById(id).textContent).join('')");
  const checkLinks=async()=>{
    for(const href of await evaluate("[...document.querySelectorAll('a[href]')].map(a=>a.href).filter(h=>h.startsWith('file:'))")){
      const file=fileURLToPath(href.split("#")[0].split("?")[0]);
      assert.ok(fs.existsSync(file),`broken link: ${href}`);
    }
  };

  // 390px で右にはみ出した要素（失敗したときの手がかり）
  const overflow="JSON.stringify([document.documentElement.scrollWidth,document.body.getBoundingClientRect().right,[...document.querySelectorAll('body *')].filter(e=>e.getBoundingClientRect().right>390.5||e.scrollWidth>e.clientWidth+1&&getComputedStyle(e).overflowX==='visible').map(e=>{let d=0;for(let x=e;x;x=x.parentElement)d++;return [d,e.tagName+'.'+(typeof e.className==='string'?e.className:e.className.baseVal)+'#'+e.id,Math.round(e.getBoundingClientRect().right),e.scrollWidth];}).sort((a,b)=>a[0]-b[0]).slice(0,8)])";
  let state;
  // ---- すべての図解：最初の例・結果・すべての手順・リンク・例の切り替え・390px -------------------------
  const walkExpression=`(()=>{for(let i=0;i<Viewer.current.steps;i++){const figure=document.getElementById('figure');if(figure.textContent.includes('図を描けませんでした')||!figure.childElementCount)return i+': '+figure.textContent.slice(0,300);document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));}return '';})()`;
  const walk=async label=>{await key("Home");assert.equal(await evaluate(walkExpression),"",`${label}: figure`);};
  await desktop();
  await load("quadratic");
  const modes=await evaluate("Viewer.modes");
  assert.equal(modes.length,11);
  assert.deepEqual(modes.map(m=>m.id),nodePage.modes.map(m=>m.id));
  for(const mode of modes){
    await load(mode.id);
    state=await current();
    assert.equal(state.mode,mode.id);
    assert.equal(await text("#mode-name"),mode.title);
    assert.equal(await errorsShown(),"",`${mode.id}: error on first example`);
    const local=nodePage.modes.find(m=>m.id===mode.id);
    assert.deepEqual(state.result,JSON.parse(JSON.stringify(local.run(JSON.parse(JSON.stringify(local.examples[0].input))).result)),`${mode.id} result`);
    await walk(mode.id);
    await key("End");
    await check("Viewer.current.position===Viewer.current.steps-1 && document.getElementById('next').disabled");
    await check("!document.getElementById('results-section').hidden");
    await checkLinks();
    for(let i=1;i<mode.examples;++i){
      await click(`[data-example="${i}"]`);
      const shown=await errorsShown();
      if(shown){assert.match(shown,/C\+\+ は \w+ を投げます/,`${mode.id}: example ${i}`);continue;}
      await check(`Viewer.current.steps>0 && document.querySelector('[data-example="${i}"]').getAttribute('aria-pressed')==='true'`);
      await walk(`${mode.id} example ${i}`);
    }
    await mobile();
    for(let i=0;i<mode.examples;++i){
      await click(`[data-example="${i}"]`);
      for(const where of ["End","Home"]){
        await key(where);
        assert.equal(await evaluate("window.innerWidth===390 && document.documentElement.scrollWidth<=391"),true,`${mode.id} example ${i} ${where}: 390px ${await evaluate(overflow)}`);
      }
    }
    await desktop();
    if(["quadratic","brent","newton","polynomial_roots","simpson","adaptive_simpson","summation","tridiagonal"].includes(mode.id)){await click('[data-example="0"]');await key("End");await key("ArrowLeft");await shot(mode.id);}
  }

  // ---- 入力を変える（値は numerical_analysis_model_test.js で C++ と比べたモデルの値）------------------------------
  const edited=[
    ["quadratic",{b:"-4",c:"1"}],["bisection",{upper:"3",max_iterations:"20"}],["brent",{p:"-3 0 1"}],["newton",{start:"-1"}],
    ["polynomial_roots",{coefficients:"-6 11 -6 1"}],["simpson",{subdivisions:"2"}],["adaptive_simpson",{absolute:"1e-6",relative:"1e-6"}],
    ["summation",{values:"0.1 0.2 0.3"}],["log_sum_exp",{values:"1 2 3"}],["tolerance",{b:"1.01"}],["tridiagonal",{rhs:"1 1 1"}],
  ];
  for(const [mode,edits] of edited){
    await load(mode);
    for(const [field,value] of Object.entries(edits))await set(`#field-${field}`,value);
    await click("#apply-fields");
    assert.equal(await errorsShown(),"",`${mode} ${JSON.stringify(edits)}`);
    const local=nodePage.modes.find(m=>m.id===mode);
    assert.deepEqual((await current()).result,JSON.parse(JSON.stringify(local.run({...JSON.parse(JSON.stringify(local.examples[0].input)),...edits}).result)),`${mode} ${JSON.stringify(edits)}`);
    await walk(`${mode} edited`);
  }

  // ---- 入力の誤り：C++ の例外の種類や入力の範囲を出し、図は変えない -----------------------------------------------------
  const wrong=[["quadratic",{a:"nan"},"invalid_argument"],["bisection",{lower:"3"},"invalid_argument"],["newton",{value_tolerance:"-1"},"invalid_argument"],
    ["polynomial_roots",{max_degree:"1"},"length_error"],["simpson",{subdivisions:"0"},"invalid_argument"],["adaptive_simpson",{relative:"-1"},"invalid_argument"],
    ["summation",{values:"1e4932 1e4932"},"overflow_error"],["log_sum_exp",{values:"nan"},"invalid_argument"],["tolerance",{absolute:"inf"},"invalid_argument"],
    ["tridiagonal",{rhs:"1"},"invalid_argument"],["brent",{p:"1 x"},"数として読めません"],["simpson",{subdivisions:"130"},"128 まで"]];
  for(const [mode,edits,message] of wrong){
    await load(mode);
    const was=(await current()).result;
    for(const [field,value] of Object.entries(edits))await set(`#field-${field}`,value);
    await click("#apply-fields");
    await check(`document.getElementById('fields-error').textContent.includes(${JSON.stringify(message)})`);
    assert.deepEqual((await current()).result,was);
  }

  // ---- 名前で開く ----------------------------------------------------------------------------------------
  await load("quadratic");
  await key("k",{ctrl:true});
  const words=[["判別式","quadratic"],["二分法","bisection"],["逆二次補間","brent"],["ニュートン","newton"],["sturm","polynomial_roots"],["シンプソン","simpson"],
    ["適応","adaptive_simpson"],["kahan","summation"],["logsumexp","log_sum_exp"],["almost_equal","tolerance"],["三重対角","tridiagonal"]];
  for(const [word,mode] of words){
    await set("#search-input",word);
    await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
    await check(`[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#${mode}')`);
  }
  await evaluate("document.getElementById('search-dialog').close()");

  assert.deepEqual(errors,[]);
  console.log(`numerical analysis browser: ${modes.length} modes with every example and step, ${edited.length} edited inputs, ${wrong.length} error messages, ${words.length} search words and 390px layout passed`);
} finally {
  const exited=new Promise(resolve=>browser.once("exit",resolve));
  const running=()=>browser.pid && browser.exitCode===null && browser.signalCode===null;
  if(running() && closeBrowser && socket?.readyState===WebSocket.OPEN) {
    await bounded(closeBrowser().catch(()=>{}),3000);
    if(running()) await bounded(exited,3000);
  }
  if(running()){browser.kill("SIGTERM");await bounded(exited,2000);}
  if(running()){browser.kill("SIGKILL");await exited;}
  if(socket)socket.close();
  await fs.promises.rm(temporary,{recursive:true,force:true,maxRetries:10,retryDelay:100});
}
