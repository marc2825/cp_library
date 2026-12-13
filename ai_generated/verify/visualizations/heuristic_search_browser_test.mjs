// 追加パッケージ不要。Chromium と Node.js 22 以降で、探索・ヒューリスティックの図解（新しい共通 UI、22 件）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/heuristic_search_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
const moved=createRequire(import.meta.url)("./moved_modes.js");
const pageUrl=pathToFileURL(path.join(root,"visualizations/heuristic_search/index.html")).href;
// 最初の例の結果は、同じモデルを Node.js で動かした値と比べる（モデルと C++ の一致は heuristic_search_model_test.js で確かめる）
const require=createRequire(import.meta.url),V="../../visualizations/";
globalThis.NTModular=require(V+"number_theory_basic/modular_model.js");
for(const [name,file] of [["HSBasics","basics_model"],["HSAnnealing","annealing_model"],["HSBeam","beam_model"]])globalThis[name]=require(V+"heuristic_search/"+file+".js");
let nodePage;globalThis.Viewer={start:p=>{nodePage=p;}};globalThis.Figures={};globalThis.location={hash:""};globalThis.history={replaceState(){}};
require(V+"heuristic_search/app.js");delete globalThis.Viewer;delete globalThis.location;delete globalThis.history;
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
  await load("simulated_annealing");
  const modes=await evaluate("Viewer.modes");
  assert.equal(modes.length,22);
  assert.deepEqual(modes.map(m=>m.id),nodePage.modes.map(m=>m.id));
  // search_parsing_extensions の 8 件・final_a の 4 件・b_21_25 の 5 件を移した。このページの古い #annealing・#beam・#local は新しい名前へ
  const redirects=Object.entries(moved.MOVED.heuristic_search).flatMap(([page,list])=>list.map(mode=>[page,mode,moved.renamed(page,mode),"heuristic_search"]));
  assert.equal(redirects.length,17);
  redirects.push(["heuristic_search","annealing","simulated_annealing","heuristic_search"],["heuristic_search","beam","beam_search","heuristic_search"],["heuristic_search","local","local_search","heuristic_search"]);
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
    if(["simulated_annealing","tsp_neighborhood","distribution_sampling","beam_search","chokudai_search","parameter_tuning"].includes(mode.id)){await click('[data-example="0"]');await key("End");await key("ArrowLeft");await shot(mode.id);}
  }

  // ---- 入力を変える（値は heuristic_search_model_test.js で C++ と比べたモデルの値）------------------------------
  for(const [mode,edits,want] of [
    ["random", {"calls": "integer 1 6\nreal"}, {"results": "2, 3886858653415212 / 2^53 = 0.43152799704850997", "draws": 2}],
    ["timer", {"ops": "advance 1\nadvance 0.5"}, {"elapsed": "1.5", "remaining": "0.4", "expired": "false", "progress": "0.789473684"}],
    ["distribution_sampling", {"weights": "1 0 3"}, {"thresholds": "3, 0, 4", "aliases": "2, 2, 2", "samples": "2, 2, 2, 2, 2, 2"}],
    ["index_set", {"universe": "5"}, {"results": "1, 1, 1, 1, 2, 1, 1", "values": "2, 1"}],
    ["local_search", {"mode": "first"}, {"best_state": 3, "best_score": 0, "current_state": 3, "current_score": 0, "iterations": 6, "evaluations": 8, "accepted": 5, "termination": "local_optimum"}],
    ["simulated_annealing", {"seed": "7"}, {"best_state": 0, "best_score": 0, "current_state": 0, "current_score": 0, "iterations": 12, "evaluations": 13, "accepted": 8, "termination": "iteration_limit"}],
    ["tabu_search", {"tenure": "0"}, {"best_state": 0, "best_score": 0, "current_state": 1, "current_score": 1, "iterations": 3, "evaluations": 4, "accepted": 3, "termination": "iteration_limit"}],
    ["tsp_neighborhood", {"ops": "2opt 1 3"}, {"cost": "20", "tour": "0 2 1 3"}],
    ["temperature_control", {"method": "controller"}, {"temperature": "10"}],
    ["parameter_tuning", {"seeds": "2"}, {"best_index": 3, "best_config": "5 → 1", "best_mean": "2"}],
    ["beam_search", {"width": "1"}, {"best_state": 5, "best_score": 0, "frontier": "5（0）", "depth": 4, "evaluations": 9, "termination": "depth_limit"}],
    ["delta_beam_search", {"width": "1"}, {"best_state": 5, "best_score": 0, "moves": "+2, +2, +2, -1", "depth": 4, "evaluations": 9, "stored_nodes": 5, "termination": "depth_limit"}],
    ["chokudai_search", {"depth": "2"}, {"best_state": 4, "best_score": 1, "deepest": 2, "expansions": 3, "evaluations": 7, "queued": 0, "termination": "exhausted", "reached_target": "true"}],
    ["multi_armed_bandit", {"policy": "epsilon"}, {"arms": "0, 1", "pulls": "1, 1", "means": "1, 0"}]
  ]){
    await load(mode);
    for(const [field,value] of Object.entries(edits))await set(`#field-${field}`,value);
    await click("#apply-fields");
    assert.equal(await errorsShown(),"",`${mode} ${JSON.stringify(edits)}`);
    assert.deepEqual((await current()).result,want,`${mode} ${JSON.stringify(edits)}`);
    await walk(`${mode} edited`);
  }

  // ---- 入力の誤り：C++ の例外の種類や入力の範囲を出し、図は変えない -----------------------------------------------------
  for(const [mode,edits,message] of [["random",{calls:"raw\nuniform 0"},"invalid_argument"],["index_set",{universe:"-1"},"invalid_argument"],
    ["zobrist_hash",{values:"0"},"invalid_argument"],["timer",{limit:"-1"},"invalid_argument"],["multi_start_sa",{starts:"0"},"invalid_argument"],
    ["parallel_search",{workers:"0"},"invalid_argument"],["fast_annealing_acceptance",{bits:"0"},"invalid_argument"],["beam_search",{width:"0"},"invalid_argument"],
    ["simulated_annealing",{iterations:"61"},"0〜60"],["undo_manager",{array:"1 x"},"位置 1"],["neighborhood_manager",{method:"managed"},"同じにしてください"]]){
    await load(mode);
    const was=(await current()).result;
    for(const [field,value] of Object.entries(edits))await set(`#field-${field}`,value);
    await click("#apply-fields");
    await check(`document.getElementById('fields-error').textContent.includes(${JSON.stringify(message)})`);
    assert.deepEqual((await current()).result,was);
  }

  // ---- 名前で開く -----------------------------------------------------------------------------
  await load("simulated_annealing");
  await key("k",{ctrl:true});
  for(const [word,mode] of [["splitmix64","random"],["alias","distribution_sampling"],["置換表","zobrist_hash"],["2-opt","tsp_neighborhood"],["タブー","tabu_search"],
    ["metropolis","simulated_annealing"],["ucb1","multi_armed_bandit"],["グリッド","parameter_tuning"],["anytime","chokudai_search"]]){
    await set("#search-input",word);
    await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
    await check(`[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#${mode}')`);
  }
  await evaluate("document.getElementById('search-dialog').close()");
  // このページの古いモード名（app.js の OLD）は、同じページの新しい名前に読み替える。旧ページは削除したので、このページの分だけ確かめる
  const ownOld=redirects.filter(([page])=>page==="heuristic_search");
  assert.ok(ownOld.length>0);
  for(const [page,mode,renamed,target] of ownOld){
    await command("Page.navigate",{url:pathToFileURL(path.join(root,`visualizations/${page}/index.html`)).href+`?case=${mode}#${mode}`});
    await waitFor(`location.pathname.endsWith('/${target}/index.html') && !!window.Viewer && Viewer.current.mode===${JSON.stringify(renamed)}`);
  }

  assert.deepEqual(errors,[]);
  console.log(`heuristic search browser: ${modes.length} modes with every example and step, edited inputs, error messages, search, ${ownOld.length} old mode names and 390px layout passed`);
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
