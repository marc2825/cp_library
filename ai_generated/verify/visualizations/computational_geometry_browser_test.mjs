// 追加パッケージ不要。Chromium と Node.js 22 以降で、計算幾何の図解（新しい共通 UI、41 件）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/computational_geometry_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
const moved=createRequire(import.meta.url)("../../visualizations/assets/moved.js");
const pageUrl=pathToFileURL(path.join(root,"visualizations/computational_geometry/index.html")).href;
// 最初の例の結果は、同じモデルを Node.js で動かした値と比べる（モデルと C++ の一致は computational_geometry_variants_model_test.js で確かめる）
const require=createRequire(import.meta.url),V="../../visualizations/";
globalThis.NTModular=require(V+"number_theory_basic/modular_model.js");globalThis.OfflineQueryVariants=require(V+"offline_query/variants_model.js");
for(const [name,file] of [["CGKernel","kernel"],["GeometryModel","model"],["CGCore","core_model"],["CGCircles","circle_model"],["CGHulls","hull_model"],["CGRegions","region_model"],["CGStructures","structure_model"],["CGMisc","misc_model"]])globalThis[name]=require(V+"computational_geometry/"+file+".js");
let nodePage;globalThis.Viewer={start:p=>{nodePage=p;}};globalThis.Figures={};require(V+"computational_geometry/app.js");delete globalThis.Viewer;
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
  await load("hull");
  const modes=await evaluate("Viewer.modes");
  assert.equal(modes.length,41);
  assert.deepEqual(modes.map(m=>m.id),nodePage.modes.map(m=>m.id));
  // geometry_extensions の 22 件・b_21_25 の 7 件を移した。b_21_25#manhattan_mst は graph_basic へ
  const redirects=Object.entries(moved.MOVED.computational_geometry).flatMap(([page,list])=>list.map(mode=>[page,mode,moved.renamed(page,mode),"computational_geometry"]));
  assert.equal(redirects.length,29);
  redirects.push(["b_21_25","manhattan_mst","manhattan_mst","graph_basic"]);
  for(const mode of modes){
    await load(mode.id);
    state=await current();
    assert.equal(state.mode,mode.id);
    assert.equal(await text("#mode-name"),mode.title);
    assert.equal(await errorsShown(),"",`${mode.id}: error on first example`);
    const local=nodePage.modes.find(m=>m.id===mode.id);
    assert.deepEqual(state.result,JSON.parse(JSON.stringify(local.run(JSON.parse(JSON.stringify(local.examples[0].input))).result)),`${mode.id} result`);
    assert.equal(await evaluate("!!document.querySelector('#figure .geo svg')"),true,`${mode.id}: plane: ${await evaluate("document.getElementById('figure').innerHTML.slice(0,400)")}`);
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
    if(["hull","minimum_enclosing_circle","delaunay","voronoi","geometry3d","planar_embedding"].includes(mode.id)){await click('[data-example="0"]');await key("End");await key("ArrowLeft");await shot(mode.id);}
  }

  // ---- 入力を変える（値は作業中に C++ の出力と比べた）-----------------------------------------------------------
  for(const [mode,edits,want] of [
    ["hull",{"points":"0 0\n5 0\n5 5\n0 5\n2 2\n5 2","keep":"yes"},{"hull":"(0, 0) (5, 0) (5, 2) (5, 5) (0, 5)","size":5}],
    ["cut",{"arithmetic":"floating","line":"0 0.5 2 1.5"},{"polygon":"(2, 1.5) (2, 2) (0, 2) (0, 0.5)","area":"2"}],
    ["minimum_enclosing_circle",{"points":"0 0\n4 0\n2 1"},{"center":"(2, 0)","radius":"2","order":"0 2 1"}],
    ["circle_tangents",{"kind":"point","point":"0 3"},{"infinite":"false","lines":"2","tangents":"(0.942809, -0.3333333)·x = -1、(0.942809, 0.3333333)·x = 1"}],
    ["pick",{"polygon":"0 0\n4 0\n0 4"},{"interior":"3","boundary":"12"}],
    ["rectangle_area",{"rectangles":"0 0 2 2\n1 1 3 3"},{"area":"7","perimeter":"12"}],
    ["delaunay",{"points":"0 0\n2 0\n1 2\n1 1"},{"vertices":"4","triangles":"3","edges":"6"}],
    ["dynamic_convex_hull",{"block_size":"1","ops":"insert 0 0\ninsert 3 0\ninsert 0 3\ncontains 1 1\nerase 3 0\nhull"},{"outputs":"- - - 2 1 2:0,0;0,3","size":"2","hull":"(0, 0) (0, 3)"}],
    ["geometry3d",{"points":"0 0 0\n2 0 0\n0 2 0\n0 0 2"},{"dimension":"3","faces":"4","volume":"4/3","boundary":"なし"}],
    ["robust_predicates",{"arithmetic":"floating","a":"0.5 0.5","b":"1.5 0.5","c":"0.5 1.5","d":"1.5 1.5"},{"orientation":"1","incircle":"0"}]
  ]){
    await load(mode);
    for(const [field,value] of Object.entries(edits))await set(`#field-${field}`,value);
    await click("#apply-fields");
    assert.equal(await errorsShown(),"",`${mode} ${JSON.stringify(edits)}`);
    assert.deepEqual((await current()).result,want,`${mode} ${JSON.stringify(edits)}`);
    await walk(`${mode} edited`);
  }

  // ---- 入力の誤り：C++ の例外の種類や入力の範囲を出し、図は変えない -----------------------------------------------------
  for(const [mode,edits,message] of [["vectors",{arithmetic:"floating",epsilon:"-1"},"invalid_argument"],["lines",{line:"1 1 1 1"},"invalid_argument"],
    ["circle_intersection",{a:"0 0 -2"},"invalid_argument"],["half_plane_intersection",{lower:"2 2",upper:"1 1"},"invalid_argument"],
    ["dynamic_convex_hull",{block_size:"0"},"invalid_argument"],["rational_lattice",{max_columns:"0"},"length_error"],
    ["planar_embedding",{edges:"0 2\n1 3"},"invalid_argument"],["rectangle_area",{rectangles:"2 0 1 1"},"invalid_argument"],
    ["farthest_pair",{points:"0.5 1"},"整数"],["minimum_enclosing_circle",{seed:"x"},"seed"]]){
    await load(mode);
    const was=(await current()).result;
    for(const [field,value] of Object.entries(edits))await set(`#field-${field}`,value);
    await click("#apply-fields");
    await check(`document.getElementById('fields-error').textContent.includes(${JSON.stringify(message)})`);
    assert.deepEqual((await current()).result,was);
  }

  // ---- 名前で開く・旧 URL の転送 -----------------------------------------------------------------------------
  await load("hull");
  await key("k",{ctrl:true});
  for(const [word,mode] of [["ボロノイ","voronoi"],["welzl","minimum_enclosing_circle"],["ミンコフスキー","minkowski_sum"],["回転キャリパー","calipers"],["kd 木","triangle_point_count"]]){
    await set("#search-input",word);
    await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
    await check(`[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#${mode}')`);
  }
  await evaluate("document.getElementById('search-dialog').close()");
  for(const [page,mode,renamed,target] of redirects){
    await command("Page.navigate",{url:pathToFileURL(path.join(root,`visualizations/${page}/index.html`)).href+`?case=${mode}#${mode}`});
    await waitFor(`location.pathname.endsWith('/${target}/index.html') && !!window.Viewer && Viewer.current.mode===${JSON.stringify(renamed)}`);
  }

  assert.deepEqual(errors,[]);
  console.log(`computational geometry browser: ${modes.length} modes with every example and step, edited inputs, error messages, search, ${redirects.length} redirects and 390px layout passed`);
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
