// 追加パッケージ不要。Chromium と Node.js 22 以降で、Union-Find の図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/union_find_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
// 旧ページの C++ で確かめた期待値。新しいページの最初の例は旧ページの見本と同じ入力。
const expected={};
for (const page of ["data_structure_extensions","data_structure_advanced"]) {
  const values=JSON.parse(fs.readFileSync(path.join(root,`verify/${page}/visualization_expected.json`),"utf8"));
  for (const mode of moved.MOVED.union_find[page]||[]) if (mode in values) expected[mode]=values[mode];
}
const pageUrl=pathToFileURL(path.join(root,"visualizations/union_find/index.html")).href;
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

  // ---- すべての図解：最初の例・答え・最後の手順・リンク・例の切り替え・390px -------------------------
  await desktop();
  await load("ordinary");
  const modes=await evaluate("Viewer.modes");
  // advanced#connectivity は b_1_6 から移した offline_dynamic_connectivity と同じ図解なので、移した先のモードは重ならない名前で数える
  const movedIds=new Set(Object.entries(moved.MOVED.union_find).flatMap(([page,list])=>list.map(mode=>moved.renamed(page,mode))));
  const movedCount=movedIds.size;
  assert.equal(modes.length,2+movedCount);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const mode of movedIds) assert.ok(ids.has(mode),`moved mode missing: ${mode}`);
  const core={
    ordinary:{0:true,1:true,2:true,3:true,4:true,5:true,6:true,7:0},
    potential:{0:"Merged",1:"Merged",2:"Merged",3:"Merged",4:5,5:"AlreadyConsistent",6:"Contradiction",7:"nullopt（別の成分）"},
  };
  // 派生の最初の例の答え（計算は union_find_variants_model_test.js が素朴な実装と比べる。ここは画面へのつなぎを確かめる）
  const variants={
    rollback:{0:true,1:1,2:true,3:true},
    rollback_disjoint_set_union_with_data:{0:"保存点 0",1:true,2:"戻した"},
    partially_persistent_disjoint_set_union:{0:true,1:true,2:true,3:false,4:true,5:2,6:3},
    persistent_disjoint_set_union:{0:1,1:2,2:true,3:false,4:3,5:false,6:2},
    aggregate_disjoint_set_union:{0:true,2:true,3:10,4:true,5:false,6:3},
    additive_disjoint_set_union:{1:true,4:true,5:true,6:6,7:16},
    bipartite_disjoint_set_union:{0:true,1:true,2:false,3:true,4:false,5:true},
    interval_disjoint_set_union:{0:3,1:3,2:0,3:true,4:1},
    merge_tree:{0:4,1:5,2:6,3:6},
    dynamic_disjoint_set_union:{0:true,1:true,2:false,3:true,4:true,5:4,6:false},
    group_potentialized_disjoint_set_union:{0:"Merged",1:"Merged",2:"120"},
    fully_dynamic_connectivity:{0:0,1:1,2:2,3:true,4:true,5:3,6:true,7:false,8:3},
    parallel_disjoint_set_union:{2:true,3:true},
    incremental_bridge_connectivity:{2:2,4:0,8:1,9:true,10:true},
    offline_dynamic_connectivity:{1:false,3:true,4:true,5:false},
  };
  assert.equal(Object.keys(variants).length,movedCount);
  for(const mode of modes){
    await load(mode.id);
    const state=await current();
    assert.equal(state.mode,mode.id);
    assert.equal(await text("#mode-name"),mode.title);
    assert.equal(await errorsShown(),"",`${mode.id}: error on first example`);
    if(core[mode.id]) assert.deepEqual(state.answers,core[mode.id],`${mode.id} answers`);
    if(variants[mode.id]) assert.deepEqual(state.answers,variants[mode.id],`${mode.id} answers`);
    if(mode.id in expected) assert.deepEqual(state.result,expected[mode.id],`${mode.id} result`);
    await check("document.getElementById('prev').disabled");
    // すべての手順で図を描ける（描画の例外は「図を描けませんでした」になる）
    await check(`(()=>{for(let i=0;i<Viewer.current.steps;i++){if(document.getElementById('figure').textContent.includes('図を描けませんでした')||!document.getElementById('figure').childElementCount)return false;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));}return true;})()`);
    await key("Home");
    await key("End");
    await check("Viewer.current.position===Viewer.current.steps-1 && document.getElementById('next').disabled");
    await check("document.getElementById('step-title').textContent.length>0");
    if(state.result!==undefined && state.result!==null || Object.keys(state.answers).length) await check("!document.getElementById('results-section').hidden");
    await checkLinks();
    for(let i=1;i<mode.examples;++i){
      await click(`[data-example="${i}"]`);
      assert.equal(await errorsShown(),"",`${mode.id}: example ${i}`);
      await check(`Viewer.current.steps>0 && document.querySelector('[data-example="${i}"]').getAttribute('aria-pressed')==='true'`);
      await check("document.getElementById('figure').childElementCount>0");
      await key("End");
    }
    await mobile();
    await check("window.innerWidth===390 && document.documentElement.scrollWidth<=391");
    await desktop();
  }

  // ---- 通常版：親ポインタの森・経路圧縮・戻り値 --------------------------------------------------------
  await load("ordinary");
  await check("document.querySelectorAll('#figure .graph .node').length===8 && document.querySelectorAll('#figure .graph .node.root').length===8");
  await check("Viewer.current.result.component_count===1");
  // leader(7) の経路圧縮：7 と 6 の親が 0 になる
  await click("#op-list li:nth-child(8) .op-jump");
  await check("document.getElementById('step-title').textContent.startsWith('頂点 7 の親をたどる')");
  await check("document.querySelector('#figure .graph .edge.now')!==null");
  await key("End");
  await check("document.querySelectorAll('#figure .graph .node.root').length===1");
  await check("[...document.querySelectorAll('#vertex-values tbody tr')].map(tr=>tr.children[1].textContent).join(',')==='根,0,0,2,0,4,0,0'");
  // 操作を足す：同じ成分の merge は false、成分数は変わらない
  await set("#op-kind","merge");await set("#op-arg-0",3);await set("#op-arg-1",5);
  await click("#op-add");
  let state=await current();
  assert.equal(state.answers[8],false);
  assert.equal(state.result.component_count,1);
  // 頂点の範囲外は知らせて、前の操作列を残す
  await set("#op-kind","size");await set("#op-arg-0",8);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('0〜7') && Viewer.current.input.ops.length===9");
  await set("#field-n","13");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('2〜12') && Viewer.current.input.n===8");
  // 変わった値は C++ のメンバー名（par・siz）で出す
  await load("ordinary");
  for(let i=0;i<4;++i) await key("ArrowRight");
  await check("document.getElementById('step-title').textContent==='併合が完了しました'");
  await check("[...document.querySelectorAll('#changes th')].some(th=>th.textContent==='par[1]')");
  await check("[...document.querySelectorAll('#changes th')].some(th=>th.textContent==='siz[0]')");
  await shot("");

  // ---- 重み付き版：差分・向きの反転・矛盾 --------------------------------------------------------------
  await load("potential");
  await check("[...document.querySelectorAll('#figure .graph .edge-label')].length===0");
  await key("End");
  await check("[...document.querySelectorAll('#figure .graph .edge-label')].length===4");
  await check("[...document.querySelectorAll('#answers tbody tr')].map(tr=>tr.children[1].textContent).join('|')==='Merged|Merged|Merged|Merged|5|AlreadyConsistent|Contradiction|nullopt（別の成分）'");
  await check("document.querySelector('#answers thead th').textContent==='操作'");
  await click('[data-example="1"]');
  state=await current();
  assert.deepEqual(state.answers,{0:"Merged",1:"Merged",2:1});
  await load(`potential&input=${encodeURIComponent(JSON.stringify({n:3,ops:[["merge",0,1,4],["merge",1,2,-1],["diff",2,0],["potential",2]]}))}`);
  state=await current();
  assert.deepEqual(state.answers,{0:"Merged",1:"Merged",2:-3,3:3});
  // w の範囲外は知らせる
  await load("potential");
  await set("#op-kind","merge");await set("#op-arg-0",0);await set("#op-arg-1",5);await set("#op-arg-2",20000);
  await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('−10000〜10000') && Viewer.current.input.ops.length===8");

  // ---- 派生：図の種類と、それぞれの見どころ ------------------------------------------------------------
  // メニューは基本 → 値・制約 → 巻き戻し・永続 → 併合のしかた → 動的な連結性 の順
  assert.deepEqual(modes.slice(0,3).map(m=>m.id),["ordinary","potential","aggregate_disjoint_set_union"]);
  assert.equal(modes[modes.length-1].id,"fully_dynamic_connectivity");
  // 部分永続：過去の時刻の問い合わせでは、その時刻より後に付いた親を点線で描く
  await load("partially_persistent_disjoint_set_union");
  await click("#op-list li:nth-child(4) .op-jump");
  await check("document.getElementById('step-title').textContent.startsWith('same(1, 0, 3)') && document.querySelectorAll('#figure .graph .edge.dashed').length===2");
  // 完全動的：向きのない線で描き、消した辺は描かない。辺の一覧は表で、いま調べた辺の行を強調する
  await load("fully_dynamic_connectivity");
  await check("document.querySelectorAll('#figure .graph path.edge').length===0");
  await key("End");
  await check("document.querySelectorAll('#figure .graph path.edge').length===1 && !document.querySelector('#figure .graph path.edge').hasAttribute('marker-end')");
  await click("#op-list li:nth-child(4) .op-jump");
  for(let i=0;i<4 && !(await evaluate("document.getElementById('step-title').textContent.startsWith('代わりの辺')"));++i) await key("ArrowRight");
  await check("document.getElementById('step-title').textContent.startsWith('代わりの辺 #2') && document.querySelector('#figure table.data tr.now')!==null");
  // 区間・Parallel・オフライン：列・格子・時間軸のセグメント木
  await load("interval_disjoint_set_union");
  await check("document.querySelector('#figure .strip')!==null");
  await load("parallel_disjoint_set_union");
  await check("document.querySelector('#figure .grid2d')!==null && document.querySelectorAll('#figure .grid2d .head').length>3");
  await load("offline_dynamic_connectivity");
  await key("End");
  await check("document.querySelector('#figure .levels')!==null && [...document.querySelectorAll('#answers tbody tr')].map(tr=>tr.children[1].textContent).join('|')==='false|true|true|false'");
  // 動的：頂点がない初期状態は文で示し、ラベルの操作を足せる
  await load("dynamic_disjoint_set_union");
  await check("document.getElementById('figure').textContent.includes('頂点はまだありません')");
  await set("#op-kind","contains");await set("#op-arg-0","carol");await click("#op-add");
  state=await current();
  assert.equal(state.answers[7],true);
  await set("#op-kind","size");await set("#op-arg-0","a-b");await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('英数字') && Viewer.current.input.ops.length===8");
  // 非可換群：置換を文字で入力し、置換でないものは知らせる
  await load("group_potentialized_disjoint_set_union");
  await set("#op-kind","merge");await set("#op-arg-0",0);await set("#op-arg-1",2);await set("#op-arg-2","201");await click("#op-add");
  state=await current();
  assert.equal(state.answers[3],"Contradiction");
  await set("#op-arg-2","112");await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('0・1・2') && Viewer.current.input.ops.length===4");
  // 橋：図の頂点はブロック（二重辺連結成分）
  await load("incremental_bridge_connectivity");
  await key("End");
  await check("[...document.querySelectorAll('#figure .graph .node text')].some(t=>t.textContent==='0·1·2·3')");
  // Rollback：履歴の表で積んだ行を強調し、rollback で元へ戻る
  await load("rollback");
  await click("#op-list li:nth-child(3) .op-jump");
  await key("ArrowRight");
  await check("document.querySelector('#figure table.data tr.now')!==null");
  await key("End");
  state=await current();
  assert.deepEqual(state.result,{parent:[0,0,2,3,4,5],component_count:5});

  // ---- 擬似コード：いまの手順の行を塗り、leader の中では呼び出し中の経路を添える -------------------------
  const nowLines="[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join()";
  await load("ordinary");
  await check("!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===14");
  await check(`${nowLines}==='' && document.getElementById('code-calls').hidden`);  // 初期状態はどの行も塗らない
  await click("#op-list li:nth-child(8) .op-jump");
  await check(`document.getElementById('step-title').textContent.startsWith('頂点 7 の親をたどる') && ${nowLines}==='3'`);
  await check("document.querySelector('#code li.now').getAttribute('aria-current')==='step' && document.querySelectorAll('#code li[aria-current]').length===1");
  await check("!document.getElementById('code-calls').hidden && document.getElementById('code-calls').textContent==='呼び出し中：leader(7)'");
  await key("End");
  await check(`document.getElementById('step-title').textContent==='leader(7) = 0' && ${nowLines}==='5' && document.getElementById('code-calls').hidden`);
  await load("ordinary");
  for(let i=0;i<4;++i) await key("ArrowRight");
  await check(`document.getElementById('step-title').textContent==='併合が完了しました' && ${nowLines}==='11,12'`);
  // たたんだ状態は別の図解へ移っても覚えている
  await click("#code-toggle");
  await check("document.getElementById('code').hidden && document.getElementById('code-toggle').textContent==='ひらく' && document.getElementById('code-toggle').getAttribute('aria-expanded')==='false'");
  await load("potential");
  await check("document.getElementById('code').hidden && document.getElementById('code-calls').hidden && document.querySelectorAll('#code li').length===15");
  await click("#code-toggle");
  await check("!document.getElementById('code').hidden && document.getElementById('code-toggle').textContent==='たたむ' && document.getElementById('code-toggle').getAttribute('aria-expanded')==='true'");
  await click("#op-list li:nth-child(5) .op-jump");
  await check("document.getElementById('code-calls').textContent==='呼び出し中：diff(1, 4) → leader(1)'");
  // 擬似コードのない図解では欄ごと出さない
  await load("rollback");
  await check("document.getElementById('code-section').hidden");

  // ---- 名前で開く ------------------------------------------------------------------------
  await load("ordinary");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  await set("#search-input","ポテンシャル");
  await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
  await check("[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#potential')");
  await evaluate("document.getElementById('search-dialog').close()");

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("ordinary");
  await mobile();
  await check("document.documentElement.scrollWidth<=391");
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`union-find browser: ${modes.length} modes with every example and step, ${Object.keys(expected).length} C++ expected results, ${Object.keys(variants).length} variant answer sets, forest/path compression/potential checks, pseudo-code lines/call paths/collapse, dashed/undirected/strip/grid/levels figures, validation, search, links and desktop/mobile passed`);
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
