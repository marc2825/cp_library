// 追加パッケージ不要。Chromium と Node.js 22 以降で、オフラインクエリ・二次元データ構造の図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/offline_query_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
// 旧ページの C++ で確かめた期待値（C++ のブリッジが書く visualization_expected.json）。新しいページの最初の例は C++ の使用例と同じ入力。
const expected={};
for (const page of ["data_structure_extensions","data_structure_advanced"]) {
  const values=JSON.parse(fs.readFileSync(path.join(root,`verify/${page}/visualization_expected.json`),"utf8"));
  for (const mode of moved.MOVED.offline_query[page]||[]) if (mode in values) expected[mode]=values[mode];
}
// 画面の答え・結果を C++ の出力の形に直す
const asCpp={
  segment_tree_over_time:state=>state.result.counts,
  static_range_inversions:state=>state.result.answer.map(String),
  orthogonal_range_query:state=>Object.values(state.answers).map(String),
};
const pageUrl=pathToFileURL(path.join(root,"visualizations/offline_query/index.html")).href;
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

  let state;
  // ---- すべての図解：最初の例・答え・すべての手順・リンク・例の切り替え・390px -------------------------
  const walk=`(()=>{for(let i=0;i<Viewer.current.steps;i++){if(document.getElementById('figure').textContent.includes('図を描けませんでした')||!document.getElementById('figure').childElementCount)return false;document.body.dispatchEvent(new KeyboardEvent("keydown",{key:"ArrowRight",bubbles:true,cancelable:true}));}return true;})()`;
  await desktop();
  await load("mo");
  const modes=await evaluate("Viewer.modes");
  const movedCount=Object.values(moved.MOVED.offline_query).flat().length;
  assert.equal(modes.length,4+movedCount);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const [page,list] of Object.entries(moved.MOVED.offline_query)) for(const mode of list) assert.ok(ids.has(moved.renamed(page,mode)),`moved mode missing: ${page}#${mode}`);
  // 最初の例の答えと結果（計算は offline_query_model_test.js・offline_query_variants_model_test.js が素朴な実装と比べる。ここは画面へのつなぎを確かめる）
  const answers={
    mo:{0:2,1:3,2:0}, mo_with_updates:{0:6,2:10}, rollback_mo:{0:5,1:8}, hilbert_order_mo:{0:3}, mo_on_tree:{0:6},
    cdq:{0:0,2:4,5:3}, compressed_fenwick_tree_2d:{1:7}, rectangle_add_point_get:{1:4,2:0}, rectangle_add_rectangle_sum:{1:16},
    orthogonal_range_query:{0:3,1:11}, kd_tree:{0:2}, dynamic_rectangle_affine_sum:{0:0,2:1,3:12},
  };
  const results={
    static_range_inversions:{answer:[4,1,0]}, static_range_count_distinct:{answer:[3,2,0]}, offline_rmq:{answer:[1,2,-1]},
    range_set:{intervals:["1:3","5:8"]}, pbs:{answers:[0,3,4]}, segment_tree_over_time:{counts:[2,1,2,3]}, sweep:{answers:[3,10,0]},
  };
  assert.deepEqual([...Object.keys(answers),...Object.keys(results)].sort(),[...ids].sort());
  assert.deepEqual(Object.keys(expected).sort(),Object.keys(asCpp).sort());
  for(const mode of modes){
    await load(mode.id);
    const state=await current();
    assert.equal(state.mode,mode.id);
    assert.equal(await text("#mode-name"),mode.title);
    assert.equal(await errorsShown(),"",`${mode.id}: error on first example`);
    assert.deepEqual(state.answers,answers[mode.id]||{},`${mode.id} answers`);
    if(mode.id in results) assert.deepEqual(state.result,results[mode.id],`${mode.id} result`);
    if(mode.id in expected) assert.deepEqual(asCpp[mode.id](state),expected[mode.id],`${mode.id} C++ expected`);
    await check("document.getElementById('prev').disabled");
    // すべての手順で図を描ける（描画の例外は「図を描けませんでした」になる）
    await check(walk);
    await key("Home");
    await key("End");
    await check("Viewer.current.position===Viewer.current.steps-1 && document.getElementById('next').disabled");
    await check("document.getElementById('step-title').textContent.length>0");
    await check("!document.getElementById('results-section').hidden");
    await checkLinks();
    for(let i=1;i<mode.examples;++i){
      await click(`[data-example="${i}"]`);
      assert.equal(await errorsShown(),"",`${mode.id}: example ${i}`);
      await check(`Viewer.current.steps>0 && document.querySelector('[data-example="${i}"]').getAttribute('aria-pressed')==='true'`);
      await check(walk);
    }
    await mobile();
    await check("window.innerWidth===390 && document.documentElement.scrollWidth<=391");
    await desktop();
  }
  // メニューは Mo の並べ替え → 右端で走査する区間クエリ・区間の集合 → 時間軸でまとめる → 二次元の点と長方形 → kd 木 の順
  assert.deepEqual(modes.map(m=>m.id),["mo","mo_with_updates","rollback_mo","hilbert_order_mo","mo_on_tree","static_range_inversions",
    "static_range_count_distinct","offline_rmq","range_set","pbs","segment_tree_over_time",
    "sweep","cdq","compressed_fenwick_tree_2d","rectangle_add_point_get","rectangle_add_rectangle_sum","orthogonal_range_query",
    "kd_tree","dynamic_rectangle_affine_sum"]);

  // ---- Mo の並べ替え：区間の外は灰色、記録の途中は計算しない、入力の誤り -----------------------------------
  await load("mo");
  await click("#op-list li:nth-child(1) .op-jump");
  await check("Viewer.current.position<4 && !document.getElementById('step-title').textContent.includes('Q0 の答え')");
  await key("End");
  await check("document.querySelectorAll('#figure .strip .cell.outside').length>0 && document.querySelector('#figure table')!==null");
  await set("#op-kind","add_query");await set("#op-arg-0",4);await set("#op-arg-1",2);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('l ≤ r') && Viewer.current.input.ops.length===3");
  await set("#op-arg-0",0);await set("#op-arg-1",6);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('0〜5') && Viewer.current.input.ops.length===3");
  // ブロック幅を変えると並べ替えの順が変わる（答えは同じ）
  await set("#field-block",1);await click("#apply-fields");
  state=await current();
  assert.deepEqual(state.answers,{0:2,1:3,2:0});
  await load("hilbert_order_mo");
  await key("End");
  await check("document.querySelector('#figure .grid2d, #figure table')!==null");
  await load("mo_on_tree");
  await key("End");
  await check("document.querySelectorAll('#figure .graph .node').length>=4");
  await set("#field-edges","0 1\n1 2\n2 0");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.length>0");
  await load("static_range_inversions");
  await set("#field-queries","3 1");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('l ≤ r')");
  await shot("");

  // ---- 区間の集合と時間軸：帯の強調と調べる区間、並列二分探索のグラフ、時間軸のセグメント木 -----------------
  await load("range_set");
  await click("[data-example=\"1\"]");
  await click("#op-list li:nth-child(5) .op-jump");
  await check("document.querySelector('#figure .bars .bar.probe')!==null && document.querySelector('#figure .bars .bar.now')!==null");
  await load("pbs");
  await key("End");
  await check("document.querySelectorAll('#figure .graph .node').length===5 && document.querySelectorAll('#figure .graph path.edge').length===3");
  await set("#field-queries","0 5");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('0〜4')");
  await load("segment_tree_over_time");
  await check("document.querySelector('#figure .levels')!==null");
  await key("End");
  state=await current();
  assert.deepEqual(state.result,{counts:[2,1,2,3]});

  // ---- 平面：点・半開の長方形・走査線・同じ位置の点はまとめる ------------------------------------------------
  await load("sweep");
  // (1, 2) の 2 点は 1 つの印にまとめる
  await check("document.querySelectorAll('#figure .plane .pt').length===2 && [...document.querySelectorAll('#figure .plane .pt-label')].some(t=>t.textContent==='P0・P2')");
  await key("ArrowRight");await key("ArrowRight");
  await check("document.querySelector('#figure .plane .cut')!==null && document.querySelector('#figure .plane .region.dashed')!==null && document.querySelector('#figure .plane .region.now')!==null");
  await check("document.querySelector('#figure .levels')!==null");
  await set("#field-rects",Array.from({length:9},()=>"0 0 1 1").join("\n"));await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('0〜8 行')");
  await load("cdq");
  await key("End");
  await check("document.querySelector('#figure .plane')!==null && document.querySelector('#figure .strip')!==null");
  await click("#op-list li:nth-child(2) .op-jump");
  await check("document.querySelectorAll('#figure .plane .pt').length===1 && document.querySelector('#figure .plane .pt.now')!==null");
  await load("compressed_fenwick_tree_2d");
  await key("End");
  await check("document.querySelector('#figure .plane .region.now')!==null && document.querySelector('#figure table')!==null");
  await set("#op-kind","add");await set("#op-arg-0",5);await set("#op-arg-1",5);await set("#op-arg-2",1);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('登録されていません') && Viewer.current.input.ops.length===2");
  await load("rectangle_add_point_get");
  await set("#op-kind","add");await set("#op-arg-0",0);await set("#op-arg-1",0);await set("#op-arg-2",2);await set("#op-arg-3",2);await set("#op-arg-4",1);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('登録されていません') && Viewer.current.input.ops.length===3");
  await load("rectangle_add_rectangle_sum");
  // add の手順では足した長方形が changed、最後の sum では問い合わせの長方形が now
  await click("#op-list li:nth-child(1) .op-jump");
  await check("document.querySelector('#figure .plane .region.dashed')!==null && document.querySelector('#figure .plane .region.changed')!==null");
  await key("End");
  await check("document.querySelector('#figure .plane .region.now')!==null");
  await load("orthogonal_range_query");
  // 3 次元は点の表、2 次元の例は平面
  await check("document.querySelector('#figure .plane')===null && document.querySelector('#figure table')!==null");
  await set("#op-kind","count");await set("#op-arg-0","1,2");await set("#op-arg-1","2,3,4");await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('カンマ区切り') && Viewer.current.input.ops.length===2");
  await click("[data-example=\"1\"]");
  await key("End");
  await check("document.querySelector('#figure .plane')!==null");
  await shot("plane");

  // ---- kd 木：作るときの分ける線・枝刈り・作り直し ------------------------------------------------------
  await load("kd_tree");
  await key("ArrowRight");
  await check("document.querySelector('#figure .plane .cut')!==null && document.querySelectorAll('#figure .graph .node.now').length===1");
  await click("[data-example=\"1\"]");
  await key("End");
  await check("document.querySelectorAll('#figure .graph .node.changed').length===1");
  await load("dynamic_rectangle_affine_sum");
  await set("#op-kind","get");await set("#op-arg-0",5);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('0〜1') && Viewer.current.input.ops.length===4");
  // 1 列に並ぶ点を足していくと、偏った部分木を作り直す
  await click("#op-text-toggle");
  await set("#op-text",[0,1,2,3,4,5].map(i=>`add_point ${i} ${i} 1`).join("\n"));
  await click("#op-text-apply");
  assert.equal(await errorsShown(),"");
  await check("Viewer.current.input.ops.length===6 && Viewer.current.steps===7");
  // 5 点目で根の右の部分木が 4 点（4·4 > 3·5）になり、作り直す
  await click("#op-list li:nth-child(4) .op-jump");
  await check("!document.getElementById('step-detail').textContent.includes('作り直し')");
  await click("#op-list li:nth-child(5) .op-jump");
  await check("document.getElementById('step-detail').textContent.includes('作り直し')");
  await shot("kd");

  // ---- 擬似コード：Mo は記録（Mo(n)・add_query）と最後の手順のほかで行を塗る。ほかの図解には付けない ----
  const nowLines="[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join()";
  await load("mo");
  await key("Home");
  await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===10 && ${nowLines}===''`);
  await check(`(()=>{for(let i=1;i<Viewer.current.steps;i++){document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));
    const title=document.getElementById('step-title').textContent,lit=!!document.querySelector('#code li.now');
    if(lit===/^(add_query\\(|すべての区間を処理しました)/.test(title))return false;}return true;})()`);
  // 最後から 1 つ戻ると答えを保存する 10 行目、query_order の手順は 1〜3 行目
  await key("ArrowLeft");
  await check(`${nowLines}==='10'`);
  await check(`(()=>{document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'Home',bubbles:true,cancelable:true}));for(let i=0;i<Viewer.current.steps&&!document.getElementById('step-title').textContent.startsWith('query_order(');i++)document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));return ${nowLines}==='1,2,3';})()`);
  for(const mode of ["pbs","sweep","cdq"]){await load(mode);await check("document.getElementById('code-section').hidden");}

  // ---- 名前で開く（名前の変わった advanced#mo も） --------------------------------------------
  await load("mo");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  await set("#search-input","ヒルベルト");
  await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
  await check("[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#hilbert_order_mo')");
  await evaluate("document.getElementById('search-dialog').close()");

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("sweep");
  await mobile();
  await check("document.documentElement.scrollWidth<=391");
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`offline-query browser: ${modes.length} modes with every example and step, ${Object.keys(expected).length} C++ expected results, Mo windows, interval bars, PBS graph, plane figures, kd builds/rebuilds, input errors, search and 390px passed`);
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
