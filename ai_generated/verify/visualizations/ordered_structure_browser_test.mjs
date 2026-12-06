// 追加パッケージ不要。Chromium と Node.js 22 以降で、平衡二分探索木・永続データ構造の図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/ordered_structure_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
// 旧ページの C++ で確かめた期待値（C++ のブリッジが書く visualization_expected.json）。新しいページの最初の例は C++ の使用例と同じ入力。
const expected={};
for (const page of ["data_structure_extensions","data_structure_advanced"]) {
  const values=JSON.parse(fs.readFileSync(path.join(root,`verify/${page}/visualization_expected.json`),"utf8"));
  for (const mode of moved.MOVED.ordered_structure[page]||[]) if (mode in values) expected[mode]=values[mode];
}
// 画面の答えを C++ の出力の形に直す（版を返す操作の答えは除く）
const plain=answers=>Object.values(answers).filter(x=>!String(x).includes("版"));
const asCpp={
  rbst_segment_tree:plain, persistent_lazy_rbst:plain, finger_tree:plain,
  dynamic_bit_vector:answers=>Object.values(answers).slice(1).map(String),
  partially_retroactive_priority_queue:answers=>Object.values(answers).filter(x=>x!==true).map(String),
  double_ended_priority_queue:answers=>({min:answers[2],max:answers[3],size:answers[4]}),
  // 使用例は版 0〜5 の top と size を出す。見本の例は版 1〜5 の top と版 4・5 の size を聞く（版 0 は空）
  persistent_leftist_heap:answers=>({tops:[null,...[5,6,7,8,9].map(k=>answers[k])],sizes:[answers[10],answers[11]]}),
};
const compareCpp=(mode,actual,want)=>assert.deepEqual(actual,mode==="persistent_leftist_heap"?{tops:want.tops,sizes:want.sizes.slice(4)}:want,`${mode} C++ expected`);
const pageUrl=pathToFileURL(path.join(root,"visualizations/ordered_structure/index.html")).href;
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

  // ---- すべての図解：最初の例・答え・すべての手順・リンク・例の切り替え・390px -------------------------
  await desktop();
  await load("set");
  const modes=await evaluate("Viewer.modes");
  const movedCount=Object.values(moved.MOVED.ordered_structure).flat().length;
  assert.equal(modes.length,5+movedCount);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const [page,list] of Object.entries(moved.MOVED.ordered_structure)) for(const mode of list) assert.ok(ids.has(moved.renamed(page,mode)),`moved mode missing: ${page}#${mode}`);
  // 最初の例の答え（計算は ordered_structure_model_test.js・ordered_structure_variants_model_test.js が素朴な実装と比べる。ここは画面へのつなぎを確かめる）
  const answers={
    set:{0:false,1:true,2:7,3:20}, multiset:{0:true,1:true,2:2,3:2,4:0}, map:{0:false,1:"false（上書き）",2:"end()",3:0},
    compression:{0:"nullopt",1:1,2:1,3:2}, statistics:{0:true,1:false,2:false,3:1,4:20},
    treap:{1:4,2:6,3:5,4:true}, rbst:{1:4,2:6,3:true}, ordered_set:{0:false,1:true,2:2,3:5,4:true,5:null},
    splay_tree:{0:1,1:8,2:true,3:3}, red_black_tree:{1:true,2:3,3:5}, weight_balanced_tree:{2:true,3:5},
    implicit_treap:{1:"14",3:"9"}, lazy_reversible_treap:{2:"25",3:"5",4:"44"}, lazy_balanced_bst:{3:"31"},
    rbst_segment_tree:{0:"版 1",1:"版 2",2:"acXbd",3:"cXb",4:"版 3・版 4",5:"版 5",6:"bdacX"},
    persistent_lazy_rbst:{0:"版 1",1:"版 2",2:"6",3:"26",4:"15"},
    finger_tree:{0:"版 2",1:"版 3・版 4",2:"ab",3:"cxy",4:"c（版 5）",5:"xy",6:"abc"}, dynamic_bit_vector:{1:1,2:3,3:2,4:3},
    persistent_stack:{0:"版 3（root = 3）",1:"版 4（root = 2）",2:"版 5（root = 4）",3:9,4:3,5:3},
    persistent_queue:{0:"版 4",1:"版 5",2:2,3:4,4:"版 6",5:1},
    persistent_segment_tree:{0:"版 1（root = 1）",1:"版 2（root = 5）",2:"8",3:"5",4:"版 3（root = 9）",5:"1"},
    persistent_order_statistics:{0:3,1:3,2:3}, persistent_balanced_bst:{0:"版 4",1:"版 5",2:1,3:1,4:4},
    leftist_heap:{2:8,4:7,5:0}, skew_heap:{2:8,4:7},
    persistent_leftist_heap:{0:"版 1（root = 1）",1:"版 2（root = 3）",2:"版 3（root = 5）",3:"版 4（root = 6）",4:"版 5（root = 7）",5:4,6:1,7:4,8:1,9:4,10:4,11:3},
    radix_heap:{0:"3:d",1:"3:b",3:"4:e",4:"4:e",5:"5:a"}, erasable_priority_queue:{0:true,1:9,2:true,3:false,4:9,5:3,6:1},
    double_ended_priority_queue:{2:4,3:4,4:2}, partially_retroactive_priority_queue:{0:true,1:true,2:true,3:5,4:1,5:true,6:2,7:2,8:true,9:1,10:3},
  };
  assert.deepEqual(Object.keys(answers).sort(),[...ids].sort());
  assert.deepEqual(Object.keys(expected).sort(),Object.keys(asCpp).sort());
  for(const mode of modes){
    await load(mode.id);
    const state=await current();
    assert.equal(state.mode,mode.id);
    assert.equal(await text("#mode-name"),mode.title);
    assert.equal(await errorsShown(),"",`${mode.id}: error on first example`);
    assert.deepEqual(state.answers,answers[mode.id],`${mode.id} answers`);
    if(mode.id in expected) compareCpp(mode.id,asCpp[mode.id](state.answers),expected[mode.id]);
    await check("document.getElementById('prev').disabled");
    // すべての手順で図を描ける（描画の例外は「図を描けませんでした」になる）
    await check(`(()=>{for(let i=0;i<Viewer.current.steps;i++){if(document.getElementById('figure').textContent.includes('図を描けませんでした')||!document.getElementById('figure').childElementCount)return false;document.body.dispatchEvent(new KeyboardEvent("keydown",{key:"ArrowRight",bubbles:true,cancelable:true}));}return true;})()`);
    await key("Home");
    await key("End");
    await check("Viewer.current.position===Viewer.current.steps-1 && document.getElementById('next').disabled");
    await check("document.getElementById('step-title').textContent.length>0");
    if(Object.keys(state.answers).length) await check("!document.getElementById('results-section').hidden");
    await checkLinks();
    for(let i=1;i<mode.examples;++i){
      await click(`[data-example="${i}"]`);
      assert.equal(await errorsShown(),"",`${mode.id}: example ${i}`);
      await check(`Viewer.current.steps>0 && document.querySelector('[data-example="${i}"]').getAttribute('aria-pressed')==='true'`);
      await check(`(()=>{for(let i=0;i<Viewer.current.steps;i++){if(document.getElementById('figure').textContent.includes('図を描けませんでした')||!document.getElementById('figure').childElementCount)return false;document.body.dispatchEvent(new KeyboardEvent("keydown",{key:"ArrowRight",bubbles:true,cancelable:true}));}return true;})()`);
    }
    await mobile();
    await check("window.innerWidth===390 && document.documentElement.scrollWidth<=391");
    await desktop();
  }
  // メニューは 標準コンテナと座標 → 順位つきの平衡二分探索木 → 列を扱う木 → 永続データ構造 → ヒープ・優先度付きキュー の順
  assert.deepEqual(modes.map(m=>m.id),["set","multiset","map","compression","statistics",
    "treap","rbst","ordered_set","splay_tree","red_black_tree","weight_balanced_tree",
    "implicit_treap","lazy_reversible_treap","lazy_balanced_bst","rbst_segment_tree","persistent_lazy_rbst","finger_tree","dynamic_bit_vector",
    "persistent_stack","persistent_queue","persistent_segment_tree","persistent_order_statistics","persistent_balanced_bst",
    "leftist_heap","skew_heap","persistent_leftist_heap","radix_heap","erasable_priority_queue","double_ended_priority_queue","partially_retroactive_priority_queue"]);

  // ---- 標準コンテナ：前後検索の inclusive・map の副作用・降順の圧縮・登録候補・入力の誤り -------------------
  await load("set");
  await set("#op-kind","predecessor");await set("#op-arg-0",20);await set("#op-arg-1",1);await click("#op-add");
  let state=await current();
  assert.equal(state.answers[4],20);
  await set("#op-kind","pop_first");await click("#op-add");
  state=await current();
  assert.equal(state.answers[5],-5);
  // 範囲外の部分は灰色（outside）、見ている要素は now
  await click("#op-list li:nth-child(3) .op-jump");
  await check("document.querySelectorAll('#figure .strip .cell.now').length>0");
  // set の操作に map の lookup は出ない
  await check("![...document.getElementById('op-kind').options].some(o=>o.value==='lookup') && [...document.getElementById('op-kind').options].some(o=>o.value==='pop_last')");
  // map：operator[] は無ければ 0 を入れる。表に 7 → 0 の行が増える
  await load("map");
  await key("End");
  await check("[...document.querySelectorAll('#figure table tr')].some(tr=>tr.children[0]?.textContent==='7' && tr.children[1]?.textContent==='0')");
  // 座標圧縮：降順にすると lower(7) は 2 になる
  await load("compression");
  await set("#field-order","descending");await click("#apply-fields");
  state=await current();
  assert.deepEqual(state.answers,{0:"nullopt",1:2,2:1,3:2});
  await check("Viewer.current.steps>1 && document.querySelector('#figure .strip')!==null");
  // 順位統計：登録候補にない初期値は知らせる。BIT の段の図がある
  await load("statistics");
  await check("document.querySelector('#figure .levels')!==null");
  await set("#field-universe","1 2");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('登録候補')");
  await load("set");
  await set("#field-values",Array.from({length:17},(_,i)=>i).join(" "));await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('16')");
  await load("set");
  // 15 個から始めると、最初の insert 20 で 16 個になる
  await set("#field-values",Array.from({length:15},(_,i)=>i).join(" "));await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  await set("#op-kind","insert");await set("#op-arg-0",16);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('16 個') && Viewer.current.input.ops.length===4");
  await shot("");

  // ---- 平衡二分探索木：片方の子しかない節点は見えない節点で左右を保つ。赤黒木の赤は点線の枠 -----------
  await load("treap");
  await key("End");
  await check("document.querySelectorAll('#figure .graph .node.ghost').length>0 && [...document.querySelectorAll('#figure .graph .node.ghost')].every(g=>getComputedStyle(g).visibility==='hidden')");
  await check("document.querySelectorAll('#figure .graph .node').length>document.querySelectorAll('#figure .graph .node.ghost').length");
  await load("red_black_tree");
  await key("End");
  await check("document.querySelectorAll('#figure .graph .node.red').length>0 && document.querySelector('#legend .swatch.red')!==null");
  await load("splay_tree");
  await click("#op-list li:nth-child(2) .op-jump");
  await key("End");
  await check("document.querySelector('#figure .graph .node')!==null");
  // 範囲外の k は nullopt（null）を返し、図はそのまま
  await load("ordered_set");
  await set("#op-kind","kth");await set("#op-arg-0",99);await click("#op-add");
  state=await current();
  assert.equal(state.answers[6],null);
  await shot("tree");

  // ---- 列を扱う木：split で 3 つに分けた森・反転の印・永続の版の表 ---------------------------------------
  await load("implicit_treap");
  await click("#op-list li:nth-child(2) .op-jump");
  await check("document.getElementById('figure').textContent.includes('[1, 4)') && document.querySelectorAll('#figure .graph .node.now').length>0");
  await set("#op-kind","prod");await set("#op-arg-0",3);await set("#op-arg-1",1);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('l ≤ r') && Viewer.current.input.ops.length===4");
  await set("#field-monoid","concat");await set("#field-values","ab c d e f");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  await set("#field-values","abcd");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('1〜3 文字')");
  await load("lazy_reversible_treap");
  await click("#op-list li:nth-child(2) .op-jump");
  await key("End");
  await check("document.querySelector('#figure .graph')!==null && document.querySelector('#figure .strip')!==null");
  await load("persistent_lazy_rbst");
  await check("[...document.querySelectorAll('#figure table tr')].length>1");
  await load("finger_tree");
  // 版 5 = "xy" から 1 個ずつ取り出し、空の版 7 から取り出すと知らせる。古い版 4 = "cxy" はそのまま
  await set("#op-kind","pop_front");await set("#op-arg-0",5);await click("#op-add");
  await set("#op-arg-0",6);await click("#op-add");
  await set("#op-arg-0",4);await click("#op-add");
  state=await current();
  assert.deepEqual([state.answers[7],state.answers[8],state.answers[9]],["x（版 6）","y（版 7）","c（版 8）"]);
  await set("#op-arg-0",7);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('版 7 は空') && Viewer.current.input.ops.length===10");
  await load("dynamic_bit_vector");
  await set("#field-bits","1 2");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('0 か 1')");

  // ---- 永続データ構造とヒープ：版の木・空からの取り出し・Radix Heap の単調性 ----------------------------
  await load("persistent_stack");
  await check("document.querySelectorAll('#figure .graph .node').length>0 && document.querySelector('#figure table')!==null");
  await load("persistent_segment_tree");
  await click("#op-list li:nth-child(2) .op-jump");
  await check("document.querySelectorAll('#figure .graph .node.changed').length>0");
  // meld の前は 2 つのヒープの森、meld のあとは h1 が空になり h0 だけが残る
  await load("leftist_heap");
  await click("#op-list li:nth-child(1) .op-jump");
  await check("document.getElementById('figure').textContent.includes('h0') && document.getElementById('figure').textContent.includes('h1')");
  await key("End");
  await check("document.getElementById('figure').textContent.includes('h0') && !document.getElementById('figure').textContent.includes('h1')");
  await set("#op-kind","pop");await set("#op-arg-0",1);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('h1 は空') && Viewer.current.input.ops.length===6");
  await load("radix_heap");
  await set("#op-kind","push");await set("#op-arg-0",1);await set("#op-arg-1","z");await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('最後に取り出したキー') && Viewer.current.input.ops.length===6");
  await load("partially_retroactive_priority_queue");
  await set("#op-kind","insert");await set("#op-arg-0",2);await set("#op-arg-1",1);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('時刻 2 は登録されていません')");
  await shot("heap");

  // ---- 名前で開く・旧 URL の転送（名前の変わった 3 件も） ------------------------------------------------
  await load("set");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  await set("#search-input","永続");
  await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
  await check("[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#persistent_stack')");
  await evaluate("document.getElementById('search-dialog').close()");
  const redirects=Object.entries(moved.MOVED.ordered_structure).map(([page,list])=>[page,list[0]]).concat(Object.keys(moved.RENAMED.advanced).filter(mode=>(moved.MOVED.ordered_structure.advanced||[]).includes(mode)).map(mode=>["advanced",mode]));
  for(const [page,mode] of redirects){
    const target=moved.renamed(page,mode);
    await command("Page.navigate",{url:pathToFileURL(path.join(root,`visualizations/${page}/index.html`)).href+`#${mode}`});
    await waitFor(`location.pathname.endsWith('/ordered_structure/index.html') && !!window.Viewer && Viewer.current.mode===${JSON.stringify(target)}`);
  }

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("implicit_treap");
  await mobile();
  await check("document.documentElement.scrollWidth<=391");
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`ordered-structure browser: ${modes.length} modes with every example and step, ${Object.keys(expected).length} C++ expected results, set/map/compression/statistics checks, ghost/red tree figures, split forests, version tables, input errors, search, ${redirects.length} old-URL redirects and 390px passed`);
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
