// 追加パッケージ不要。Chromium と Node.js 22 以降で、グラフの組合せ構造・数え上げの図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/graph_combinatorics_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
for (const page of ["graph_extensions","graph_advanced"]) {
  const values=JSON.parse(fs.readFileSync(path.join(root,`verify/${page}/visualization_expected.json`),"utf8"));
  for (const mode of moved.MOVED.graph_combinatorics[page]||[]) if (mode in values) expected[mode]=values[mode];
}
// 画面の結果を C++ の出力の形に直す（C++ の使用例が出力する値）。2 つ目の値が別の入力のときは、その入力に切り替えて読む
const items=text=>(text==="{}"||text==="[]"||text==="なし"?0:String(text).replace(/^[[{]|[\]}]$/g,"").split(/, | \/ /).length);
const list=text=>JSON.parse(text.replaceAll(" ",""));
const asCpp={
  minimum_edge_cover:async state=>[state.result.size],
  degree_sequence:async state=>[state.result.edges.split(" ").length],
  dag_maximum_antichain:async state=>[items(state.result.antichain),items(state.result.chains)],
  vizing_edge_coloring:async state=>[state.result.max_degree,state.result.color_count],
  // 使用例は辺素と頂点素の 2 つの費用を出す
  min_cost_disjoint_paths:async(state,{set,click,current})=>{const edge=[items(state.result.paths),state.result.cost];await set("#field-vertex_disjoint","vertex");await click("#apply-fields");return [...edge,(await current()).result.cost];},
  connected_graph_count:async state=>list(state.result.counts),
  strongly_connected_graph_count:async state=>list(state.result.counts),
  // 使用例は最初の辺を選ぶ数と、辺 0 に固定した数を出す
  euler_circuit_count:async(state,{set,click,current})=>{const all=state.result.count;await set("#field-first_edge",0);await click("#apply-fields");return [all,(await current()).result.count];},
  graph_isomorphism:async state=>[state.result.mapping==="nullopt"?0:1,items(state.result.mapping)],
  series_parallel_decomposition:async state=>[state.result.nodes],
};
const pageUrl=pathToFileURL(path.join(root,"visualizations/graph_combinatorics/index.html")).href;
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
  // ---- すべての図解：最初の例・結果・すべての手順・リンク・例の切り替え・390px -------------------------
  const walk=`(()=>{for(let i=0;i<Viewer.current.steps;i++){if(document.getElementById('figure').textContent.includes('図を描けませんでした')||!document.getElementById('figure').childElementCount)return false;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true}));}return true;})()`;
  await desktop();
  await load("triangles");
  const modes=await evaluate("Viewer.modes");
  // 旧 graph_combinatorics の 6 件と、旧ページから移した 17 件（極大クリークは model.js の列挙を使う）。
  // b_16_20#matrix_tree（linear_algebra/matrix_tree.hpp は graph_combinatorics/matrix_tree.hpp の転送）は、もとからある trees へ転送する
  const CORE=["triangles","cliques","maximum","independent","coloring","trees"];
  const redirects=Object.entries(moved.MOVED.graph_combinatorics).flatMap(([page,list])=>list.map(mode=>[page,mode,moved.renamed(page,mode)]));
  const added=new Set(redirects.map(([,,renamed])=>renamed).filter(mode=>!CORE.includes(mode)));
  assert.equal(redirects.length,18);
  assert.equal(added.size,17);
  assert.equal(modes.length,CORE.length+added.size);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const [page,mode,renamed] of redirects) assert.ok(ids.has(renamed),`moved mode missing: ${page}#${mode} → ${renamed}`);
  for(const mode of CORE) assert.ok(ids.has(mode),`old graph_combinatorics mode missing: ${mode}`);
  // 最初の例（docs/graph_combinatorics/*.md の C++ の使用例と同じ入力）の結果。計算は graph_combinatorics_model_test.js・
  // graph_combinatorics_variants_model_test.js が C++ の出力・素朴な実装と比べる。ここは画面へのつなぎを確かめる
  const results={
    triangles:{"completed":"true","count":1,"triangles":"(0, 1, 2)"},
    count_four_cycles:{"count":3},
    cliques:{"completed":"true","count":9,"cliques":"{0} {0, 1} {0, 1, 2} {0, 2} {1} {1, 2} {2} {2, 3} {3}"},
    maximal_clique_enumeration:{"completed":"true","count":2,"cliques":"{0, 1} {1, 2}"},
    maximum:{"vertices":"{0, 1, 2}","size":3},
    independent:{"vertices":"{1, 3}","size":2},
    coloring:{"chromatic_number":3,"color":"[0, 1, 2, 0, 1]","groups":"{0, 3} {1, 4} {2}"},
    chromatic_polynomial:{"coefficients":"[0, 2, -3, 1]","polynomial":"x^3 − 3x^2 + 2x"},
    vizing_edge_coloring:{"max_degree":2,"color_count":3,"color":"[0, 1, 2]"},
    trees:{"result":3,"call":"count_spanning_trees<998244353>(g)"},
    euler_circuit_count:{"count":"4"},
    connected_graph_count:{"counts":"[0, 1, 1, 4, 38]"},
    strongly_connected_graph_count:{"counts":"[0, 1, 1, 18, 1606]"},
    disjoint_paths:{"size":2,"paths":"0→1→3 / 0→2→3"},
    min_cost_disjoint_paths:{"cost":8,"paths":"0→1→3 / 0→2→3"},
    steiner_tree:{"cost":3,"vertices":"{0, 1, 2}","edge_ids":"{0, 1}"},
    dag_minimum_path_cover:{"size":1,"paths":"0→1→2"},
    dag_maximum_antichain:{"antichain":"{3, 4}","chains":"0→2→4 / 1→3"},
    minimum_edge_cover:{"edge_ids":"[0, 3]","size":2},
    graph_isomorphism_filter:{"status":"inconclusive","mapping":"[]"},
    graph_isomorphism:{"mapping":"[1, 0, 2]"},
    series_parallel_decomposition:{"root":6,"nodes":7},
    degree_sequence:{"is_graphical":"true","edges":"3-2 3-1 0-2 0-1"},
  };
  assert.deepEqual(Object.keys(results).sort(),[...ids].sort());
  assert.deepEqual(Object.keys(expected).sort(),Object.keys(asCpp).sort());
  for(const mode of modes){
    await load(mode.id);
    state=await current();
    assert.equal(state.mode,mode.id);
    assert.equal(await text("#mode-name"),mode.title);
    assert.equal(await errorsShown(),"",`${mode.id}: error on first example`);
    assert.deepEqual(state.answers,{},`${mode.id} answers`);
    assert.deepEqual(state.result,results[mode.id],`${mode.id} result`);
    await check("document.getElementById('prev').disabled");
    // すべての手順で図を描ける（描画の例外は「図を描けませんでした」になる）
    await check(walk);
    await key("Home");
    await key("End");
    await check("Viewer.current.position===Viewer.current.steps-1 && document.getElementById('next').disabled");
    await check("document.getElementById('step-title').textContent.length>0");
    await check("!document.getElementById('results-section').hidden");
    await checkLinks();
    if(mode.id in expected){const got=await asCpp[mode.id](state,{set,click,current});assert.equal(await errorsShown(),"");assert.deepEqual(got.map(String),expected[mode.id],`${mode.id} C++ expected`);await load(mode.id);}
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
  // メニューは 部分構造の列挙 → クリーク・独立集合・彩色 → 数え上げ → パス・被覆・木 → 同型・構造・次数列
  assert.deepEqual(modes.map(m=>m.id),["triangles","count_four_cycles","cliques","maximal_clique_enumeration",
    "maximum","independent","coloring","chromatic_polynomial","vizing_edge_coloring",
    "trees","euler_circuit_count","connected_graph_count","strongly_connected_graph_count",
    "disjoint_paths","min_cost_disjoint_paths","steiner_tree","dag_minimum_path_cover","dag_maximum_antichain","minimum_edge_cover",
    "graph_isomorphism_filter","graph_isomorphism","series_parallel_decomposition","degree_sequence"]);

  // ---- 図：二部グラフの左右・入口と出口に分けた網・行列・dp の表・分解木 ----------------------------------
  const nodeX=label=>`(()=>{for(const g of document.querySelectorAll('#figure .graph')){const node=[...g.querySelectorAll('.node')].find(n=>n.querySelector('text').textContent===${JSON.stringify(label)});if(node){const r=node.querySelector('rect');return Number(r.getAttribute('x'))+Number(r.getAttribute('width'))/2;}}return null;})()`;
  await load("dag_maximum_antichain");
  await key("End");
  const [l0,r0]=[await evaluate(nodeX("L0")),await evaluate(nodeX("R0"))];
  assert.ok(l0!==null && r0!==null && l0<r0,`bipartite columns ${l0} ${r0}`);
  await shot("antichain");
  await load("disjoint_paths");
  await key("End");
  // 最後は元のグラフに取り出した 2 本のパスの辺（4 本）を太線で出し、入口・出口に分けた網（流量 / 容量の文字）は詳細へ移す
  await check("document.querySelectorAll('#figure .graph path.edge.mark').length===4 && [...document.querySelectorAll('.graph text.edge-label')].some(t=>t.textContent==='1/1')");
  await shot("disjoint-paths");
  await load("steiner_tree");
  await key("End");
  // 最後は Steiner 木を図に出し、dp の表は状態の表（#details）へ移す
  await check("document.getElementById('details').textContent.includes('dp[集合][v]')");
  await shot("steiner");
  await load("euler_circuit_count");
  await key("End");
  await check("document.getElementById('figure').textContent.includes('掛ける数')");
  await shot("euler");
  await load("series_parallel_decomposition");
  await key("End");
  await check("document.getElementById('figure').textContent.includes('分解木の節')");
  await shot("series-parallel");
  await load("graph_isomorphism");
  await click("[data-example=\"1\"]");
  await key("End");
  await shot("isomorphism");
  await load("vizing_edge_coloring");
  await click("[data-example=\"1\"]");
  await key("End");
  await shot("vizing");

  // ---- 入力の誤り：項目の誤りは図を変えず、C++ が止まる入力はその理由を出す ---------------------------------------
  await load("triangles");
  await set("#field-edges","0 1\n1 0");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('assert')");
  await load("count_four_cycles");
  await set("#field-edges","0 0");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('invalid_argument')");
  await load("steiner_tree");
  await set("#field-terminals","0 3");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('out_of_range')");
  await load("euler_circuit_count");
  await set("#field-first_edge",1);await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('invalid_argument')");
  await load("degree_sequence");
  await set("#field-degree","1 1 1 1 1 1 1 1 1");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('0〜8 個')");
  // 誤りを直すと消え、図は新しい入力になる
  await set("#field-degree","3 3 3 3");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.equal((await current()).result.edges.split(" ").length,6);

  // ---- 名前で開く・旧 URL の転送 -----------------------------------------------------------------------------
  await load("triangles");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  await set("#search-input","Steiner");
  await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
  await check("[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#steiner_tree')");
  await evaluate("document.getElementById('search-dialog').close()");
  for(const [page,mode,renamed] of redirects){
    await command("Page.navigate",{url:pathToFileURL(path.join(root,`visualizations/${page}/index.html`)).href+`?case=${page}-${mode}#${mode}`});
    await waitFor(`location.pathname.endsWith('/graph_combinatorics/index.html') && !!window.Viewer && Viewer.current.mode===${JSON.stringify(renamed)}`);
  }

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("steiner_tree");
  await mobile();
  await check("document.documentElement.scrollWidth<=391");
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`graph_combinatorics browser: ${modes.length} modes with every example and step, ${Object.keys(expected).length} C++ expected results, bipartite sides/split networks/tables/decomposition trees, input errors, search, ${redirects.length} redirects and 390px layout passed`);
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
