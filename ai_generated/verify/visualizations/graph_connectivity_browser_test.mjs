// 追加パッケージ不要。Chromium と Node.js 22 以降で、グラフの連結性・分解の図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/graph_connectivity_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
for (const page of ["graph_extensions","graph_advanced"]) {
  const values=JSON.parse(fs.readFileSync(path.join(root,`verify/${page}/visualization_expected.json`),"utf8"));
  for (const mode of moved.MOVED.graph_connectivity[page]||[]) if (mode in values) expected[mode]=values[mode];
}
// 画面の結果を C++ の出力の形に直す：[画面の値, 比べる C++ の出力]
const asCpp={
  st_numbering:(state,want)=>[[state.result.order[0],state.result.order.at(-1),state.result.oriented_edges.length].map(String),want],
  unicyclic_decomposition:(state,want)=>[[state.result.cycle_edge_ids.length,state.result.root[4],state.result.depth[4]].map(String),want],
  spqr_tree:(state,want)=>[[state.result.nodes,state.result.tree_edges].map(String),want],
  tree_decomposition:(state,want)=>[[state.result.width,state.result.bags.length].map(String),want],
  cograph_canonical_form:(state,want)=>[[state.result.code],want],
};
const pageUrl=pathToFileURL(path.join(root,"visualizations/graph_connectivity/index.html")).href;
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
  // ---- すべての図解：最初の例・答え・結果・すべての手順・リンク・例の切り替え・390px -------------------------
  const walk=`(()=>{for(let i=0;i<Viewer.current.steps;i++){if(document.getElementById('figure').textContent.includes('図を描けませんでした')||!document.getElementById('figure').childElementCount)return false;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true}));}return true;})()`;
  await desktop();
  await load("scc");
  const modes=await evaluate("Viewer.modes");
  // 旧 graph_connectivity の 7 件と、旧ページから移した 15 件
  const movedCount=Object.values(moved.MOVED.graph_connectivity).flat().length;
  assert.equal(modes.length,7+movedCount);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const [page,list] of Object.entries(moved.MOVED.graph_connectivity)) for(const mode of list) assert.ok(ids.has(mode),`moved mode missing: ${page}#${mode}`);
  for(const mode of ["scc","condensation","lowlink","bridges","articulation","bipartite","components"]) assert.ok(ids.has(mode),`old graph_connectivity mode missing: ${mode}`);
  // 最初の例（docs/graph_connectivity/*.md の C++ の使用例と同じ入力）の答えと結果。計算は graph_connectivity_model_test.js・
  // graph_connectivity_variants_model_test.js が C++ の出力・素朴な実装と比べる。ここは画面へのつなぎを確かめる
  const answers={two_sat:{2:"x0=1 x1=1"}, incremental_scc:{0:false,1:false,2:true,3:1,4:true}};
  const results={
    components:{"size":2,"component":[0,0,0,1,1],"groups":["0 1 2","3 4"]},
    bipartite:{"color":[0,1,0,0,1]},
    eulerian_trail:{"vertices":[0,1,0,2],"edge_ids":[0,1,2]},
    scc:{"size":3,"component":[0,0,1,1,2],"groups":["0 1","2 3","4"]},
    condensation:{"size":2,"component":[0,0,1],"dag":["C0→C1"],"original_edge":[2]},
    two_sat:{"variables":2,"clauses":2,"answer":"x0=1 x1=1"},
    incremental_scc:{"component":[2,2,2],"component_count":1},
    dag_reachability:{"matrix":["111","011","001"],"reachable":[true,false]},
    dominator_tree:{"idom":[0,0,0],"tin":[0,1,2],"tout":[3,2,3]},
    lowlink:{"ord":[0,1,2,3,4],"low":[0,0,0,3,3],"bridge_edges":[3],"articulation":[1,3]},
    bridges:{"bridges":[2],"辺 2 を除いた成分数":"1 → 2"},
    articulation:{"articulation_points":[0],"頂点 0 を除いた成分数":"1 → 3"},
    block_cut_tree:{"blocks":[[1,3],[2,0,1]],"forest_size":6,"forest_edge_count":5},
    three_edge_connected_components:{"groups":["0 1"],"component":[0,0]},
    cactus_decomposition:{"is_cactus":true,"blocks":2,"cycles":["0 2 1 0"],"forest_size":6},
    unicyclic_decomposition:{"cycle":[0,2,1,0],"cycle_edge_ids":[2,1,0],"root":[0,1,2,1,1],"parent":[-1,-1,-1,1,3],"depth":[0,0,0,1,2],"trees":["0","2","1 3 4"]},
    st_numbering:{"order":[0,1,3,2],"rank":[0,1,3,2],"oriented_edges":["0→1","1→2","3→2","0→3"]},
    spqr_tree:{"nodes":2,"tree_edges":1,"kinds":"P S"},
    chordal_graph:{"is_chordal":true,"perfect_elimination_order":[2,1,0],"maximum_clique":[0,1,2],"color":[0,1,2],"chromatic_number":3},
    tree_decomposition_width_2:{"elimination_order":[0,1,2,3],"bags":["0 1 3","1 2 3","2 3","3"],"forest":["0−1","1−2","2−3"]},
    tree_decomposition:{"width":2,"optimal":true,"elimination_order":[0,1,2,3],"bags":["0 1 3","1 2 3","2 3","3"],"forest":["0−1","1−2","2−3"]},
    cograph_canonical_form:{"code":"J(L0;U(L0;L0;))","vertex_order":[1,0,2]},
  };
  assert.deepEqual(Object.keys(results).sort(),[...ids].sort());
  assert.deepEqual(Object.keys(expected).sort(),Object.keys(asCpp).sort());
  for(const mode of modes){
    await load(mode.id);
    state=await current();
    assert.equal(state.mode,mode.id);
    assert.equal(await text("#mode-name"),mode.title);
    assert.equal(await errorsShown(),"",`${mode.id}: error on first example`);
    assert.deepEqual(state.answers,answers[mode.id]||{},`${mode.id} answers`);
    assert.deepEqual(state.result,results[mode.id],`${mode.id} result`);
    if(mode.id in expected){const [got,want]=asCpp[mode.id](state,expected[mode.id]);assert.deepEqual(got,want,`${mode.id} C++ expected`);}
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
  // メニューは連結成分 → 強連結成分と有向グラフ → 橋・関節点・ブロック → 分解と特別なグラフ
  assert.deepEqual(modes.map(m=>m.id),["components","bipartite","eulerian_trail",
    "scc","condensation","two_sat","incremental_scc","dag_reachability","dominator_tree",
    "lowlink","bridges","articulation","block_cut_tree","three_edge_connected_components","cactus_decomposition","unicyclic_decomposition",
    "st_numbering","spqr_tree","chordal_graph","tree_decomposition_width_2","tree_decomposition","cograph_canonical_form"]);

  // ---- C++ の使用例の残り：二部グラフは 0−2 を足すと nullopt（0）、縮約は deduplicate = false で 2 本 -------------------
  await load("bipartite");
  await click("[data-example=\"1\"]");
  assert.ok((await current()).result.color.startsWith("nullopt"));
  await load("condensation");
  await click("[data-example=\"1\"]");
  assert.deepEqual((await current()).result.original_edge,[2,3]);

  // ---- 図：向き・強調した辺・関節点・別の図（縮約 DAG・森・木・bit 行列） -------------------------------------------
  await load("scc");
  await check("[...document.querySelectorAll('#figure .graph path.edge')].every(p=>p.getAttribute('marker-end'))");
  await load("lowlink");
  await check("[...document.querySelectorAll('#figure .graph path.edge')].every(p=>!p.getAttribute('marker-end'))");
  await key("End");
  // DFS 木の 4 本が太線、関節点 1・3 が太枠、橋 #3 の文字
  await check("document.querySelectorAll('#figure .graph path.edge.mark').length===4 && document.querySelectorAll('#figure .graph .node.root').length===2");
  await check("[...document.querySelectorAll('#figure .graph text.edge-label')].some(t=>t.textContent.includes('#3 橋'))");
  await shot("lowlink");
  // 仮に除いて確かめる：辺 #3 を除くと成分は 1 → 2（図解だけの確認）
  await click("[data-example=\"1\"]");
  await key("End");
  state=await current();
  assert.equal(state.result["辺 3 を除いた成分数"],"1 → 2");
  await check("document.querySelectorAll('#figure .graph path.edge.dashed').length===1");
  await load("condensation");
  await key("End");
  await check("document.querySelectorAll('#figure .graph').length===2 && [...document.querySelectorAll('#figure .graph .node text')].some(t=>t.textContent==='C1')");
  await load("block_cut_tree");
  await click("[data-example=\"1\"]");
  await key("End");
  await check("document.querySelectorAll('#figure .graph').length===2 && [...document.querySelectorAll('#figure .graph .node text')].some(t=>t.textContent==='B4')");
  await check("[...document.querySelectorAll('#figure .graph path.edge')].filter(p=>p.getAttribute('d').includes(' C ')).length===1");
  await shot("block-cut");
  await load("eulerian_trail");
  await key("End");
  await check("document.querySelectorAll('#figure .graph path.edge.mark').length===3");
  await load("two_sat");
  await check("[...document.querySelectorAll('#figure .graph .node text')].some(t=>t.textContent==='¬x0')");
  await load("dag_reachability");
  await key("End");
  await check("document.querySelectorAll('#figure .grid2d').length===2");
  await load("spqr_tree");
  await click("[data-example=\"1\"]");
  await key("End");
  await check("['P0','S1','R2'].every(name=>[...document.querySelectorAll('#figure .graph .node text')].some(t=>t.textContent===name))");
  await shot("spqr");
  await load("st_numbering");
  await key("End");
  await check("[...document.querySelectorAll('#figure .graph')].some(g=>g.querySelectorAll('path.edge[marker-end]').length===4)");
  await load("dominator_tree");
  await click("[data-example=\"1\"]");
  await key("End");
  await check("document.querySelectorAll('#figure .graph').length===2");
  await shot("dominator");
  await load("cograph_canonical_form");
  await click("[data-example=\"1\"]");
  await key("End");
  await shot("cograph");

  // ---- 入力の誤り：項目の誤りは図を変えず、操作の誤りは操作列に足さない -------------------------------------------
  await load("st_numbering");
  await set("#field-t",0);await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('違う頂点')");
  await load("chordal_graph");
  await set("#field-edges","0 1\n1 0");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('多重辺')");
  await load("components");
  await set("#field-edges","0 5");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('0〜4')");
  await load("lowlink");
  await set("#field-check","edge");await set("#field-check_id",6);await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('除く辺の番号')");
  await load("two_sat");
  await set("#op-kind","add_clause");await set("#op-arg-0",0);await set("#op-arg-1",2);await set("#op-arg-2",1);await set("#op-arg-3",1);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('0〜1') && Viewer.current.input.ops.length===3");
  await set("#op-kind","force");await set("#op-arg-0",1);await set("#op-arg-1",0);await click("#op-add");
  await set("#op-kind","solve");await click("#op-add");
  assert.equal(await errorsShown(),"");
  state=await current();
  // x0 = true かつ x0 ⇒ x1 なのに x1 = false：充足できない
  assert.deepEqual([state.input.ops.length,state.answers[4]],[5,"nullopt"]);
  await load("incremental_scc");
  await set("#op-kind","add_edge");await set("#op-arg-0",0);await set("#op-arg-1",3);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('0〜2') && Viewer.current.input.ops.length===5");

  // ---- 擬似コード：連結成分・二部グラフ・SCC は、初期状態のほかはどの手順でも行を塗る。最後は return の行（二部でなければ nullopt の行） ----
  const nowLines="[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join()";
  for(const [mode,count,first,last] of [["components",10,"2,3",["10"]],["bipartite",12,"2",["12","6,7"]],["scc",17,"1,2",["17"]]]){
    await load(mode);
    await key("Home");
    await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===${count} && ${nowLines}===''`);
    await check(`(()=>{for(let i=1;i<Viewer.current.steps;i++){document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));if(!document.querySelector('#code li.now'))return false;}return true;})()`);
    await check(`${JSON.stringify(last)}.includes(${nowLines})`);
    await key("Home");
    await key("ArrowRight");
    await check(`${nowLines}==='${first}'`);
  }
  for(const mode of ["condensation","lowlink"]){await load(mode);await check("document.getElementById('code-section').hidden");}

  // ---- 名前で開く -----------------------------------------------------------------------------
  await load("scc");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  await set("#search-input","SPQR");
  await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
  await check("[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#spqr_tree')");
  await evaluate("document.getElementById('search-dialog').close()");

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("lowlink");
  await mobile();
  await check("document.documentElement.scrollWidth<=391");
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`graph_connectivity browser: ${modes.length} modes with every example and step, ${Object.keys(expected).length} C++ expected results, arrows/marked edges/articulation/extra figures, deletion check, pseudo-code lines, input errors, search and 390px layout passed`);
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
