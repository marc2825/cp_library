// 追加パッケージ不要。Chromium と Node.js 22 以降で、グラフの探索・最短路・全域木の図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/graph_basic_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
  for (const mode of moved.MOVED.graph_basic[page]||[]) if (mode in values) expected[moved.renamed(page,mode)]=values[mode];
}
// 画面の結果を C++ の出力の形に直す：[画面の値, 比べる C++ の出力]
const asCpp={
  segment_tree_graph:(state,want)=>[state.result.dist.map(String),want],
  minimum_mean_cycle:(state,want)=>[[state.result.numerator,state.result.denominator,state.result.edge_ids.length].map(String),want],
  xor_minimum_spanning_tree:(state,want)=>[[String(state.result.cost)],want],
  // C++ は操作ごとの cost と最後の selected_edges().size()。画面の結果は最後の cost と選んだ辺
  incremental_msf:(state,want)=>[[state.result.cost,state.result.selected_edges.length].map(String),want.slice(-2)],
  // C++ は解ける例の割り当て 0 -2 -1 と、制約を足すと解けない 1（後者は下で 2 番目の例を開いて確かめる）
  difference_constraints:(state,want)=>[state.result.assignment.map(String),want.slice(0,3)],
  // C++ は全体の負閉路の有無・重み 1 -2 と、頂点 0 から届く負閉路の有無 0（後者は下で始点を変えて確かめる）
  negative_cycle:(state,want)=>[["1",String(state.result.weight)],want.slice(0,2)],
  few_weight_shortest_path:(state,want)=>[state.result.dist.map(String),want],
  shortest_nonzero_path:(state,want)=>[[state.result.distance[2],state.result.edge_ids.length].map(String),want],
  minimum_diameter_spanning_tree:(state,want)=>[[state.result.diameter,state.result.edge_ids.length].map(String),want],
};
const pageUrl=pathToFileURL(path.join(root,"visualizations/graph_basic/index.html")).href;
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
  await load("bfs");
  const modes=await evaluate("Viewer.modes");
  // 旧 graph_basic の 11 件、旧ページから移した 24 件（graph_extensions#boruvka は xor_minimum_spanning_tree に）、新しく足した boruvka。
  // b_21_25#manhattan_mst は b_7_11 から移した manhattan_mst と同じ図解なので、移した先の数で数える
  const movedCount=new Set(Object.entries(moved.MOVED.graph_basic).flatMap(([page,list])=>list.map(mode=>moved.renamed(page,mode)))).size;
  assert.equal(modes.length,11+movedCount+1);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const [page,list] of Object.entries(moved.MOVED.graph_basic)) for(const mode of list) assert.ok(ids.has(moved.renamed(page,mode)),`moved mode missing: ${page}#${mode}`);
  for(const mode of ["bfs","dfs","zero-one","dijkstra","bellman","floyd","topological","cycle","kruskal","prim","path"]) assert.ok(ids.has(mode),`old graph_basic mode missing: ${mode}`);
  // 最初の例（docs/graph_basic/*.md の C++ の使用例と同じ入力）の答えと結果。計算は graph_basic_model_test.js・
  // graph_basic_variants_model_test.js が C++ の出力・素朴な実装と比べる。ここは画面へのつなぎを確かめる
  const answers={functional_graph:{0:1,1:2}, incremental_msf:{0:"selected",1:"selected",2:"selected（removed = 0）",3:"selected"}, segment_tree_graph:{0:0,1:1,2:2}};
  const results={
    bfs:{"dist":[0,1,1],"vertex_path":[0,2],"edge_path":[2]},
    dfs:{"preorder":[0,1,2,3,4],"postorder":[2,1,0,4,3],"vertex_path":[0,1,2],"edge_path":[0,1]},
    cycle:{"vertices":[0,1],"edges":[0,1]},
    topological:{"order":[0,1,2]},
    complement_bfs:{"dist":[0,2,1,1],"parent":[-1,3,0,0]},
    functional_graph:{"component_count":1,"cycles":["1 → 2"],"depth":[1,0,0,1]},
    "zero-one":{"dist":[0,0,0],"vertex_path":[0,2,1],"edge_path":[1,2]},
    dijkstra:{"dist":[0,3,2,5],"vertex_path":[0,2,1,3],"edge_path":[1,2,3]},
    radix_heap_dijkstra:{"dist":[0,7,10],"vertex_path":[0,1,2],"edge_path":[0,1]},
    dial_shortest_path:{"dist":[0,7,10],"vertex_path":[0,1,2],"edge_path":[0,1]},
    few_weight_shortest_path:{"dist":[0,2,4],"vertex_path":[0,1,2],"edge_path":[0,1]},
    bellman:{"dist":[0,"−∞","−∞","∞"],"vertex_path":"空","edge_path":"空"},
    dag_shortest_path:{"dist":[0,-2,1],"vertex_path":[0,1,2],"edge_path":[0,1]},
    path:{"dist":[0,2,"∞"],"vertex_path":[0,1],"edge_path":[1]},
    floyd:{"dist[0]":[0,4,2],"vertex_path":[0,1,2],"edge_path":[0,1]},
    johnson:{"h":[0,-2,0],"dist":[[0,-2,1],["∞",0,3],["∞","∞",0]]},
    negative_cycle:{"cycle":"2 → 3 → 2","edge_ids":[1,2],"weight":-2},
    difference_constraints:{"feasible":true,"assignment":[0,-2,-1]},
    minimum_mean_cycle:{"numerator":-1,"denominator":3,"vertices":"0 → 1 → 2 → 0","edge_ids":[0,1,2]},
    k_shortest_paths:{"paths":["3: 0→1→3（辺 0,1）","4: 0→2→3（辺 2,3）"]},
    k_shortest_walks:{"costs":[2,3,4],"walks":["2: 0→1","3: 0→1→1","4: 0→1→1→1"]},
    shortest_directed_cycle:{"cost":9,"vertices":"0 → 1 → 2 → 0","edge_ids":[0,1,2]},
    shortest_undirected_cycle:{"cost":9,"vertices":"0 − 2 − 1 − 0","edge_ids":[2,1,0]},
    shortest_nonzero_path:{"distance":[null,1,5],"path":"0 − 2","edge_ids":[2]},
    kruskal:{"cost":3,"edges":[1,2],"component_count":2},
    prim:{"cost":3,"edges":[1,2],"component_count":2},
    boruvka:{"cost":7,"components":1,"edges":["0−2（1、#2）","1−2（4、#1）","2−3（2、#3）"]},
    xor_minimum_spanning_tree:{"cost":6,"components":1,"edges":["0−1（1）","2−3（1）","0−2（4）"]},
    incremental_msf:{"cost":7,"components":1,"selected_edges":[1,2,3]},
    directed_mst:{"cost":6,"parent":[0,0,1],"parent_edge":[-1,0,2]},
    manhattan_mst:{"cost":5,"edges":["P1−P0（2）","P2−P1（3）"],"component_count":1},
    mst_sensitivity:{"cost":3,"forced_cost":[3,3,5],"forbidden_cost":[6,5,3],"replacement_edge":[2,2,-1],"removed_edge":[-1,-1,1],"different":"cost 5（#2 を入れて #1 を外す）","strictly_larger":"cost 5（#2 を入れて #1 を外す）"},
    second_best_mst:{"cost":5,"edges":[0,2],"component_count":1},
    minimum_diameter_spanning_tree:{"diameter":2,"radius_twice":2,"offset_twice":0,"center_vertex":0,"center_edge":-1,"edge_ids":[0,2]},
    csr_graph:{"edge_count":3,"arc_count":6,"offsets":[0,2,6,6],"arcs":["0/2 2/5","0/0 1/4 1/3 2/1","空"]},
    segment_tree_graph:{"vertex_count":11,"edge_count":18,"dist":[0,2,2,4]},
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
  // メニューは探索 → 単一始点の最短路 → 全点対・負閉路 → k 本・閉路・非零 → 全域木 → グラフの持ち方
  assert.deepEqual(modes.map(m=>m.id),["bfs","dfs","cycle","topological","complement_bfs","functional_graph",
    "zero-one","dijkstra","radix_heap_dijkstra","dial_shortest_path","few_weight_shortest_path","bellman","dag_shortest_path","path",
    "floyd","johnson","negative_cycle","difference_constraints","minimum_mean_cycle",
    "k_shortest_paths","k_shortest_walks","shortest_directed_cycle","shortest_undirected_cycle","shortest_nonzero_path",
    "kruskal","prim","boruvka","xor_minimum_spanning_tree","incremental_msf","directed_mst","manhattan_mst","mst_sensitivity","second_best_mst","minimum_diameter_spanning_tree",
    "csr_graph","segment_tree_graph"]);

  // ---- C++ の使用例の残り：頂点 0 から届く負閉路はない（1 -2 0 の 0）、制約を足すと解けない（0 -2 -1 / 1 の 1） ------------
  await load("negative_cycle");
  await set("#field-source",0);await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  state=await current();
  assert.ok(state.result.cycle.startsWith("nullopt") && expected.negative_cycle[2]==="0");
  await load("difference_constraints");
  await click("[data-example=\"1\"]");
  state=await current();
  assert.ok(state.result.feasible===false && expected.difference_constraints[3]==="1");

  // ---- グラフの図：向き・自己ループ・多重辺の数・強調した辺 -------------------------------------------------------
  await load("dijkstra");
  await check("[...document.querySelectorAll('#figure .graph path.edge')].every(p=>p.getAttribute('marker-end'))");
  await load("kruskal");
  await check("[...document.querySelectorAll('#figure .graph path.edge')].every(p=>!p.getAttribute('marker-end'))");
  await key("End");
  await check("document.querySelectorAll('#figure .graph path.edge.mark').length===2");
  // CSR の使用例：無向の自己ループ 1 本（頂点の外側の輪）と、0−1 の 2 本（数は真ん中に 1 行ずつ重ねる）
  await load("csr_graph");
  await check("[...document.querySelectorAll('#figure .graph path.edge')].filter(p=>p.getAttribute('d').includes(' C ')).length===1");
  await check("[...document.querySelectorAll('#figure .graph text.edge-label')].some(t=>t.querySelectorAll('tspan').length===2)");
  await shot("csr");
  await load("k_shortest_walks");
  await key("End");
  await check("document.querySelectorAll('#figure .graph path.edge.now').length>0");
  await load("mst_sensitivity");
  await key("End");
  await check("document.querySelectorAll('#figure .graph path.edge.mark').length>0");
  await shot("sensitivity");
  // Manhattan：スイープで選んだ候補の辺を平面に線分で描く
  await load("manhattan_mst");
  await key("End");
  await check("document.querySelectorAll('#figure .plane line.seg').length>0 && document.querySelectorAll('#figure .plane .pt').length===3");
  await shot("manhattan");
  // 線分木の節点は灰色の帯（変わった値の色ではない）
  await load("segment_tree_graph");
  await check("document.querySelectorAll('#figure .bars .bar.plain').length>0");
  await key("End");
  await shot("segment-tree");
  await load("floyd");
  await key("End");
  await check("document.querySelector('#figure table')!==null");

  // ---- 入力の誤り：項目の誤りは図を変えず、操作の誤りは操作列に足さない -------------------------------------------
  await load("dijkstra");
  await set("#field-edges","0 1 -1");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('重み')");
  await load("bfs");
  await set("#field-edges","0 3");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('0〜2')");
  await load("k_shortest_paths");
  await set("#field-k",9);await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('0〜8')");
  await load("xor_minimum_spanning_tree");
  await set("#field-values","1 256");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('0〜255')");
  await load("incremental_msf");
  await set("#op-kind","add_edge");await set("#op-arg-0",0);await set("#op-arg-1",4);await set("#op-arg-2",1);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('0〜3') && Viewer.current.input.ops.length===4");
  await set("#op-arg-1",3);await set("#op-arg-2",-1);await click("#op-add");
  assert.equal(await errorsShown(),"");
  state=await current();
  assert.deepEqual([state.input.ops.length,state.answers[4],state.result.cost],[5,"selected（removed = 3）",4]);
  await load("segment_tree_graph");
  await set("#op-kind","add_point_to_range");await set("#op-arg-0",0);await set("#op-arg-1",3);await set("#op-arg-2",1);await set("#op-arg-3",1);await click("#op-add");
  await check("document.getElementById('add-error').textContent.length>0 && Viewer.current.input.ops.length===3");
  await load("functional_graph");
  await set("#op-kind","jump");await set("#op-arg-0",0);await set("#op-arg-1","18446744073709551616");await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('2^64') && Viewer.current.input.ops.length===2");
  await set("#op-arg-1","18446744073709551615");await click("#op-add");
  assert.equal(await errorsShown(),"");
  state=await current();
  // 0 → 1 → 2 → 1 → …：1 回目で閉路 {1, 2} に入り、残り 2^64 − 2 回は偶数なので 1
  assert.equal(state.answers[2],1);

  // ---- 擬似コード：中心の 10 件は手順の行を塗る（行の対応そのものは model test で確かめる）。移してきた図解には欄を出さない ----
  const nowLines="[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join()";
  const seek=async re=>{for(let i=0;i<300;++i){if(await evaluate(`${re}.test(document.getElementById('step-title').textContent)`))return;await key("ArrowRight");}throw new Error(`no step ${re}`);};
  for(const [mode,count,relax,last] of [["bfs",9,"6,7,8","9"],["zero-one",12,null,"12"],["dijkstra",11,"8,9,10","11"]]){
    await load(mode);
    await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===${count} && ${nowLines}===''`);
    await key("ArrowRight");
    await check(`${nowLines}==='1'`);
    await seek("/緩和する/");
    // 0-1 BFS は重み 0 の辺を先頭（10 行目）、重み 1 の辺を末尾（11 行目）へ積む
    await check(relax?`${nowLines}==='${relax}'`:`${nowLines}===(document.getElementById('step-detail').textContent.includes('先頭へ')?'8,9,10':'8,9,11')`);
    await key("End");
    await check(`${nowLines}==='${last}'`);
  }
  await load("dijkstra");
  await click('[data-example="1"]');
  await seek("/^古い候補/");
  await check(`${nowLines}==='4'`);
  // DFS からあとの 7 件も、初期状態のほかはどの手順でも行を塗る。最後の手順は経路の復元か return の行（閉路の検出は閉路を返す行）
  for(const [mode,count,first,last] of [["dfs",14,"3,4","14"],["cycle",17,"3","9,15,16"],["topological",10,"1,2","10"],["bellman",16,"2,3","16"],["floyd",15,"1,2,3","15"],["kruskal",8,"1,2","8"],["prim",12,"3,4","12"]]){
    await load(mode);
    await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===${count} && ${nowLines}===''`);
    await key("ArrowRight");
    await check(`${nowLines}==='${first}'`);
    await check(`(()=>{for(let i=1;i<Viewer.current.steps;i++){if(!document.querySelector('#code li.now'))return false;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));}return true;})()`);
    await key("End");
    await check(`${nowLines}==='${last}'`);
  }
  await load("dial_shortest_path");
  await check("document.getElementById('code-section').hidden");

  // ---- 名前で開く（名前の変わった graph_extensions#boruvka も） -----------------------------------------
  await load("bfs");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  await set("#search-input","Manhattan");
  await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
  await check("[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#manhattan_mst')");
  await evaluate("document.getElementById('search-dialog').close()");

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("dijkstra");
  await mobile();
  await check("document.documentElement.scrollWidth<=391");
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`graph_basic browser: ${modes.length} modes with every example and step, ${Object.keys(expected).length} C++ expected results, arrows/self-loops/stacked labels/marked edges, plane segments, segment-tree bars, pseudo-code lines of the 10 core modes, input errors, search and 390px layout passed`);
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
