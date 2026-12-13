// 追加パッケージ不要。Chromium と Node.js 22 以降で、フロー・マッチングの図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/graph_flow_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
  for (const mode of moved.MOVED.graph_flow[page]||[]) if (mode in values) expected[mode]=values[mode];
}
// 画面の結果を C++ の出力の形に直す：[画面の値, 比べる C++ の出力]
const count=text=>(text==="なし"?0:String(text).split(", ").length);
const asCpp={
  gomory_hu_tree:(state,want)=>[state.result.edges.map(e=>e[2]).sort((a,b)=>a-b).map(String),want],
  bipartite_vertex_cover:(state,want)=>[[state.result.cardinality,count(state.result.left_cover)+count(state.result.right_cover),count(state.result.left_independent)+count(state.result.right_independent)].map(String),want],
  rank_maximal_matching:(state,want)=>[state.result.profile.map(String),want],
  cost_scaling_b_flow:(state,want)=>[[state.result.cost,state.result.flow[0]].map(String),want],
  dynamic_unit_flow:(state,want)=>[[state.answers[2],state.answers[3],state.answers[5]].map(String),want],
  general_weighted_matching:(state,want)=>[[state.result.weight,state.result.edges].map(String),want],
};
const pageUrl=pathToFileURL(path.join(root,"visualizations/graph_flow/index.html")).href;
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
  await load("dinic");
  const modes=await evaluate("Viewer.modes");
  // 旧 graph_flow の 3 件と、旧ページから移した 15 件
  const movedCount=Object.values(moved.MOVED.graph_flow).flat().length;
  assert.equal(modes.length,3+movedCount);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const [page,list] of Object.entries(moved.MOVED.graph_flow)) for(const mode of list) assert.ok(ids.has(mode),`moved mode missing: ${page}#${mode}`);
  for(const mode of ["dinic","cut","matching"]) assert.ok(ids.has(mode),`old graph_flow mode missing: ${mode}`);
  // 最初の例（docs/graph_flow/*.md の C++ の使用例と同じ入力）の答えと結果。計算は graph_flow_model_test.js・
  // graph_flow_variants_model_test.js が C++ の出力・素朴な実装と比べる。ここは画面へのつなぎを確かめる
  const answers={dynamic_unit_flow:{0:0,1:1,2:1,3:0,4:2,5:1}, project_selection:{3:"-5 11"}};
  const results={
    dinic:{"max_flow":1,"flow":[1,1],"note":"limit で止めた（終点にまだ届く）"},
    push_relabel:{"value":4,"flow":[3,3,1],"source_side":"110"},
    dynamic_unit_flow:{"value":1,"edges":3,"enabled":"011"},
    cut:{"value":3,"capacity":3,"source_side":"0, 1","cut_edges":[1]},
    stoer_wagner:{"cost":3,"side":"010"},
    gomory_hu_tree:{"tree":["1−2: 5","2−0: 6"],"edges":[[1,2,5],[2,0,6]]},
    project_selection:{"size":2,"answer":"-5 11"},
    matching:{"cardinality":2,"pairs":["L0−R1","L1−R0"]},
    bipartite_vertex_cover:{"cardinality":2,"left_cover":"2","right_cover":"0","left_independent":"0, 1","right_independent":"1, 2"},
    dulmage_mendelsohn:{"cardinality":2,"component":[1,2,1,2],"blocks":["0: 空","1: L0 R0","2: L1 R1","3: 空"],"allowed_edge":"101"},
    bipartite_edge_coloring:{"color_count":2,"color":[1,0,0,1]},
    maximum_weight_bipartite_matching:{"weight":15,"pairs":["L0−R1","L1−R0"]},
    rank_maximal_matching:{"profile":[1,0],"ranks":[1,2],"left_match":[0,-1],"edge_ids":[0]},
    general_weighted_matching:{"weight":7,"edges":1,"mate":[-1,2,1]},
    min_cost_b_flow:{"cost":-8,"flow":[2],"potential":[4,0]},
    min_cost_circulation:{"cost":-6,"flow":[2,2],"potential":[4,0]},
    cost_scaling_b_flow:{"cost":-8,"flow":[2],"potential":[-4,-8]},
    lower_bound_flow:{"value":5,"flow":[3,3,2]},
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
  // メニューは 最大流 → カット → マッチング・被覆 → 費用・下限つきの流れ
  assert.deepEqual(modes.map(m=>m.id),["dinic","push_relabel","dynamic_unit_flow",
    "cut","stoer_wagner","gomory_hu_tree","project_selection",
    "matching","bipartite_vertex_cover","dulmage_mendelsohn","bipartite_edge_coloring","maximum_weight_bipartite_matching","rank_maximal_matching","general_weighted_matching",
    "min_cost_b_flow","min_cost_circulation","cost_scaling_b_flow","lower_bound_flow"]);

  // ---- 図：フロー網の列（始点が左端・終点が右端）・流量 / 容量・カット・二部グラフの左右・花 ----------------------------
  const nodeX=label=>`(()=>{const g=[...document.querySelectorAll('#figure .graph')][0];const node=[...g.querySelectorAll('.node')].find(n=>n.querySelector('text').textContent===${JSON.stringify(label)});const r=node.querySelector('rect');return Number(r.getAttribute('x'))+Number(r.getAttribute('width'))/2;})()`;
  await load("dinic");
  await click("[data-example=\"1\"]");
  const xs=[];for(const label of ["0 (s)","1","3","5 (t)"]) xs.push(await evaluate(nodeX(label)));
  assert.ok(xs[0]<xs[1] && xs[1]<xs[2] && xs[2]<xs[3],`flow network columns ${xs}`);
  await check("[...document.querySelectorAll('#figure .graph path.edge')].every(p=>p.getAttribute('marker-end'))");
  await key("End");
  // 流れている 6 本が太線、文字は 流量 / 容量
  await check("document.querySelectorAll('#figure .graph path.edge.mark').length===6 && [...document.querySelectorAll('#figure .graph text.edge-label')].some(t=>t.textContent==='1/1')");
  await shot("dinic");
  await load("cut");
  await key("End");
  // S = {0, 1} が太枠、S → T の辺 #1 を強調
  await check("document.querySelectorAll('#figure .graph .node.root').length===2 && document.querySelectorAll('#figure .graph path.edge.now').length===1");
  await load("matching");
  await click("[data-example=\"1\"]");
  assert.ok(await evaluate(nodeX("L0"))<await evaluate(nodeX("R0")),"bipartite columns");
  await key("End");
  await check("document.querySelectorAll('#figure .graph path.edge.mark').length===3");
  await shot("matching");
  await load("general_weighted_matching");
  await click("[data-example=\"1\"]");
  // 花 B1 を作る手順：B1 の印と花の表。最後は 2 本の組
  await evaluate("(()=>{for(let i=0;i<Viewer.current.steps&&!document.getElementById('step-title').textContent.startsWith('花 B1 を作る');i++)document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true}));})()");
  await check("document.getElementById('step-title').textContent.startsWith('花 B1 を作る')");
  await check("[...document.querySelectorAll('#figure .graph text.sub')].some(t=>t.textContent==='B1') && document.getElementById('figure').textContent.includes('部分（閉路の順）')");
  await shot("blossom");
  await key("End");
  await check("document.querySelectorAll('#figure .graph path.edge.mark').length===2");
  await load("project_selection");
  await key("End");
  await check("[...document.querySelectorAll('#figure .graph .node text')].some(t=>t.textContent.includes('S*'))");
  await shot("project-selection");
  await load("stoer_wagner");
  await key("End");
  await check("document.querySelectorAll('#figure .graph .node.root').length===1");
  await load("min_cost_b_flow");
  await click("[data-example=\"1\"]");
  await key("End");
  await shot("min-cost-b-flow");
  await load("bipartite_edge_coloring");
  await click("[data-example=\"1\"]");
  await key("End");
  await shot("edge-coloring");

  // ---- 入力の誤り：項目の誤りは図を変えず、操作の誤りは操作列に足さない -------------------------------------------
  await load("dinic");
  await set("#field-sink",0);await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('別の頂点')");
  await load("push_relabel");
  await set("#field-edges","0 1 -1");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('0 以上')");
  await load("min_cost_b_flow");
  await set("#field-balance","1");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('頂点の数')");
  await load("lower_bound_flow");
  await set("#field-method","feasible_circulation");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  // 使用例の辺には閉路がないので、循環は下限 1 を満たせない
  assert.deepEqual((await current()).result,{"result":"nullopt"});
  await load("project_selection");
  await set("#op-kind","add_penalty");await set("#op-arg-0",0);await set("#op-arg-1",1);await set("#op-arg-2",-1);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('罰金は 0 以上') && Viewer.current.input.ops.length===4");
  await set("#op-kind","force");await set("#op-arg-0",1);await set("#op-arg-1",0);await click("#op-add");
  await set("#op-kind","solve");await click("#op-add");
  assert.equal(await errorsShown(),"");
  state=await current();
  // x0 を選ぶなら x1 も選ぶのに x1 = false：x0 も選べず、費用は x1 = false の 0
  assert.deepEqual([state.input.ops.length,state.answers[5]],[6,"0 00"]);
  await load("dynamic_unit_flow");
  await set("#op-kind","set_enabled");await set("#op-arg-0",9);await set("#op-arg-1",1);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('辺の番号') && Viewer.current.input.ops.length===6");

  // ---- 擬似コード：Dinic は最初の手順と、最小カットを調べる手順・流量上限で止まる手順のほかで行を塗る。最小カット・マッチングには付けない ----
  const nowLines="[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join()";
  await load("dinic");
  await key("Home");
  await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===17`);
  await check(`(()=>{for(let i=0;i<Viewer.current.steps;i++){if(i)document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));
    const title=document.getElementById('step-title').textContent,lit=!!document.querySelector('#code li.now');
    if(lit===/^(残余ネットワークを用意|残余辺で始点側|最大流と最小カットが確定|流量上限で停止|.+ を始点側へ)/.test(title))return false;}return true;})()`);
  // 最初の例は流量上限で止まる。最後の手順は塗らず、そこから戻って最初に塗られるのは流して total を足す 9・16 行目
  await key("End");
  await check(`${nowLines}===''`);
  await check(`(()=>{for(let i=0;i<Viewer.current.steps&&!document.querySelector('#code li.now');i++)document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowLeft',bubbles:true,cancelable:true}));return ${nowLines}==='9,16';})()`);
  for(const mode of ["cut","matching"]){await load(mode);await check("document.getElementById('code-section').hidden");}

  // ---- 名前で開く -----------------------------------------------------------------------------
  await load("dinic");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  await set("#search-input","Blossom");
  await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
  await check("[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#general_weighted_matching')");
  await evaluate("document.getElementById('search-dialog').close()");

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("dinic");
  await mobile();
  await check("document.documentElement.scrollWidth<=391");
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`graph_flow browser: ${modes.length} modes with every example and step, ${Object.keys(expected).length} C++ expected results, flow-network columns/flow labels/cuts/bipartite sides/blossoms, input errors, search and 390px layout passed`);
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
