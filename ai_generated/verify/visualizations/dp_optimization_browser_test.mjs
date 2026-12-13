// 追加パッケージ不要。Chromium と Node.js 22 以降で、動的計画法・DP最適化の図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/dp_optimization_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
const renamed=(page,mode)=>moved.RENAMED[page]?.[mode]||mode;
// 旧 dp_extensions の C++ の使用例の出力（C++ のブリッジが書く visualization_expected.json）。新しいページの最初の例は C++ の使用例と同じ入力。
const expected=JSON.parse(fs.readFileSync(path.join(root,"verify/dp_extensions/visualization_expected.json"),"utf8"));
// 画面の結果を C++ の使用例が出力する値に直す。2 つ目の値が別の入力のときは、2 つ目の例（data-example="1"）に切り替えて読む
const list=text=>JSON.parse(String(text).replaceAll(" ",""));
const second=async({click,current})=>{await click("[data-example=\"1\"]");return (await current()).result;};
const path3=state=>[state.result.cost,...list(state.result.states)];
const matrix=text=>String(text).split(" / ").map(row=>row.split(" "));
const asCpp={
  frontier_dp:async(state,api)=>[state.result.count,(await second(api)).count],
  bit_parallel_lcs:async state=>[state.result.length],
  myers_edit_distance:async state=>[state.result.distance],
  exact_cover:async(state,api)=>[state.result.count,...list((await second(api)).solution)],
  a_star:async state=>path3(state),
  ida_star:async state=>path3(state),
  bidirectional_search:async state=>path3(state),
  sat_solver:async(state,api)=>[state.result.satisfiable==="true"?1:0,(await second(api)).satisfiable==="true"?1:0],
  knapsack_reconstruction:async(state,api)=>[state.result.best_value,...list(state.result.counts),...list((await second(api)).restore)],
  // lis_count の length・count、lcs_alignment_count の length・count、zero_one_knapsack_count の best()
  optimal_solution_count:async(state,api)=>{const lcs=await second(api);await api.click("[data-example=\"2\"]");const knap=(await api.current()).result;return [state.result.length,state.result.count,lcs.length,lcs.count,knap.value,knap.count];},
  monge_matrix_product:async state=>matrix(state.result.value).flat(),
  weighted_slope_trick:async state=>[state.answers[4],...list(state.answers[5]),state.answers[6]],
  // all_product()[0][1]（set の前と後）と restore(0, 2, 0, 1) の状態列
  dynamic_finite_state_dp:async state=>[matrix(state.answers[0])[0][1],matrix(state.answers[2])[0][1],...state.answers[3].split(": ")[1].split(" ")],
  small_weight_knapsack:async state=>[state.result.best_value],
};
const pageUrl=pathToFileURL(path.join(root,"visualizations/dp_optimization/index.html")).href;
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
  // 描けなかった手順があれば「手順の番号: 図の文字」を返す
  const walkExpression=`(()=>{for(let i=0;i<Viewer.current.steps;i++){const figure=document.getElementById('figure');if(figure.textContent.includes('図を描けませんでした')||!figure.childElementCount)return i+': '+figure.textContent.slice(0,300);document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true}));}return '';})()`;
  const walk=async label=>assert.equal(await evaluate(walkExpression),"",`${label}: figure`);
  await desktop();
  await load("lis");
  const modes=await evaluate("Viewer.modes");
  // 旧 dp_optimization の 12 件と、旧ページから移した 30 件（b_12_15 の min_plus_convolution と advanced の minplus は同じ 1 件にまとめた）
  const redirects=Object.entries(moved.MOVED.dp_optimization).flatMap(([page,list])=>list.map(mode=>[page,mode,renamed(page,mode)]));
  const movedIds=new Set(redirects.map(([,,mode])=>mode));
  assert.equal(redirects.length,31);
  assert.equal(movedIds.size,30);
  assert.equal(modes.length,12+movedIds.size);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const [page,mode,id] of redirects) assert.ok(ids.has(id),`moved mode missing: ${page}#${mode}`);
  for(const mode of ["lis","lcs","edit","zero-one","unbounded","bounded","bitset","interval","digit","subset","rectangle","grid"]) assert.ok(ids.has(mode),`old dp_optimization mode missing: ${mode}`);
  // 最初の例（docs/dp_optimization/*.md の C++ の使用例と同じ入力）の答えと結果。計算は dp_optimization_model_test.js・
  // dp_optimization_variants_model_test.js が C++ の出力・素朴な実装と比べる。ここは画面へのつなぎを確かめる
  const answers={
    "li_chao_tree":{"3": 1, "4": -7, "5": 2},
    "slope_trick":{"3": 4, "4": "[0, 7]"},
    "weighted_slope_trick":{"4": 8, "5": "[-7, -4]", "6": 12},
    "dynamic_finite_state_dp":{"0": "1 0 / 3 2", "2": "3 2 / 3 2", "3": "2: 0 0 1"}
  };
  const results={
    "lis":{"result": 3, "detail": "indices: 1, 3, 4 / values: 1, 2, 4"},
    "lcs":{"result": 3, "detail": "ace"},
    "edit":{"result": 3, "detail": "Replace → Keep → Keep → Keep → Replace → Keep → Insert"},
    "bit_parallel_lcs":{"length": 4},
    "myers_edit_distance":{"distance": 3},
    "optimal_solution_count":{"length": 3, "count": 2},
    "zero-one":{"result": 9},
    "unbounded":{"result": 10},
    "bounded":{"result": 10},
    "bitset":{"result": 7, "detail": "0, 3, 5, 6, 8, 9, 11"},
    "knapsack_reconstruction":{"best_value": 12, "best_weight": 5, "counts": "[1, 1, 1, 0]"},
    "small_weight_knapsack":{"best_value": 18},
    "branch_bound_knapsack":{"value": 9, "weight": 5, "items": "[2]", "visited_nodes": 5},
    "interval":{"result": 90, "detail": "[0,1)+[1,2) → [0,2)+[2,3)"},
    "digit":{"result": 333},
    "subset":{"result": 6, "detail": "0 → 1 → 2 → 0"},
    "rectangle":{"result": 8, "detail": "[2,4) / height 4"},
    "grid":{"result": 4, "detail": "[0,2) × [0,2)"},
    "knuth_optimization":{"value": 90, "merge_order": "(0, 1, 2) (0, 2, 3)"},
    "divide_conquer_dp":{"value": 18, "partitions": "0:2 2:3"},
    "monotone_minima":{"answer": "[0, 1, 2, 3]"},
    "smawk":{"answer": "[0, 1, 2, 3]"},
    "larsch":{"argmin": "[0, 1, 2]", "evaluations": 6},
    "monge_shortest_path":{"distance": 4, "path": "[0, 1, 2, 3, 4]"},
    "monge_shortest_path_k_edges":{"cost": 13, "vertices": "[0, 2, 5]"},
    "monge_matrix_product":{"value": "0 1 2 / 1 0 1", "argmin": "0 0 2 / 1 1 1"},
    "min_plus_convolution":{"c": "[3, 0, 1, 4, 8]"},
    "aliens_trick":{"value": 1, "penalty": 3, "relaxed": "7（count 2）"},
    "convex_hull_trick_dp":{"dp": "[0, 410, 110]", "last": 110},
    "li_chao_tree":{"coordinates": "[0, 1, 2, 3]"},
    "li_chao_dp":{"dp": "[0, 410, 110]", "last": 110},
    "slope_trick":{"minimum": 4, "argmin": "[0, 7]"},
    "weighted_slope_trick":{"minimum": 8, "argmin": "[-7, -4]"},
    "dynamic_finite_state_dp":{"all_product": "3 2 / 3 2"},
    "online_offline_dp":{"dp": "[1, 1, 2, 4, 8]", "last": 8},
    "four_russians":{"c": "11 / 10"},
    "frontier_dp":{"count": 1},
    "exact_cover":{"count": 2},
    "sat_solver":{"satisfiable": "true", "assignment": "[1, 1, 1]"},
    "a_star":{"cost": 12, "states": "[0, 2, 1, 3]", "actions": "[1, 3, 2]", "expanded": 4},
    "ida_star":{"cost": 12, "states": "[0, 2, 1, 3]", "actions": "[1, 3, 2]", "expanded": 7},
    "bidirectional_search":{"cost": 3, "states": "[0, 1, 3, 4]", "actions": "[0, 2, 4]", "expanded": 3}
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
    await check("document.getElementById('prev').disabled");
    // すべての手順で図を描ける（描画の例外は「図を描けませんでした」になる）
    await walk(mode.id);
    await key("Home");
    await key("End");
    await check("Viewer.current.position===Viewer.current.steps-1 && document.getElementById('next').disabled");
    await check("document.getElementById('step-title').textContent.length>0");
    await check("!document.getElementById('results-section').hidden");
    await checkLinks();
    if(mode.id in expected){const got=await asCpp[mode.id](state,{set,click,current,evaluate});assert.equal(await errorsShown(),"");assert.deepEqual(got.map(String),expected[mode.id],`${mode.id} C++ expected`);await load(mode.id);}
    for(let i=1;i<mode.examples;++i){
      await click(`[data-example="${i}"]`);
      assert.equal(await errorsShown(),"",`${mode.id}: example ${i}`);
      await check(`Viewer.current.steps>0 && document.querySelector('[data-example="${i}"]').getAttribute('aria-pressed')==='true'`);
      await walk(`${mode.id} example ${i}`);
    }
    await mobile();
    // 最後の手順と最初の手順（C++ の名前など長い題）で、横にはみ出さない
    for(const where of ["End","Home"]){
      await key(where);
      assert.equal(await evaluate("window.innerWidth===390 && document.documentElement.scrollWidth<=391"),true,`${mode.id} ${where}: 390px ${await evaluate(overflow)}`);
    }
    await desktop();
  }
  // メニューは 列の DP → ナップサック → 区間・桁・部分集合・長方形 → Monge・単調性 → 直線・凸関数 → 行列・畳み込み → 状態空間の探索
  assert.deepEqual(modes.map(m=>m.id),["lis","lcs","edit","bit_parallel_lcs","myers_edit_distance","optimal_solution_count",
    "zero-one","unbounded","bounded","bitset","knapsack_reconstruction","small_weight_knapsack","branch_bound_knapsack",
    "interval","digit","subset","rectangle","grid","knuth_optimization",
    "divide_conquer_dp","monotone_minima","smawk","larsch","monge_shortest_path","monge_shortest_path_k_edges","monge_matrix_product","min_plus_convolution","aliens_trick",
    "convex_hull_trick_dp","li_chao_tree","li_chao_dp","slope_trick","weighted_slope_trick",
    "dynamic_finite_state_dp","online_offline_dp","four_russians",
    "frontier_dp","exact_cover","sat_solver","a_star","ida_star","bidirectional_search"]);

  // ---- 図：DP の表・帯・段・グラフ・詳細の表 ----------------------------------------------------------
  // どこかの手順でその要素が図に出る
  const seen=selector=>check(`(()=>{let seen=false;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'Home',bubbles:true}));for(let i=0;i<Viewer.current.steps;i++){if(document.querySelector(${JSON.stringify(selector)}))seen=true;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true}));}return seen;})()`);
  await load("lcs");
  await key("End");
  await check("!!document.querySelector('#figure .grid2d') && document.getElementById('details').textContent.length>0");
  await shot("lcs");
  await load("lis");
  await key("End");
  await check("!!document.querySelector('#figure .strip') && document.getElementById('details').textContent.includes('前の添字')");
  await load("bounded");
  await seen("#figure table.data");
  await key("End");
  await shot("bounded");
  await load("li_chao_tree");
  await seen("#figure .levels");
  await key("End");
  await shot("li-chao");
  await load("dynamic_finite_state_dp");
  await seen("#figure .levels");
  await load("a_star");
  await seen("#figure .graph path.edge");
  await key("End");
  await shot("a-star");
  await load("slope_trick");
  await key("End");
  await shot("slope-trick");
  await load("four_russians");
  await seen("#figure .grid2d");
  await key("End");
  await shot("four-russians");

  // ---- 入力を変える：項目を直すと図と結果が新しい入力になる ---------------------------------------------
  await load("lcs");
  await set("#field-a","");await set("#field-b","abc");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.equal((await current()).result.result,0);
  await load("zero-one");
  await set("#field-items","2 3");await set("#field-capacity",4);await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.equal((await current()).result.result,3);
  await load("rectangle");
  await set("#field-a","2 1 2");await click("#apply-fields");
  assert.deepEqual((await current()).result,{result:3,detail:"[0,3) / height 1"});
  await load("dynamic_finite_state_dp");
  await set("#field-transitions","0 3 / 2 1\n1,0/4,2");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.equal((await current()).result.all_product,"3 2 / 3 2");

  // ---- 入力の誤り：項目の誤りは図を変えず、C++ が止まる入力はその理由を出す ---------------------------------------
  await load("lis");
  await set("#field-a","1 x");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('数ではありません')");
  await load("lcs");
  await set("#field-a","あ");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('ASCII')");
  await load("branch_bound_knapsack");
  await set("#field-capacity",-1);await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('invalid_argument')");
  await load("li_chao_tree");
  await set("#field-xs","0 1");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('out_of_range')");
  await load("a_star");
  await set("#field-h","0 0 11 5");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('invalid_argument')");
  // 誤りを直すと消え、図は新しい入力になる
  await set("#field-h","0 0 1 0");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.equal((await current()).result.cost,12);

  // ---- 擬似コード：LIS・LCS・編集距離・ナップサック 3 種は「品物 i が完了」のほかで行を塗る。ほかの図解には付けない ----
  const nowLines="[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join()";
  for(const [mode,count,first,last] of [["lis",12,"1","12"],["lcs",13,"1","13"],["edit",16,"1","16"],["zero-one",7,"1","7"],["unbounded",7,"1","7"],["bounded",17,"1","17"]]){
    await load(mode);
    await key("Home");
    await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===${count} && ${nowLines}==='${first}'`);
    await check(`(()=>{for(let i=0;i<Viewer.current.steps;i++){if(i)document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));
      const title=document.getElementById('step-title').textContent,lit=!!document.querySelector('#code li.now');
      if(lit===/^品物 \\d+ が完了/.test(title))return false;}return true;})()`);
    await check(`${nowLines}==='${last}'`);
  }
  // C++ の使用例（3 1 2 2 4）の 2 手順目は a[0] を最初の末尾にする。p = 0 なので prev を書く 5 行目は塗らない
  await load("lis");
  await key("Home");
  await key("ArrowRight");
  await check(`${nowLines}==='6,7'`);
  for(const mode of ["bitset","interval","digit","subset","rectangle","grid"]){await load(mode);await check("document.getElementById('code-section').hidden");}

  // ---- 名前で開く -----------------------------------------------------------------------------
  await load("lis");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  await set("#search-input","Slope Trick");
  await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
  await check("[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#slope_trick')");
  await evaluate("document.getElementById('search-dialog').close()");

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("monge_shortest_path_k_edges");
  await mobile();
  assert.equal(await evaluate("document.documentElement.scrollWidth<=391"),true,await evaluate(overflow));
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`dp_optimization browser: ${modes.length} modes with every example and step, ${Object.keys(expected).length} C++ expected results, tables/strips/levels/graphs/details, edited inputs, input errors, search and 390px layout passed`);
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
