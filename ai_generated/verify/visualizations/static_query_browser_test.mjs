// 追加パッケージ不要。Chromium と Node.js 22 以降で、静的クエリの図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/static_query_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
// 旧ページの C++ で確かめた期待値（C++ のブリッジが書く visualization_expected.json）。新しいページの最初の例は旧ページの見本と同じ入力。
const expected={};
for (const page of ["data_structure_extensions","data_structure_advanced"]) {
  const values=JSON.parse(fs.readFileSync(path.join(root,`verify/${page}/visualization_expected.json`),"utf8"));
  for (const mode of moved.MOVED.static_query[page]||[]) if (mode in values) expected[mode]=values[mode];
}
// 画面の答えを C++ の出力の形に直す
const asCpp={
  static_range_mex:answers=>Object.values(answers),
  range_majority:answers=>[answers[0],answers[1]].map(x=>(x==="nullopt"?null:x)),
  static_range_mode:answers=>Object.values(answers).flatMap(x=>x.slice(1,-1).split(", ")),
  static_range_lis:answers=>Object.values(answers).map(String),
};
const pageUrl=pathToFileURL(path.join(root,"visualizations/static_query/index.html")).href;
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
  await load("sparse");
  const modes=await evaluate("Viewer.modes");
  const movedCount=Object.values(moved.MOVED.static_query).flat().length;
  assert.equal(modes.length,6+movedCount);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const list of Object.values(moved.MOVED.static_query)) for(const mode of list) assert.ok(ids.has(mode),`moved mode missing: ${mode}`);
  // 最初の例の答え（計算は static_query_model_test.js・static_query_variants_model_test.js が素朴な実装と比べる。ここは画面へのつなぎを確かめる）
  const answers={
    sparse:{0:1,1:2}, stack:{}, queue:{4:2,5:2,6:1}, window:{}, swag:{3:"123",5:"23",7:"234"}, swag_deque:{5:"234",7:"23",9:"3"},
    disjoint_sparse_table:{0:26,1:0,2:7}, sqrt_tree:{0:65,1:26,2:0}, linear_rmq:{0:5,1:13,2:-1},
    succinct_bit_vector:{1:4,2:4,3:8}, wavelet:{0:3,1:3,2:3,3:8,4:4}, weighted_wavelet_matrix:{0:46,1:36,2:13}, wavelet_tree:{0:2,1:3},
    fast_set:{0:true,1:true,2:true,3:17,4:17,5:true,6:33,7:3}, dynamic_bitset:{4:5,5:4}, binary_trie:{4:2,5:5,6:1,7:true,8:1},
    persistent_binary_trie:{0:"1（版 1）",1:"6（版 2）",2:"11（版 3）",3:7,4:15,5:"16（版 4）",6:1,7:1}, priority_sum:{3:4,4:true,5:11,7:11},
    static_range_mex:{0:4,1:2,2:0}, range_majority:{0:2,1:"nullopt",2:2}, static_range_mode:{0:"(2, 3)",1:"(1, 2)"}, static_range_lis:{0:4,1:3,2:0},
  };
  // 使用例（examples/static_query/*.cpp）の出力と同じ結果
  const results={stack:{indices:[-1,-1,-1,2]}, window:{minimum:[2,2,1],argmin:[1,1,4]}};
  assert.deepEqual(Object.keys(answers).sort(),[...ids].sort());
  for(const mode of modes){
    await load(mode.id);
    const state=await current();
    assert.equal(state.mode,mode.id);
    assert.equal(await text("#mode-name"),mode.title);
    assert.equal(await errorsShown(),"",`${mode.id}: error on first example`);
    assert.deepEqual(state.answers,answers[mode.id],`${mode.id} answers`);
    if(results[mode.id]) assert.deepEqual(state.result,results[mode.id],`${mode.id} result`);
    if(mode.id in expected) assert.deepEqual(asCpp[mode.id](state.answers),expected[mode.id],`${mode.id} C++ expected`);
    await check("document.getElementById('prev').disabled");
    // すべての手順で図を描ける（描画の例外は「図を描けませんでした」になる）
    await check(`(()=>{for(let i=0;i<Viewer.current.steps;i++){if(document.getElementById('figure').textContent.includes('図を描けませんでした')||!document.getElementById('figure').childElementCount)return false;document.body.dispatchEvent(new KeyboardEvent("keydown",{key:"ArrowRight",bubbles:true,cancelable:true}));}return true;})()`);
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
  // メニューは 区間の積・最小 → 単調な候補・スライド窓 → ビット列とウェーブレット → 整数の集合 → 区間の統計 の順
  assert.deepEqual(modes.map(m=>m.id),["sparse","disjoint_sparse_table","sqrt_tree","linear_rmq","stack","queue","window","swag","swag_deque",
    "succinct_bit_vector","wavelet","weighted_wavelet_matrix","wavelet_tree","fast_set","dynamic_bitset","binary_trie","persistent_binary_trie","priority_sum",
    "static_range_mex","range_majority","static_range_mode","static_range_lis"]);

  // ---- Sparse Table：表・重なる 2 区間・空区間・C++ のメンバー名 ----------------------------------------
  await load("sparse");
  await check("document.querySelector('#figure .levels')===null");
  // 最初の手順は空の表、構築の手順で段が 1 つずつ増える
  await check("document.querySelector('#figure .grid2d')===null && document.getElementById('figure').textContent.includes('まだ段がありません')");
  await key("ArrowRight");await key("ArrowRight");
  await check("[...document.querySelectorAll('#changes th')].some(th=>th.textContent==='table_[1][0]')");
  await click('[data-example="1"]');
  await click("#op-list li:nth-child(1) .op-jump");
  for(let i=0;i<3 && !(await evaluate("!!document.querySelector('#figure .levels')"));++i) await key("ArrowRight");
  await check("document.querySelectorAll('#figure .levels .cell.now').length===2");
  let state=await current();
  assert.deepEqual(state.answers,{0:1,1:1,2:"∞"});
  await set("#op-kind","prod");await set("#op-arg-0",5);await set("#op-arg-1",2);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('l ≤ r') && Viewer.current.input.ops.length===3");
  await set("#field-values","1 2.5");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.length>0");
  await shot("");

  // ---- 単調スタック・単調キュー・窓・SWAG ---------------------------------------------------------------
  await load("stack");
  await check("document.getElementById('figure').textContent.includes('要素がありません')");
  await key("End");
  await check("document.querySelectorAll('#figure .strip').length===3");
  await click('[data-example="1"]');
  state=await current();
  assert.deepEqual(state.result,{indices:[1,2,-1,-1]});
  // 単調キュー：空になってからの pop は知らせて、前の操作列を残す
  await load("queue");
  await set("#op-kind","pop");await click("#op-add");await click("#op-add");
  state=await current();
  assert.equal(state.answers[6],1);
  await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('空') && Viewer.current.input.ops.length===9");
  await load("window");
  await key("End");
  await check("document.querySelectorAll('#figure .strip .cell.outside').length>0");
  await load("swag");
  await set("#op-kind","pop");await click("#op-add");await click("#op-add");await click("#op-add");
  await set("#op-kind","prod");await click("#op-add");
  state=await current();
  assert.equal(state.answers[11],"ε（空文字）");
  await load("swag_deque");
  await click("#op-list li:nth-child(5) .op-jump");
  await check("document.getElementById('step-title').textContent==='半分ずつ再構築'");
  await check("document.querySelector('#figure .strip')!==null");
  await shot("deque");

  // ---- 移してきた 16 件：図の種類と、それぞれの見どころ ----------------------------------------------
  // Fast Set：段が積み上がり、上の段は語ごとの 1 bit
  await load("fast_set");
  await check("document.querySelectorAll('#figure .levels .level').length===3");
  // Dynamic Bitset：相手の位置は「2,6,10」の形。読めない位置は知らせて、前の操作列を残す
  await load("dynamic_bitset");
  await set("#op-kind","or");await set("#op-arg-0","1,2");await click("#op-add");
  assert.equal(await errorsShown(),"");
  await set("#op-arg-0","1,99");await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('位置の列') && Viewer.current.input.ops.length===7");
  await check("document.querySelectorAll('#figure .grid2d').length>=1");
  // 簡潔ビットベクトル：set のあと build せずに rank すると知らせる
  await load("succinct_bit_vector");
  await set("#op-kind","set");await set("#op-arg-0",0);await set("#op-arg-1",1);await click("#op-add");
  await set("#op-kind","rank");await set("#op-arg-0",3);await set("#op-arg-1",1);await click("#op-add");
  await check("document.getElementById('add-error').textContent.includes('build') && Viewer.current.input.ops.length===5");
  // Binary Trie・Wavelet Tree・永続 Binary Trie：木の図
  await load("binary_trie");
  await click('[data-example="1"]');
  await key("End");
  await check("document.querySelectorAll('#figure .graph .node').length>4 && document.querySelector('#figure .graph .edge.dashed')!==null");
  await load("wavelet_tree");
  await click("#op-list li:nth-child(1) .op-jump");
  await key("ArrowRight");
  await check("document.querySelector('#figure .graph .node.now')!==null && document.querySelector('#details table')!==null");
  await load("persistent_binary_trie");
  await check("document.getElementById('figure').textContent.includes('この版は空です')");
  await click("#op-list li:nth-child(1) .op-jump");
  await check("document.querySelectorAll('#figure .graph .node.root').length===5");
  // 区間 mex：版を作るたびに、作った節点を太枠で示す
  await load("static_range_mex");
  await key("ArrowRight");
  await check("document.querySelectorAll('#figure .levels .cell.mark').length>0");
  // Wavelet Matrix：段の図と、段ごとの判断の表
  await load("wavelet");
  await check("document.querySelector('#figure .levels')!==null && document.querySelector('#figure table')!==null");

  // ---- 擬似コード：Sparse Table・単調スタック・スライド窓は、最初の手順のほかはどの手順でも行を塗る。単調キューには欄を出さない ----
  const nowLines="[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join()";
  for(const [mode,count,first,last] of [["sparse",14,"2,3","13,14"],["stack",8,"6","7"],["window",12,"9","10,11"]]){
    await load(mode);
    await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===${count} && ${nowLines}===''`);
    await check(`(()=>{for(let i=1;i<Viewer.current.steps;i++){document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));if(!document.querySelector('#code li.now'))return false;}return true;})()`);
    await check(`${nowLines}==='${last}'`);
    await key("Home");
    await key("ArrowRight");
    await check(`${nowLines}==='${first}'`);
  }
  // 2 つ目の例の最後は空区間 prod(3, 3) なので、e() を返す行
  await load("sparse");
  await click('[data-example="1"]');
  await key("End");
  await check(`${nowLines}==='11'`);
  await load("queue");
  await check("document.getElementById('code-section').hidden");

  // ---- 名前で開く ------------------------------------------------------------------------
  await load("sparse");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  await set("#search-input","ウェーブレット");
  await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
  await check("[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#wavelet')");
  await evaluate("document.getElementById('search-dialog').close()");

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("sparse");
  await mobile();
  await check("document.documentElement.scrollWidth<=391");
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`static-query browser: ${modes.length} modes with every example and step, ${Object.keys(expected).length} C++ expected results, sparse/stack/queue/window/SWAG checks, pseudo-code lines, levels/grid/tree figures, input errors, search and 390px passed`);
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
