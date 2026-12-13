// 追加パッケージ不要。Chromium と Node.js 22 以降で、区間クエリの図解（新しい共通 UI）を確かめる。
// node verify/visualizations/range_query_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
for (const page of ["data_structure_extensions","foundation_structures","data_structure_advanced"]) {
  const values=JSON.parse(fs.readFileSync(path.join(root,`verify/${page}/visualization_expected.json`),"utf8"));
  for (const mode of moved.MOVED.range_query[page]||[]) if (mode in values) expected[mode]=values[mode];
}
const pageUrl=pathToFileURL(path.join(root,"visualizations/range_query/index.html")).href;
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

  // ---- 28 件すべて：最初の例・答え・最後の手順・リンク・例の切り替え・390px -------------------------
  await desktop();
  await load("fenwick");
  const modes=await evaluate("Viewer.modes");
  assert.equal(modes.length,28);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const list of Object.values(moved.MOVED.range_query)) for(const mode of list) assert.ok(ids.has(mode),`moved mode missing: ${mode}`);
  const core={fenwick:{1:25,2:3},segtree:{1:32},lazy:{2:27},dual:{2:2},"range-bit":{1:45}};
  for(const mode of modes){
    await load(mode.id);
    const state=await current();
    assert.equal(state.mode,mode.id);
    assert.equal(await text("#mode-name"),mode.title);
    assert.equal(await errorsShown(),"",`${mode.id}: error on first example`);
    if(core[mode.id]) assert.deepEqual(Object.fromEntries(Object.entries(state.answers).map(([k,v])=>[k,Number(v)])),core[mode.id],`${mode.id} answers`);
    if(mode.id in expected) assert.deepEqual(state.result,expected[mode.id],`${mode.id} result`);
    await check("document.getElementById('prev').disabled");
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

  // ---- 共通の枠：操作の追加・削除・テキスト編集・誤り・URL ------------------------------------------
  await load("fenwick");
  let state=await current();
  assert.equal(state.input.ops.length,3);
  await set("#op-kind","sum");
  await set("#op-arg-0",0);await set("#op-arg-1",8);
  await click("#op-add");
  state=await current();
  assert.deepEqual(state.input.ops[3],["sum",0,8]);
  assert.equal(String(state.answers[3]),"41");
  assert.equal(state.position,state.segments.find(seg=>seg.op===3).start,"added op is shown from its first step");
  await check("location.hash.startsWith('#fenwick&input=')");
  await check("document.querySelectorAll('#op-list .op-jump').length===4 && document.querySelector('#op-list [aria-current=step]')!==null");
  // 足りない引数・範囲外は追加しない
  await set("#op-arg-1","");await click("#op-add");
  await check("document.getElementById('add-error').textContent.length>0 && Viewer.current.input.ops.length===4");
  await set("#op-arg-0",5);await set("#op-arg-1",2);await click("#op-add");
  await check("document.getElementById('add-error').textContent.length>0 && Viewer.current.input.ops.length===4");
  // 消す
  await click("#op-list li:nth-child(1) .op-remove");
  state=await current();
  assert.deepEqual(state.input.ops,[["sum",1,6],["lower_bound",15],["sum",0,8]]);
  assert.equal(String(state.answers[0]),"20");
  // テキストで編集
  await click("#op-text-toggle");
  await check("!document.getElementById('op-text').closest('[hidden]') && document.getElementById('op-list').hidden");
  await set("#op-text","add 0 10\nsum 0 2\n\nbogus 1");
  await click("#op-text-apply");
  await check("document.getElementById('ops-error').textContent.includes('4 行目') && Viewer.current.input.ops.length===3");
  await set("#op-text","add 0 10\nsum 0 2");
  await click("#op-text-apply");
  state=await current();
  assert.deepEqual(state.input.ops,[["add",0,10],["sum",0,2]]);
  assert.equal(String(state.answers[1]),"13");
  await check("document.getElementById('op-list').hidden===false && document.getElementById('ops-error').textContent===''");
  // 初期値の誤りは前の状態を残す
  await set("#field-values","1 2.5");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.length>0 && Viewer.current.input.values.length===8");
  await set("#field-values","4 4 4");await click("#apply-fields");
  state=await current();
  assert.deepEqual(state.input.values,[4,4,4]);
  assert.equal(String(state.answers[1]),"18");
  // URL から復元する
  const savedHash=await evaluate("location.hash");
  await load(savedHash.slice(1));
  state=await current();
  assert.deepEqual(state.input,{values:[4,4,4],ops:[["add",0,10],["sum",0,2]]});
  // 壊れた URL は最初の例に戻して知らせる
  await load(`fenwick&input=${encodeURIComponent("{\"values\":[1],\"ops\":[[\"sum\",3,1]]}")}`);
  await check("document.getElementById('fields-error').textContent.includes('URL') && Viewer.current.input.values.length===8");

  // ---- 再生：キー・操作ごとの移動・目盛り・自動再生 -----------------------------------------------------
  await load("lazy");
  state=await current();
  await key("ArrowRight");await check("Viewer.current.position===1");
  await key("ArrowLeft");await check("Viewer.current.position===0");
  await key("ArrowRight",{shift:true});
  await check(`Viewer.current.position===${state.segments[1].start}`);
  await key("ArrowRight",{shift:true});
  await check(`Viewer.current.position===${state.segments[2].start}`);
  await key("ArrowLeft",{shift:true});
  await check(`Viewer.current.position===${state.segments[1].start}`);
  await key("End");await check("Viewer.current.position===Viewer.current.steps-1");
  await key("Home");await check("Viewer.current.position===0");
  await click("#next-op");await check(`Viewer.current.position===${state.segments[1].start}`);
  await click("#prev-op");await check("Viewer.current.position===0");
  await evaluate("document.querySelector('.tl-tick[data-step=\"3\"]').click()");
  await check("Viewer.current.position===3 && document.querySelector('.tl-tick.now').dataset.step==='3'");
  await check("[...document.querySelectorAll('.tl-tick')].some(t=>t.classList.contains('changed'))");
  await check("document.querySelectorAll('#changes-table tbody tr').length>0 || document.querySelector('#changes .empty')!==null");
  // 入力欄の中ではキーで動かない
  await evaluate("document.getElementById('field-values').focus()");
  await evaluate("document.getElementById('field-values').dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true}))");
  await check("Viewer.current.position===3");
  await evaluate("document.activeElement.blur()");
  await set("#speed","300");
  await key(" ");
  await new Promise(resolve=>setTimeout(resolve,700));
  await key(" ");
  const played=(await current()).position;
  assert.ok(played>3,`autoplay advanced: ${played}`);
  await new Promise(resolve=>setTimeout(resolve,500));
  assert.equal((await current()).position,played,"autoplay stopped");
  // 答えは、その操作を終えるまで「これから」
  await key("Home");
  await check("document.querySelector('#answers tbody tr').classList.contains('pending') && document.querySelector('#final-result')===null");
  await key("End");
  await check("!document.querySelector('#answers tbody tr').classList.contains('pending') && document.querySelector('#answers tbody tr td').textContent==='27'");
  // 未反映の印（親に保留があるノード）と保留の札
  await key("Home");await key("ArrowRight",{shift:true});await key("ArrowRight",{shift:true});
  for(let i=0;i<12 && !(await evaluate("document.querySelector('#figure .cell.pending')!==null"));++i) await key("ArrowRight");
  await check("document.querySelector('#figure .cell.pending')!==null && document.querySelector('#figure .cell .tag')!==null");
  await shot("");

  // ---- 旧ページで直した入力（旧ページのテストから移した） --------------------------------------------
  const edited=[
    ["beats",{a:[1,5,3],ops:[["range_chmin",0,3,2],["range_add",1,3,4]]},[1,6,6]],
    ["segment_tree_cover",{size:0,left:0,right:0},{nodes:[],intervals:[]}],
    ["division_segment_tree_beats",{values:[7,8],ops:[["range_divide",0,2,3],["range_assign",1,2,9]]},["11","2","9"]],
    ["monoid_catalog",{kind:"min",values:["3","1","1"]},{value:"1",count:2}],
    ["monoid_catalog",{kind:"max",values:["3","1","3"]},{value:"3",count:2}],
    ["monoid_catalog",{kind:"subarray",values:["-3","5","-2","4"]},{sum:"4",best:"7",length:4}],
    ["monoid_catalog",{kind:"matrix",values:[["1","1","0","1"],["1","0","2","1"]]},["3","1","2","1"]],
    ["monoid_catalog",{kind:"affine",values:[["2","1"],["3","4"]],x:"5"},{a:"6",b:"7",atX:"37"}],
    ["monoid_catalog",{kind:"fractional",values:[["0","1","1","0"]],x:"0"},{matrix:["0","1","1","0"],atX:"infinity"}],
    ["monoid_catalog",{kind:"hash",values:["1","2","3"]},{hash:"66",power:"40",length:3}],
  ];
  for(const [mode,input,want] of edited){
    await load(`${mode}&input=${encodeURIComponent(JSON.stringify(input))}`);
    assert.equal(await errorsShown(),"",`${mode} edited input`);
    assert.deepEqual((await current()).result,want,`${mode} ${JSON.stringify(input)}`);
  }
  // 行列式 0 の一次分数は受け付けない（前の入力を残す）
  await load("monoid_catalog");
  await set("#field-kind","fractional");await set("#field-values","1 2 2 4");await set("#field-x","0");
  await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.length>0 && Viewer.current.input.kind==='affine'");
  // 範囲外の値は op の番号付きで知らせる
  await load("segtree");
  await click("#op-text-toggle");await set("#op-text","set 0 5\nset 99 1");await click("#op-text-apply");
  await check("document.getElementById('ops-error').textContent.length>0");

  // ---- 擬似コード：Fenwick Tree は操作の手順ごとに行を塗り、区間和の中では呼び出し中の sum(r) を出す。Segtree には欄を出さない ----
  const nowLines="[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join()";
  const calls="document.getElementById('code-calls')";
  await load("fenwick");
  await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===17 && ${nowLines}===''`);
  await check(`(()=>{for(let i=1;i<Viewer.current.steps;i++){document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));if(!document.querySelector('#code li.now'))return false;}return true;})()`);
  // 基本の例の最後は lower_bound(15) = 3 の return p
  await check(`${nowLines}==='17' && ${calls}.textContent==='呼び出し中：lower_bound(15)'`);
  await key("Home");
  await key("ArrowRight");
  await check(`${nowLines}==='3' && ${calls}.textContent==='呼び出し中：add(3, 5)'`);
  for(let i=0;i<3;++i)await key("ArrowRight");
  await check(`${nowLines}==='6' && ${calls}.textContent==='呼び出し中：sum(1, 6) → sum(6)'`);
  await load("segtree");
  await check("document.getElementById('code-section').hidden");

  // ---- 名前で開く・表示の切り替え -------------------------------------------------------
  await load("fenwick");
  await key("k",{ctrl:true});
  await check("document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===28");
  await set("#search-input","wavelet");
  await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
  await check("[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#dynamic_wavelet_matrix')");
  await set("#search-input","遅延");
  await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
  await check("[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#lazy')");
  await evaluate("document.getElementById('search-input').dispatchEvent(new KeyboardEvent('keydown',{key:'Enter',bubbles:true}))");
  await waitFor("Viewer.current.mode==='lazy' && !document.getElementById('search-dialog').open");
  await key("/");
  await check("document.getElementById('search-dialog').open");
  await evaluate("document.getElementById('search-dialog').close()");
  const before=await evaluate("document.documentElement.dataset.theme||''");
  await click("#theme-toggle");
  const after=await evaluate("document.documentElement.dataset.theme");
  assert.ok(after==="dark"||after==="light");
  assert.notEqual(after,before);
  assert.equal(await evaluate("localStorage.getItem('cp-visualizations-theme')"),after);
  await load("lazy");
  assert.equal(await evaluate("document.documentElement.dataset.theme"),after,"theme persists");
  if(after==="dark") await shot("dark");
  await click("#theme-toggle");

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("lazy");
  await mobile();
  await check("document.documentElement.scrollWidth<=391");
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`range query browser: ${modes.length} modes with every example, ${Object.keys(expected).length} C++ expected results, ${edited.length} edited inputs, op add/remove/text, validation, URL, keys, timeline, autoplay, Fenwick pseudo-code lines, search, theme, links and desktop/mobile passed`);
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
