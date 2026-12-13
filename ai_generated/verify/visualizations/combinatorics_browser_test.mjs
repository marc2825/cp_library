// 追加パッケージ不要。Chromium と Node.js 22 以降で、組合せ論の図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/combinatorics_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
const pageUrl=pathToFileURL(path.join(root,"visualizations/combinatorics/index.html")).href;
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
  await load("factorial");
  const modes=await evaluate("Viewer.modes");
  // 旧 combinatorics の 7 件と、旧ページ（combinatorics_extensions 8 件・number_theory_extensions 2 件・b_12_15 9 件・math_a 6 件）から移した 25 件
  const redirects=Object.entries(moved.MOVED.combinatorics).flatMap(([page,list])=>list.map(mode=>[page,mode]));
  assert.equal(redirects.length,25);
  assert.equal(modes.length,7+redirects.length);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const [page,mode] of redirects) assert.ok(ids.has(mode),`moved mode missing: ${page}#${mode}`);
  for(const mode of ["factorial","binomial","permutation","combination","catalan","multiset","inclusion"]) assert.ok(ids.has(mode),`old combinatorics mode missing: ${mode}`);
  // 最初の例（docs/combinatorics/*.md の C++ の使用例と同じ入力）の答えと結果。計算は combinatorics_model_test.js・
  // combinatorics_variants_model_test.js が C++ の出力・素朴な実装と比べる。ここは画面へのつなぎを確かめる
  const answers={binomial_prefix_sum:{"0":"16"}};
  const results={
    "factorial":{"value":"120","inverse":"808333339"},
    "binomial":{"value":"10"},
    "permutation":{"value":"60"},
    "combination":{"value":"10"},
    "catalan":{"value":"42"},
    "multiset":{"value":"15"},
    "binomial_prefix_sum":{},
    "prime_power_binomial":{"value":"0"},
    "large_factorial":{"value":"782"},
    "q_binomial":{"value":"2","factorial":"0","period":"3"},
    "inclusion":{"value":"4"},
    "derangements":{"value":"44","list":"1 0 1 2 9 44"},
    "burnside":{"orbits":"4"},
    "polya":{"colorings":"4","evaluate":"15"},
    "stirling":{"value":"50","row":"0 24 50 35 10 1"},
    "bell":{"value":"52","list":"1 1 2 5 15 52"},
    "partition_numbers":{"value":"42","list":"1 1 2 3 5 7 11 15 22 30 42"},
    "eulerian_numbers":{"value":"11","row":"1 11 11 1 0"},
    "bernoulli_numbers":{"list":"1 50 17","value":"17"},
    "narayana":{"value":"20"},
    "stirling_small_prime":{"first":"0","signed":"0","second":"1"},
    "unlabeled_trees":{"rooted":"115","unrooted":"23"},
    "stirling_transform":{"b":"1 1 2 5 15"},
    "binomial_transform":{"b":"1 3 8 20"},
    "factorial_basis":{"b":"0 1 1"},
    "lagrange_inversion":{"value":"14"},
    "shift_sample_points":{"values":"9 16 25"},
    "combinatorial_transforms":{"b":"0 1 3 13 73 501"},
    "young_tableaux":{"count":"5","conjugate":"2 2 1"},
    "hook_length":{"count":"5","mod":"1","semistandard":"15"},
    "rsk":{"P":"1 1 5 / 3 4","Q":"1 3 5 / 2 4","shape":"3 2"},
    "bounded_monotone":{"count":"45"},
  };
  assert.deepEqual(Object.keys(results).sort(),[...ids].sort());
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
    for(let i=1;i<mode.examples;++i){
      await click(`[data-example="${i}"]`);
      assert.equal(await errorsShown(),"",`${mode.id}: example ${i}`);
      await check(`Viewer.current.steps>0 && document.querySelector('[data-example="${i}"]').getAttribute('aria-pressed')==='true'`);
      await walk(`${mode.id} example ${i}`);
    }
    await mobile();
    // 最後の手順と最初の手順（長い数や C++ の名前を含む題）で、横にはみ出さない
    for(const where of ["End","Home"]){
      await key(where);
      assert.equal(await evaluate("window.innerWidth===390 && document.documentElement.scrollWidth<=391"),true,`${mode.id} ${where}: 390px ${await evaluate(overflow)}`);
    }
    await desktop();
  }
  // メニューは 階乗・二項係数 → 包除・軌道 → 数の三角表と数列 → 数列の変換 → Young 図形・RSK・単調列
  assert.deepEqual(modes.map(m=>m.id),["factorial","binomial","permutation","combination","catalan","multiset","binomial_prefix_sum","prime_power_binomial","large_factorial","q_binomial",
    "inclusion","derangements","burnside","polya",
    "stirling","bell","partition_numbers","eulerian_numbers","bernoulli_numbers","narayana","stirling_small_prime","unlabeled_trees",
    "stirling_transform","binomial_transform","factorial_basis","lagrange_inversion","shift_sample_points","combinatorial_transforms",
    "young_tableaux","hook_length","rsk","bounded_monotone"]);

  // ---- 図：帯・格子・表・詳細の表 -----------------------------------------------------------------------
  // どこかの手順でその要素が図に出る
  const seen=selector=>check(`(()=>{let seen=false;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'Home',bubbles:true}));for(let i=0;i<Viewer.current.steps;i++){if(document.querySelector(${JSON.stringify(selector)}))seen=true;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true}));}return seen;})()`);
  await load("factorial");
  await seen("#figure .strip");
  await key("End");
  await shot("factorial");
  await load("catalan");
  await click('[data-example="1"]');
  await seen("#figure .grid2d");
  await key("End");
  await shot("catalan-pascal");
  await load("inclusion");
  await seen("#figure .grid2d");
  await seen("#figure table.data");
  await key("End");
  await shot("inclusion");
  await load("polya");
  await seen("#figure table.data");
  await key("End");
  await shot("polya");
  await load("stirling");
  await seen("#figure .grid2d");
  await key("End");
  await shot("stirling");
  await load("prime_power_binomial");
  await click('[data-example="1"]');
  await seen("#details table.data");
  await key("End");
  await shot("prime-power-binomial");
  await load("young_tableaux");
  await seen("#figure .grid2d");
  await key("End");
  await shot("young-tableaux");
  await load("rsk");
  await key("End");
  await key("ArrowLeft");
  await shot("rsk");
  await load("bounded_monotone");
  await key("End");
  await key("ArrowLeft");
  await shot("bounded-monotone");

  // ---- 入力を変える：項目を直すと図と結果が新しい入力になる（64 ビットの値は文字のまま渡す）-----------------
  await load("binomial");
  await set("#field-n","10");await set("#field-k","3");await set("#field-backend","pascal");await set("#field-modulus","12");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{value:"0"});
  await load("inclusion");
  await set("#field-universe","3");await set("#field-sets","0 1\n-");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{value:"2"});
  await load("polya");
  await set("#field-group","0 1 2 3\n1 2 3 0\n2 3 0 1\n3 0 1 2");await set("#field-colors","2");await set("#field-weights","");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{colorings:"6"});
  await load("prime_power_binomial");
  await set("#field-modulus","18446744073709551615");await set("#field-n","10");await set("#field-k","3");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('length_error')");
  await set("#field-modulus","1000000");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{value:"120"});
  await load("rsk");
  await set("#field-word","5 4 3 2 1");await click("#apply-fields");
  assert.deepEqual((await current()).result,{P:"1 / 2 / 3 / 4 / 5",Q:"1 / 2 / 3 / 4 / 5",shape:"1 1 1 1 1"});
  await load("young_tableaux");
  await set("#field-shape","2 2");await click("#apply-fields");
  assert.deepEqual((await current()).result,{count:"2",conjugate:"2 2"});

  // ---- 入力の誤り：項目の誤りは図を変えず、C++ が止まる入力はその理由を出す ---------------------------------------
  await load("factorial");
  const before=(await current()).result;
  await set("#field-modulus","0");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('invalid_argument')");
  assert.deepEqual((await current()).result,before);
  await set("#field-modulus","x");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('整数')");
  await load("burnside");
  await set("#field-fixed","1 2");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('domain_error')");
  await load("stirling");
  await set("#field-n","21");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('20 まで')");
  await load("combinatorial_transforms");
  await set("#field-kind","euler");await set("#field-a","1 1");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('invalid_argument')");
  await load("young_tableaux");
  await set("#field-shape","2 3");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('invalid_argument')");
  // 誤りを直すと消え、図は新しい入力になる
  await set("#field-shape","3 2 1");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{count:"16",conjugate:"3 2 1"});

  // ---- 擬似コード：階乗・逆階乗の表は最初の手順のほか、包除原理はどの手順でも行を塗る。二項係数などには付けない ----
  const nowLines="[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join()";
  const litSteps=`(()=>{const lit=[];for(let i=0;i<Viewer.current.steps;i++){if(i)document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));lit.push(!!document.querySelector('#code li.now'));}return lit;})()`;
  await load("factorial");
  await key("Home");
  await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===9 && ${nowLines}===''`);
  assert.deepEqual((await evaluate(litSteps)).map((lit,i)=>lit===(i>0)),Array(await evaluate("Viewer.current.steps")).fill(true),"factorial: every step but the first is lit");
  await check(`${nowLines}==='9'`);
  // mod 7 で 7! ≡ 0 は逆元がなく、FactorialTable の構築が domain_error で止まる
  await click('[data-example="1"]');
  await key("End");
  await check(`${nowLines}==='4,5'`);
  await load("inclusion");
  await key("Home");
  await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===7 && ${nowLines}==='1'`);
  assert.ok((await evaluate(litSteps)).every(Boolean),"inclusion: every step is lit");
  await check(`${nowLines}==='7'`);
  // 補集合は mask = 0（選んだ集合が 0 個で偶数）から始めるので、最初の項は else の行
  await click('[data-example="1"]');
  await key("Home");
  await key("ArrowRight");
  await check(`${nowLines}==='3,6'`);
  for(const mode of ["binomial","permutation","combination","catalan","multiset"]){await load(mode);await check("document.getElementById('code-section').hidden");}

  // ---- 名前で開く -----------------------------------------------------------------------------
  await load("factorial");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  for(const [word,mode] of [["Robinson","rsk"],["包除","inclusion"],["Wilson","large_factorial"],["Pólya","polya"]]){
    await set("#search-input",word);
    await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
    await check(`[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#${mode}')`);
  }
  await evaluate("document.getElementById('search-dialog').close()");

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("hook_length");
  await mobile();
  assert.equal(await evaluate("document.documentElement.scrollWidth<=391"),true,await evaluate(overflow));
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`combinatorics browser: ${modes.length} modes with every example and step, strips/grids/tables/details, edited inputs, input errors, search and 390px layout passed`);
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
