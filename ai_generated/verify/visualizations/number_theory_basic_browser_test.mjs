// 追加パッケージ不要。Chromium と Node.js 22 以降で、基本数論の図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/number_theory_basic_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
const pageUrl=pathToFileURL(path.join(root,"visualizations/number_theory_basic/index.html")).href;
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
  await load("gcd");
  const modes=await evaluate("Viewer.modes");
  // 旧 number_theory_basic の 8 件と、旧ページ（number_theory_extensions 12 件・b_12_15 8 件・math_a 6 件）から移した 26 件。
  // 基本ユーティリティの旧ページ（a_priority の商の列挙・b_1_6 の整数の k 乗根）も、b_12_15 から移した同じ図解に移した
  const redirects=Object.entries(moved.MOVED.number_theory_basic).flatMap(([page,list])=>list.map(mode=>[page,mode]));
  assert.equal(redirects.length,28);
  assert.equal(modes.length,8+new Set(redirects.map(([,mode])=>mode)).size);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const [page,mode] of redirects) assert.ok(ids.has(mode),`moved mode missing: ${page}#${mode}`);
  for(const mode of ["gcd","extended","pow","inverse","sieve","spf","factor","divisors"]) assert.ok(ids.has(mode),`old number_theory_basic mode missing: ${mode}`);
  // 最初の例（docs/number_theory_basic/*.md の C++ の使用例と同じ入力）の答えと結果。計算は number_theory_basic_model_test.js・
  // number_theory_basic_variants_model_test.js が C++ の出力・素朴な実装と比べる。ここは画面へのつなぎを確かめる
  const answers={
    "discrete_log_table":{"0": "0", "1": "1", "2": "2", "3": "3", "4": "nullopt"},
    "segmented_sieve":{"0": "2^2 3^3"}
  };
  const results={
    "gcd":{"result": "6", "detail": "LCM = 72"},
    "extended":{"result": "6", "detail": "x = 1, y = 2"},
    "inverse":{"result": "3", "detail": "gcd(a,m) = 1"},
    "linear_congruence":{"first": "6", "step": "7", "count": "2", "solutions": "6, 13"},
    "crt":{"remainder": "8", "modulus": "18"},
    "garner":{"result": "11"},
    "batch_inversion":{"inverses": "11 13 7"},
    "pow":{"result": "24", "detail": "採用した指数 = 10"},
    "integer_kth_root":{"result": "5"},
    "mod_tetration":{"result": "536"},
    "mod_sqrt":{"result": "6"},
    "mod_kth_root":{"roots": "6 7 10 11", "first": "10", "ratio": "13", "count": "4", "zero": "false"},
    "primitive_root":{"result": "3"},
    "multiplicative_order":{"lambda": "4", "order": "4"},
    "discrete_log":{"result": "4"},
    "discrete_log_table":{"baby_steps": 2},
    "sieve":{"result": "8", "detail": "2, 3, 5, 7, 11, 13, 17, 19"},
    "spf":{"result": "2^2 × 3^1 × 7^1", "detail": "素数 25 個"},
    "factor":{"result": "2^3 × 3^2 × 5^1"},
    "divisors":{"result": "9", "detail": "1, 2, 3, 4, 6, 9, 12, 18, 36"},
    "segmented_sieve":{"primes": "101 103 107 109"},
    "euler_phi":{"single": "12", "sieve": 4},
    "mobius":{"single": "-1", "sieve": 0},
    "prime_count":{"result": 25},
    "quotient_enumeration":{"count": 5, "blocks": "[1, 1]→10 [2, 2]→5 [3, 3]→3 [4, 5]→2 [6, 10]→1"},
    "floor_sum":{"result": "3"},
    "floor_sum_polynomial":{"m01": "8", "m11": "31", "m02": "18"},
    "mod_sum_polynomial":{"result": "1215"},
    "min_mod_linear":{"value": "0", "index": "9"},
    "lucas":{"result": 4},
    "continued_fraction":{"coefficients": "3 7 16", "best": "311/99"},
    "pell_equation":{"fundamental": "(3, 2)", "power": "(99, 70)"},
    "gaussian_integer":{"q": "4", "r": "1", "gcd": "1"},
    "sum_two_squares":{"pairs": "(1, 8) (4, 7)"}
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
  // メニューは GCD・逆元・合同式 → 累乗・根・位数・離散対数 → 素数・約数・乗法的関数 → Floor Sum とその仲間 → 二項係数・連分数・二次の整数
  assert.deepEqual(modes.map(m=>m.id),["gcd","extended","inverse","linear_congruence","crt","garner","batch_inversion",
    "pow","integer_kth_root","mod_tetration","mod_sqrt","mod_kth_root","primitive_root","multiplicative_order","discrete_log","discrete_log_table",
    "sieve","spf","factor","divisors","segmented_sieve","euler_phi","mobius","prime_count","quotient_enumeration",
    "floor_sum","floor_sum_polynomial","mod_sum_polynomial","min_mod_linear",
    "lucas","continued_fraction","pell_equation","gaussian_integer","sum_two_squares"]);

  // ---- 図：帯・格子・表・詳細の表 ----------------------------------------------------------------------
  // どこかの手順でその要素が図に出る
  const seen=selector=>check(`(()=>{let seen=false;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'Home',bubbles:true}));for(let i=0;i<Viewer.current.steps;i++){if(document.querySelector(${JSON.stringify(selector)}))seen=true;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true}));}return seen;})()`);
  await load("sieve");
  await seen("#figure .strip");
  await key("End");
  await shot("sieve");
  await load("crt");
  await seen("#figure .grid2d");
  await key("End");
  await shot("crt");
  await load("lucas");
  await seen("#figure .grid2d");
  await load("floor_sum_polynomial");
  await seen("#figure .grid2d");
  await key("End");
  await shot("floor-sum-polynomial");
  await load("extended");
  await seen("#figure table.data");
  await key("End");
  await load("discrete_log_table");
  await seen("#figure table.data");
  await key("End");
  await shot("discrete-log-table");
  await load("gaussian_integer");
  await key("End");
  await shot("gaussian-integer");

  // ---- 入力を変える：項目を直すと図と結果が新しい入力になる（64 ビットの値は文字のまま渡す）-----------------
  await load("linear_congruence");
  await set("#field-a","4");await set("#field-b","6");await set("#field-modulus","10");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{first:"4",step:"5",count:"2",solutions:"4, 9"});
  await load("crt");
  await set("#field-residues","1 2 3");await set("#field-moduli","4 5 6");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{remainder:"57",modulus:"60"});
  await load("integer_kth_root");
  await set("#field-n","18446744073709551615");await set("#field-k","3");await click("#apply-fields");
  assert.deepEqual((await current()).result,{result:"2642245"});
  await load("gaussian_integer");
  await set("#field-a","7 3");await set("#field-b","2 -1");await click("#apply-fields");
  assert.deepEqual((await current()).result,{q:"2 + 3i",r:"-i",gcd:"1"});
  await load("pell_equation");
  await set("#field-D","13");await set("#field-sign","-1");await set("#field-exponent","1");await click("#apply-fields");
  assert.deepEqual((await current()).result,{fundamental:"(18, 5)",power:"(18, 5)"});
  await load("sum_two_squares");
  await set("#field-n","65");await click("#apply-fields");
  assert.deepEqual((await current()).result,{pairs:"(1, 8) (4, 7)"});

  // ---- 入力の誤り：項目の誤りは図を変えず、C++ が止まる入力はその理由を出す ---------------------------------------
  await load("linear_congruence");
  await set("#field-a","1.5");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('整数にしてください')");
  await load("discrete_log");
  await set("#field-modulus","10007");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('10000')");
  await load("segmented_sieve");
  await set("#field-left","10");await set("#field-right","5");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('invalid_argument')");
  await load("mod_sqrt");
  const before=(await current()).result;
  await set("#field-p","15");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('invalid_argument')");
  assert.deepEqual((await current()).result,before);
  // 誤りを直すと消え、図は新しい入力になる
  await set("#field-a","10");await set("#field-p","13");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{result:"6"});

  // ---- 擬似コード：中心の 8 件は、どの手順でも塗った行がモデルの行と同じ。ほかの図解には欄を出さない -------------
  for(const mode of ["gcd","extended","inverse","pow","sieve","spf","factor","divisors"]){
    await load(mode);
    await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===NumberTheoryModel.code[${JSON.stringify(mode)}].length`);
    await check(`(()=>{const frames=NumberTheoryModel.run({...Viewer.current.input,mode:${JSON.stringify(mode)}}).frames;if(frames.length!==Viewer.current.steps)return false;const now=()=>[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join();for(let i=0;i<frames.length;i++){if(now()!==[].concat(frames[i].line??[]).join())return false;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));}return true;})()`);
  }
  await load("mod_sqrt");
  await check("document.getElementById('code-section').hidden");

  // ---- 名前で開く -----------------------------------------------------------------------------
  await load("gcd");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  await set("#search-input","Tonelli");
  await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
  await check("[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#mod_sqrt')");
  await evaluate("document.getElementById('search-dialog').close()");

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("mod_kth_root");
  await mobile();
  assert.equal(await evaluate("document.documentElement.scrollWidth<=391"),true,await evaluate(overflow));
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`number_theory_basic browser: ${modes.length} modes with every example and step, strips/grids/tables/details, pseudo-code lines of 8 core modes, edited inputs, input errors, search and 390px layout passed`);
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
