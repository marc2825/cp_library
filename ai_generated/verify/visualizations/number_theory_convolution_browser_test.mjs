// 追加パッケージ不要。Chromium と Node.js 22 以降で、高度な数論の図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/number_theory_convolution_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
const pageUrl=pathToFileURL(path.join(root,"visualizations/number_theory_convolution/index.html")).href;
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
  await load("divisor-zeta");
  const modes=await evaluate("Viewer.modes");
  // 旧 number_theory_convolution の 7 件、商の表の Dirichlet 逆元 1 件と、旧ページ（number_theory_extensions 5 件・b_12_15 6 件・advanced 2 件）から移した 13 件
  const redirects=Object.entries(moved.MOVED.number_theory_convolution).flatMap(([page,list])=>list.map(mode=>[page,mode]));
  assert.equal(redirects.length,13);
  assert.equal(modes.length,8+redirects.length);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const [page,mode] of redirects) assert.ok(ids.has(mode),`moved mode missing: ${page}#${mode}`);
  for(const mode of ["divisor-zeta","divisor-mobius","multiple-zeta","multiple-mobius","dirichlet","gcd","lcm"]) assert.ok(ids.has(mode),`old number_theory_convolution mode missing: ${mode}`);
  // 最初の例（docs/number_theory_convolution/*.md の C++ の使用例と同じ入力）の答えと結果。計算は number_theory_convolution_model_test.js・
  // number_theory_convolution_variants_model_test.js が C++ の出力・素朴な実装と比べる。ここは画面へのつなぎを確かめる
  const answers={
    "summatory_totient":{"0": "32"},
    "mertens":{"0": "-1"},
    "prime_counting":{"0": "4"}
  };
  const results={
    "divisor-zeta":{"values": "1 3 4 7 6 12", "zero": "99"},
    "divisor-mobius":{"values": "1 1 2 2 4 2", "zero": "0"},
    "multiple-zeta":{"values": "21 12 9 4 5 6", "zero": "0"},
    "multiple-mobius":{"values": "1 2 3 4 5 6", "zero": "0"},
    "dirichlet":{"values": "1 2 2 3 2 4"},
    "gcd":{"values": "284 90 39 12 10 6"},
    "lcm":{"values": "6 27 34 65 42 125"},
    "dirichlet_inverse":{"inverse": "1 -1 -1 0 -1 1 -1 0 0 1"},
    "multiplicative_function_sum":{"total": "27"},
    "divisor_count_sum":{"result": "27"},
    "summatory_totient":{"memo_size": 0},
    "mertens":{"memo_size": 2},
    "square_free_counting":{"result": "7"},
    "dirichlet_prefix_product":{"total": "66"},
    "dirichlet_prefix_inverse":{"total": "-3"},
    "prime_counting":{"count": "25"},
    "prime_sum":{"total": "1060"},
    "min25_sieve":{"total": "3044"},
    "multiplicative_summatory":{"total": "482"},
    "primality":{"is_prime": "true"},
    "rho":{"factors": "1000000007 × 1000000009"}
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
  // メニューは 変換 → 畳み込みと逆元 → 商の表 → 素数の個数・和と総和 → 64 ビットの素数判定・素因数分解
  assert.deepEqual(modes.map(m=>m.id),["divisor-zeta","divisor-mobius","multiple-zeta","multiple-mobius",
    "dirichlet","gcd","lcm","dirichlet_inverse","multiplicative_function_sum",
    "divisor_count_sum","summatory_totient","mertens","square_free_counting","dirichlet_prefix_product","dirichlet_prefix_inverse",
    "prime_counting","prime_sum","min25_sieve","multiplicative_summatory","primality","rho"]);

  // ---- 図：帯・表・詳細の表 ----------------------------------------------------------------------------
  // どこかの手順でその要素が図に出る
  const seen=selector=>check(`(()=>{let seen=false;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'Home',bubbles:true}));for(let i=0;i<Viewer.current.steps;i++){if(document.querySelector(${JSON.stringify(selector)}))seen=true;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true}));}return seen;})()`);
  await load("divisor-zeta");
  await seen("#figure .strip");
  await seen("#details table.data");
  await key("End");
  await shot("divisor-zeta");
  await load("gcd");
  await seen("#figure .strip");
  await key("End");
  await shot("gcd");
  await load("mertens");
  await seen("#figure table.data");
  await key("End");
  await shot("mertens");
  await load("prime_counting");
  await seen("#figure .strip");
  await key("End");
  await shot("prime-counting");
  await load("min25_sieve");
  await key("End");
  await shot("min25-sieve");
  await load("rho");
  await seen("#figure table.data");
  await key("End");
  await shot("rho");

  // ---- 入力を変える：項目を直すと図と結果が新しい入力になる（64 ビットの値は文字のまま渡す）-----------------
  await load("gcd");
  await set("#field-a","1 2 3");await set("#field-b","4 5");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{values:"44 10 0"});
  await load("divisor-zeta");
  await set("#field-modulus","4");await click("#apply-fields");
  assert.deepEqual((await current()).result,{values:"1 3 0 3 2 0",zero:"3"});
  await load("min25_sieve");
  await set("#field-n","10");await set("#field-kind","tau");await click("#apply-fields");
  assert.deepEqual((await current()).result,{total:"27"});
  await load("primality");
  await set("#field-n","561");await click("#apply-fields");
  assert.deepEqual((await current()).result,{is_prime:"false"});
  await load("rho");
  await set("#field-n","18446744073709551615");await set("#field-seed","1");await click("#apply-fields");
  assert.deepEqual((await current()).result,{factors:"3 × 5 × 17 × 257 × 641 × 65537 × 6700417"});
  await load("dirichlet_prefix_product");
  await set("#field-n","100");await set("#field-f","mobius");await set("#field-g","one");await click("#apply-fields");
  assert.deepEqual((await current()).result,{total:"1"});

  // ---- 入力の誤り：項目の誤りは図を変えず、C++ が止まる入力はその理由を出す ---------------------------------------
  await load("divisor-zeta");
  await set("#field-a","x");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('十進整数')");
  await load("dirichlet_inverse");
  await set("#field-f",Array(31).fill(1).join(" "));await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('0〜30 個')");
  await load("prime_counting");
  await set("#field-n","99");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('invalid_argument')");
  await load("lcm");
  const before=(await current()).result;
  await set("#field-a","9223372036854775807 -9223372036854775808 1");await set("#field-b","1 0 -1");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('overflow_error')");
  assert.deepEqual((await current()).result,before);
  // 誤りを直すと消え、図は新しい入力になる
  await set("#field-a","9223372036854775806 -9223372036854775807 1");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{values:"9223372036854775806 -9223372036854775807 -9223372036854775806"});

  // ---- 擬似コード：変換 4 件は最初と「素数 p の処理が完了」のほか、Dirichlet 畳み込みは最初のほか、GCD・LCM 畳み込みは「変換後の値を掛ける」のほかで行を塗る ----
  const nowLines="[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join()";
  const callsText="(document.getElementById('code-calls').hidden?'':document.getElementById('code-calls').textContent)";
  for(const [mode,count,last,skip] of [["divisor-zeta",5,"5","^(正の添字を用意する|素数 \\d+ の処理が完了)"],["divisor-mobius",5,"5","^(正の添字を用意する|素数 \\d+ の処理が完了)"],
    ["multiple-zeta",5,"5","^(正の添字を用意する|素数 \\d+ の処理が完了)"],["multiple-mobius",5,"5","^(正の添字を用意する|素数 \\d+ の処理が完了)"],["dirichlet",6,"6","^正の添字を用意する"],["gcd",6,"6","^変換後の値を掛ける"],["lcm",6,"6","^変換後の値を掛ける"]]){
    await load(mode);
    await key("Home");
    await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===${count}`);
    await check(`(()=>{for(let i=0;i<Viewer.current.steps;i++){if(i)document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));
      const title=document.getElementById('step-title').textContent,lit=!!document.querySelector('#code li.now');if(lit===/${skip}/.test(title))return false;}return true;})()`);
    await check(`${nowLines}==='${last}' && ${callsText}===''`);
  }
  // GCD 畳み込みの 2 手順目からは f の倍数ゼータ変換の中
  await load("gcd");
  await key("Home");
  await key("ArrowRight");
  await check(`${nowLines}==='2' && ${callsText}==='呼び出し中：倍数ゼータ(f)'`);
  for(const mode of ["dirichlet_inverse","multiplicative_function_sum"]){await load(mode);await check("document.getElementById('code-section').hidden");}

  // ---- 名前で開く -----------------------------------------------------------------------------
  await load("divisor-zeta");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  await set("#search-input","Lucy");
  await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
  await check("[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#prime_counting')");
  await set("#search-input","Pollard");
  await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
  await check("[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#rho')");
  await evaluate("document.getElementById('search-dialog').close()");

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("summatory_totient");
  await mobile();
  assert.equal(await evaluate("document.documentElement.scrollWidth<=391"),true,await evaluate(overflow));
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`number_theory_convolution browser: ${modes.length} modes with every example and step, strips/tables/details, edited inputs, input errors, search and 390px layout passed`);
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
