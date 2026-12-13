// 追加パッケージ不要。Chromium と Node.js 22 以降で、畳み込みの図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/convolution_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
const pageUrl=pathToFileURL(path.join(root,"visualizations/convolution/index.html")).href;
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
  await load("ntt");
  const modes=await evaluate("Viewer.modes");
  // 旧 convolution の 6 件と、旧ページ（polynomial_extensions 11 件・b_16_20 7 件・transform_a 3 件・advanced 1 件）から移した 22 件
  const redirects=Object.entries(moved.MOVED.convolution).flatMap(([page,list])=>list.map(mode=>[page,mode,moved.renamed(page,mode)]));
  assert.equal(redirects.length,22);
  assert.equal(modes.length,6+redirects.length);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const [page,mode,renamed] of redirects) assert.ok(ids.has(renamed),`moved mode missing: ${page}#${mode} → ${renamed}`);
  for(const mode of ["ntt","convolution","integer","fft-real","fft-complex","convolution-fft"]) assert.ok(ids.has(mode),`old convolution mode missing: ${mode}`);
  // 最初の例の答えと結果。計算は convolution_model_test.js・convolution_variants_model_test.js が C++ の出力・素朴な実装と比べる。
  // ここは画面へのつなぎを確かめる
  const answers={relaxed_convolution:{"0":"4","1":"13","2":"28"}};
  const results={
    "ntt":{"values":"10 6 15 7"},
    "convolution":{"values":"4 998244350 2 15"},
    "integer":{"values":"4000000000 4999999992 2 15"},
    "convolution_mod":{"c":"1000000004 2 8"},
    "convolution_u64":{"c":"18446744073709551614 1 6"},
    "ntt64":{"c":"18446744069414584319 1 6"},
    "ntt_avx2":{"a":"10 6 15 7"},
    "ntt_doubling":{"a":"3 10 16 9"},
    "convolution_large":{"c":"1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 0 1 2 3 2 1 0 16 15 14 13 12 11 10 9 8 7 6 5 4 3 2 1"},
    "fft-real":{"values":"10  -2 − 2i  -2  -2 + 2i"},
    "fft-complex":{"values":"3  -1 + 2i"},
    "convolution-fft":{"values":"1  -0.5  -3"},
    "rader_fft":{"a":"6  -1.5 − 0.866025i  -1.5 + 0.866025i"},
    "bluestein_fft":{"a":"6  -1.5 − 0.866025i  -1.5 + 0.866025i"},
    "middle_product":{"h":"4 7 10"},
    "fast_middle_product":{"h":"4 7 10 13"},
    "transposed_convolution":{"c":"3 10 13"},
    "relaxed_convolution":{"c":"4 13 28"},
    "chirp_z":{"c":"4 9 25"},
    "karatsuba":{"c":"4 13 22 15"},
    "convolution_nimber":{"c":"2 2 3 3"},
    "multiplicative_convolution":{"c":"1 2 3 4 5"},
    "multidimensional_convolution":{"shape":"2 × 3","coefficients":"1 3 2 3 7 4"},
    "multidimensional_cyclic_convolution":{"c":"5 5 5 5"},
    "gcd_lcm_convolution":{"values":"13 8"},
    "min_plus_convolution":{"c":"[0, 1, 3, 6, 11]"},
    "fwht":{"a":"10 -2 -4 0"},
    "bitwise_convolution":{"h":"11 10"},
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
    // 最後の手順と最初の手順（64 ビットの値や複素数、C++ の名前を含む題）で、横にはみ出さない
    for(const where of ["End","Home"]){
      await key(where);
      assert.equal(await evaluate("window.innerWidth===390 && document.documentElement.scrollWidth<=391"),true,`${mode.id} ${where}: 390px ${await evaluate(overflow)}`);
    }
    await desktop();
  }
  // メニューは NTT と mod → FFT → 中間積・転置・オンライン・等比点 → 係数の環・添字 → ビット演算の添字
  assert.deepEqual(modes.map(m=>m.id),["ntt","convolution","integer","convolution_mod","convolution_u64","ntt64","ntt_avx2","ntt_doubling","convolution_large",
    "fft-real","fft-complex","convolution-fft","rader_fft","bluestein_fft",
    "middle_product","fast_middle_product","transposed_convolution","relaxed_convolution","chirp_z",
    "karatsuba","convolution_nimber","multiplicative_convolution","multidimensional_convolution","multidimensional_cyclic_convolution","gcd_lcm_convolution","min_plus_convolution",
    "fwht","bitwise_convolution"]);

  // ---- 図：帯・格子・表・詳細の表 -----------------------------------------------------------------------
  // どこかの手順でその要素が図に出る
  const seen=selector=>check(`(()=>{let seen=false;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'Home',bubbles:true}));for(let i=0;i<Viewer.current.steps;i++){if(document.querySelector(${JSON.stringify(selector)}))seen=true;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true}));}return seen;})()`);
  await load("ntt");
  await seen("#figure .strip");
  await seen("#figure table.data");
  await key("End");
  await shot("ntt");
  await load("convolution_u64");
  await click('[data-example="1"]');
  await seen("#figure .grid2d");
  await key("End");
  await shot("convolution-u64-limbs");
  await load("transposed_convolution");
  await seen("#figure .grid2d");
  await key("End");
  await shot("transposed-convolution");
  await load("multidimensional_convolution");
  await seen("#figure .grid2d");
  await key("End");
  await shot("multidimensional-convolution");
  await load("gcd_lcm_convolution");
  await seen("#details table.data");
  await key("End");
  await shot("gcd-lcm-convolution");
  await load("ntt_avx2");
  await key("End");
  await key("ArrowLeft");
  await shot("ntt-avx2");
  await load("bluestein_fft");
  await key("End");
  await key("ArrowLeft");
  await shot("bluestein-fft");

  // ---- 入力を変える：項目を直すと図と結果が新しい入力になる（64 ビットの値は文字のまま渡す）-----------------
  await load("convolution");
  await set("#field-a","1 2");await set("#field-b","3 4");await set("#field-modulus","17");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{values:"3 10 8"});
  await load("convolution_u64");
  await set("#field-a","18446744073709551615");await set("#field-b","2");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{c:"18446744073709551614"});
  await load("ntt64");
  await set("#field-op","convolution");await set("#field-a","1 2");await set("#field-b","3 4");await click("#apply-fields");
  assert.deepEqual((await current()).result,{c:"3 10 8"});
  await load("multidimensional_convolution");
  await set("#field-ashape","2");await set("#field-a","1 1");await set("#field-bshape","2");await set("#field-b","1 1");await click("#apply-fields");
  assert.deepEqual((await current()).result,{shape:"3",coefficients:"1 2 1"});
  await load("bitwise_convolution");
  await set("#field-op","and");await set("#field-a","1 2");await set("#field-b","3 4");await click("#apply-fields");
  assert.deepEqual((await current()).result,{h:"13 8"});
  await load("rader_fft");
  await set("#field-a","1 1 1");await set("#field-inverse","0");await click("#apply-fields");
  assert.deepEqual((await current()).result,{a:"3  0  0"});
  // 項数を減らすと、超えた append は length_error（満杯）
  await load("relaxed_convolution");
  await set("#field-terms","2");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  state=await current();
  assert.deepEqual(state.answers,{"0":"4","1":"13","2":"length_error（満杯）"});
  assert.deepEqual(state.result,{c:"4 13"});
  await load("gcd_lcm_convolution");
  await set("#field-kind","lcm");await click("#apply-fields");
  assert.deepEqual((await current()).result,{values:"3 18"});

  // ---- 入力の誤り：項目の誤りは図を変えず、C++ が止まる入力はその理由を出す ---------------------------------------
  await load("convolution_mod");
  const before=(await current()).result;
  await set("#field-modulus","0");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('invalid_argument')");
  assert.deepEqual((await current()).result,before);
  await set("#field-modulus","x");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('整数')");
  for(const [mode,field,value,message] of [["ntt_avx2","#field-a","1 2 3","invalid_argument"],["fast_middle_product","#field-mod","17","length_error"],
    ["karatsuba","#field-a","9223372036854775807 9223372036854775807","overflow_error"],["convolution_u64","#field-a","-1","2^64 − 1"],["ntt","#field-a","1 2 3","invalid_argument"]]){
    await load(mode);
    if(mode==="fast_middle_product"){await set("#field-a",Array(17).fill(1).join(" "));await set("#field-b","1");}
    if(mode==="karatsuba")await set("#field-b","2");
    await set(field,value);await click("#apply-fields");
    await check(`document.getElementById('fields-error').textContent.includes(${JSON.stringify(message)})`);
  }
  await load("fwht");
  await set("#field-inverse","1");await set("#field-a","1 0");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('domain_error')");
  // 誤りを直すと消え、図は新しい入力になる
  await set("#field-a","2 0");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{a:"1 1"});

  // ---- 擬似コード：NTT・FFT は最初・ビット反転の完了・各長さの合成の完了・最後のほかで行を塗る。畳み込みは ntt の中も呼び出しの行を塗り、呼び出しを出す ----
  const nowLines="[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join()";
  const calls="document.getElementById('code-calls')";
  for(const [mode,count] of [["ntt",16],["fft-real",16],["fft-complex",16],["convolution",10]]){
    await load(mode);
    await key("Home");
    await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===${count} && ${nowLines}===''`);
    await check(`(()=>{for(let i=1;i<Viewer.current.steps;i++){document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));
      const title=document.getElementById('step-title').textContent,lit=!!document.querySelector('#code li.now');
      if(lit===(/(ビット反転の完了|の合成を完了|^計算の完了)$/.test(title)&&!('${mode}'==='convolution'&&/^[ABC]: /.test(title))))return false;}return true;})()`);
  }
  // NTT の 2 手順目は順変換の開始、3 手順目はビット反転の交換
  await load("ntt");
  await key("Home");
  await key("ArrowRight");
  await check(`${nowLines}==='1' && ${calls}.hidden`);
  await key("ArrowRight");
  await check(`${nowLines}==='3,4'`);
  // 畳み込みは 0 埋めの次から ntt(A) の中。最後から戻ると、長さを切る 10 行目
  await load("convolution");
  await key("Home");
  await key("ArrowRight");
  await check(`${nowLines}==='2,3,4,5'`);
  await key("ArrowRight");
  await check(`${nowLines}==='6' && !${calls}.hidden && ${calls}.textContent==='呼び出し中：ntt(A)'`);
  await key("End");
  await key("ArrowLeft");
  await check(`${nowLines}==='10' && ${calls}.hidden`);
  for(const mode of ["integer","convolution-fft"]){await load(mode);await check("document.getElementById('code-section').hidden");}

  // ---- 名前で開く -----------------------------------------------------------------------------
  await load("ntt");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  for(const [word,mode] of [["Goldilocks","ntt64"],["montgomery","ntt_avx2"],["nimber","convolution_nimber"],["Walsh","fwht"],["Chirp","chirp_z"],["転置原理","transposed_convolution"]]){
    await set("#search-input",word);
    await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
    await check(`[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#${mode}')`);
  }
  await evaluate("document.getElementById('search-dialog').close()");
  // 名前の変わったモード（polynomial_extensions#wrap_convolution など）は新しい名前へ

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("convolution_u64");
  await mobile();
  assert.equal(await evaluate("document.documentElement.scrollWidth<=391"),true,await evaluate(overflow));
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`convolution browser: ${modes.length} modes with every example and step, strips/grids/tables/details, edited inputs, input errors, search and 390px layout passed`);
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
