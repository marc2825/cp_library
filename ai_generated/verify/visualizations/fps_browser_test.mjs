// 追加パッケージ不要。Chromium と Node.js 22 以降で、多項式・形式的冪級数の図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/fps_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
const moved=createRequire(import.meta.url)("../../visualizations/assets/moved.js");
const pageUrl=pathToFileURL(path.join(root,"visualizations/fps/index.html")).href;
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
  await load("polynomial");
  const modes=await evaluate("Viewer.modes");
  // 旧 fps の 12 件と、旧ページ（polynomial_extensions 13 件・b_16_20 8 件）から移した 21 件
  const redirects=Object.entries(moved.MOVED.fps).flatMap(([page,list])=>list.map(mode=>[page,mode,moved.renamed(page,mode)]));
  assert.equal(redirects.length,21);
  const CORE=["polynomial","calculus","inv","log","exp","pow","sqrt","division","multipoint","interpolation","taylor","bostan"];
  assert.equal(modes.length,CORE.length+redirects.length);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const [page,mode,renamed] of redirects) assert.ok(ids.has(renamed),`moved mode missing: ${page}#${mode} → ${renamed}`);
  for(const mode of CORE) assert.ok(ids.has(mode),`old fps mode missing: ${mode}`);
  // 最初の例の結果。計算は fps_model_test.js・fps_variants_model_test.js が C++ の出力・素朴な実装と比べる。ここは画面へのつなぎを確かめる
  const results={
    "polynomial":{"values":"0 3 3"},
    "calculus":{"values":"2 6"},
    "division":{"q":"3 16 4","r":"15"},
    "taylor":{"values":"0 14 3"},
    "polynomial_prefix_sum":{"sum":"0 8 9","formula":"−8x^2 + 8x"},
    "inv":{"values":"1 1 1 1 1 1"},
    "log":{"values":"0 1 8 6 4"},
    "exp":{"values":"1 1 9 3 5"},
    "pow":{"values":"0 0 0 8 12 6 1"},
    "sqrt":{"values":"0 2 1 0 0 0"},
    "sparse_fps":{"values":"1 1 1 1 1"},
    "online_fps":{"values":"1 1 499122177 166374059"},
    "compositional_inverse":{"values":"0 1 998244352 2"},
    "differential_equation":{"values":"1 1 1 1 1 1"},
    "multivariate_fps":{"values":"1 1 1 2"},
    "bostan":{"values":"4"},
    "power_projection":{"values":"1 5 11 4"},
    "composition":{"values":"6 8 3"},
    "fast_composition":{"values":"1 2 7 12 12 0"},
    "fractional_linear_transform":{"values":"1 2 5 8 11"},
    "sharp_p_subset_sum":{"values":"2 2 4 4 2 2"},
    "multipoint":{"values":"1 6 0"},
    "interpolation":{"values":"1 2 3"},
    "subproduct_tree":{"product":"x^3 − 6x^2 + 11x − 6","values":"2 5 10"},
    "partial_fraction":{"polynomial":"0","parts":"0/(x − 1)^1 + 1/(x − 1)^2"},
    "polynomial_matrix":{"det":"x^2 − 1"},
    "polynomial_gcd":{"gcd":"998244352 1","formula":"x − 1"},
    "polynomial_extended_gcd":{"gcd":"x − 1","first":"0","second":"1"},
    "polynomial_mod_pow":{"value":"3 5","formula":"5x + 3"},
    "polynomial_resultant":{"value":"2"},
    "polynomial_factorization":{"leading":"2","factors":"(x − 1)^4"},
    "polynomial_roots":{"roots":"1 2"},
    "composed_polynomial":{"poly":"x^2 − 9x + 20"}
  };
  assert.deepEqual(Object.keys(results).sort(),[...ids].sort());
  for(const mode of modes){
    await load(mode.id);
    state=await current();
    assert.equal(state.mode,mode.id);
    assert.equal(await text("#mode-name"),mode.title);
    assert.equal(await errorsShown(),"",`${mode.id}: error on first example`);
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
    // 最後の手順と最初の手順（998244353 の値の列や C++ の名前を含む題）で、横にはみ出さない
    for(const where of ["End","Home"]){
      await key(where);
      assert.equal(await evaluate("window.innerWidth===390 && document.documentElement.scrollWidth<=391"),true,`${mode.id} ${where}: 390px ${await evaluate(overflow)}`);
    }
    await desktop();
  }
  // メニューは基本演算 → Newton 法・係数の漸化式 → 係数の取り出し・合成 → 多点評価・補間 → 有限体の多項式
  assert.deepEqual(modes.map(m=>m.id),["polynomial","calculus","division","taylor","polynomial_prefix_sum",
    "inv","log","exp","pow","sqrt","sparse_fps","online_fps","compositional_inverse","differential_equation","multivariate_fps",
    "bostan","power_projection","composition","fast_composition","fractional_linear_transform","sharp_p_subset_sum",
    "multipoint","interpolation","subproduct_tree","partial_fraction","polynomial_matrix",
    "polynomial_gcd","polynomial_extended_gcd","polynomial_mod_pow","polynomial_resultant","polynomial_factorization","polynomial_roots","composed_polynomial"]);

  // ---- 図：係数の帯・表（積木・互除法・行列）--------------------------------------------------------------
  // どこかの手順でその要素が図に出る
  const seen=selector=>check(`(()=>{let seen=false;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'Home',bubbles:true}));for(let i=0;i<Viewer.current.steps;i++){if(document.querySelector(${JSON.stringify(selector)}))seen=true;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true}));}return seen;})()`);
  await load("inv");
  await seen("#figure .strip");
  await key("End");
  await shot("inv");
  await load("multipoint");
  await seen("#figure table.data");
  await key("End");
  await key("ArrowLeft");
  await shot("multipoint");
  await load("polynomial_factorization");
  await seen("#figure table.data");
  await key("End");
  await shot("factorization");
  await load("power_projection");
  await seen("#figure table.data");
  await key("End");
  await shot("power-projection");
  await load("multivariate_fps");
  await seen("#figure .strip");
  await key("End");
  await shot("multivariate");

  // ---- 入力を変える：項目を直すと図と結果が新しい入力になる（998244353 の値・uint64 の指数は文字のまま渡す）---------
  await load("polynomial");
  await set("#field-operation","multiply");await set("#field-a","1 2");await set("#field-b","3 4");await set("#field-modulus","17");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{values:"3 10 8"});
  await load("pow");
  await set("#field-a","1 1");await set("#field-exponent","18446744073709551615");await set("#field-precision","3");await set("#field-modulus","998244353");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  // k = 2^64 − 1 を法で割った余り 932051909 と C(k, 2)
  assert.deepEqual((await current()).result,{values:"1 932051909 748190874"});
  await load("polynomial_gcd");
  await set("#field-a","-1 0 1");await set("#field-b","1 1");await click("#apply-fields");
  assert.deepEqual((await current()).result,{gcd:"1 1",formula:"x + 1"});
  await load("sparse_fps");
  await set("#field-op","exp");await set("#field-terms","[[1, 1]]");await set("#field-n","4");await set("#field-mod","7");await click("#apply-fields");
  assert.deepEqual((await current()).result,{values:"1 1 4 6"});
  await load("polynomial_matrix");
  await set("#field-matrix","[[[1, 1]]]");await set("#field-op","prefix_product");await set("#field-count","5");await click("#apply-fields");
  assert.deepEqual((await current()).result,{product:"120"});
  // 容量を減らすと、超えた append は length_error で止まり、それまでの値が残る
  await load("online_fps");
  await set("#field-terms","2");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{values:"1 1",error:"length_error"});

  // ---- 入力の誤り：項目の誤りは図を変えず、C++ が止まる入力はその理由を出す ---------------------------------------
  await load("inv");
  const before=(await current()).result;
  await set("#field-a","0 1");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('domain_error')");
  assert.deepEqual((await current()).result,before);
  await set("#field-a","x");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('整数')");
  for(const [mode,edits,message] of [["division",{b:"0"},"domain_error"],["inv",{precision:"9",modulus:"17"},"length_error"],
    ["polynomial_mod_pow",{modulus:""},"domain_error"],["sparse_fps",{terms:"[[1]]"},"[次数, 係数]"],["composed_polynomial",{a:""},"domain_error"],
    ["fast_composition",{g:"1 1"},"domain_error"],["polynomial_matrix",{matrix:"[[[1], [2]]]"},"invalid_argument"],
    ["polynomial_gcd",{a:"1 1 1 1 1 1 1 1 1",mod:"17"},"length_error"]]){
    await load(mode);
    for(const [field,value] of Object.entries(edits))await set(`#field-${field}`,value);
    await click("#apply-fields");
    await check(`document.getElementById('fields-error').textContent.includes(${JSON.stringify(message)})`);
  }
  // 誤りを直すと消え、図は新しい入力になる
  await load("division");
  await set("#field-b","0");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('domain_error')");
  await set("#field-b","1 1");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{q:"3 16 4",r:"15"});

  // ---- 名前で開く・旧 URL の転送 -----------------------------------------------------------------------------
  await load("polynomial");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  for(const [word,mode] of [["Tonelli","sqrt"],["Cantor","polynomial_factorization"],["Kinoshita","fast_composition"],["Bareiss","polynomial_matrix"],["ベズー","polynomial_extended_gcd"],["部分分数","partial_fraction"],["relaxed","online_fps"]]){
    await set("#search-input",word);
    await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
    await check(`[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#${mode}')`);
  }
  await evaluate("document.getElementById('search-dialog').close()");
  // 名前の変わったモード（polynomial_extensions#composition → fast_composition など）は新しい名前へ
  for(const [page,mode,renamed] of redirects){
    await command("Page.navigate",{url:pathToFileURL(path.join(root,`visualizations/${page}/index.html`)).href+`#${mode}`});
    await waitFor(`location.pathname.endsWith('/fps/index.html') && !!window.Viewer && Viewer.current.mode===${JSON.stringify(renamed)}`);
  }

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("polynomial_matrix");
  await mobile();
  assert.equal(await evaluate("document.documentElement.scrollWidth<=391"),true,await evaluate(overflow));
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`fps browser: ${modes.length} modes with every example and step, strips/tables, edited inputs, input errors, search, ${redirects.length} redirects and 390px layout passed`);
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
