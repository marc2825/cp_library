// 追加パッケージ不要。Chromium と Node.js 22 以降で、線形代数の図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/linear_algebra_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
const pageUrl=pathToFileURL(path.join(root,"visualizations/linear_algebra/index.html")).href;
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
  const walkExpression=`(()=>{for(let i=0;i<Viewer.current.steps;i++){const figure=document.getElementById('figure');if(figure.textContent.includes('図を描けませんでした')||!figure.childElementCount)return i+': '+figure.textContent.slice(0,300);document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));}return '';})()`;
  const walk=async label=>{await key("Home");assert.equal(await evaluate(walkExpression),"",`${label}: figure`);};
  await desktop();
  await load("matrix");
  const modes=await evaluate("Viewer.modes");
  // 旧 linear_algebra の 5 件と、旧ページ（linear_algebra_extensions 12 件・transform_a 4 件・b_16_20 5 件）から移した 21 件。
  // b_16_20#matrix_tree（graph_combinatorics/matrix_tree.hpp の転送）は graph_combinatorics#trees へ移した
  const redirects=Object.entries(moved.MOVED.linear_algebra).flatMap(([page,list])=>list.map(mode=>[page,mode,moved.renamed(page,mode)]));
  assert.equal(redirects.length,21);
  const CORE=["matrix","product","power","gauss","xor"];
  assert.equal(modes.length,CORE.length+redirects.length);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const [page,mode,renamed] of redirects) assert.ok(ids.has(renamed),`moved mode missing: ${page}#${mode} → ${renamed}`);
  for(const mode of CORE) assert.ok(ids.has(mode),`old linear_algebra mode missing: ${mode}`);
  // 最初の例の結果。計算は linear_algebra_model_test.js・linear_algebra_variants_model_test.js が
  // C++ の出力・素朴な実装と比べる。ここは画面へのつなぎを確かめる
  const results={
    "matrix":{"matrix":"1 4; 2 5; 3 6"},
    "product":{"matrix":"58 64; 139 154"},
    "power":{"matrix":"89 55; 55 34"},
    "semiring_matrix":{"matrix":"2 ∞; ∞ 2"},
    "sparse_matrix":{"y":"40 -9","offsets":"0 2 3"},
    "gauss":{"status":"unique（一意）","rank":"2","particular":"1 2","basis":"（空）"},
    "inverse":{"inverse":"998244351 1; 499122178 499122176"},
    "gf2_gauss":{"status":"multiple","rank":"2","pivots":"0 1","particular":"10000000","basis":"11100000"},
    "xor":{"value":"6"},
    "space_intersection":{"basis":"0 1 0","rank":"1"},
    "low_rank_update":{"inverse":"332748118 0; 0 1","ratio":"3"},
    "determinant_any_mod":{"det":"4"},
    "determinant_integer":{"det":"1"},
    "pfaffian":{"pf":"28"},
    "permanent":{"per":"58"},
    "hafnian":{"haf":"94"},
    "characteristic_polynomial":{"coefficients":"998244351 998244348 1","polynomial":"x^2 + 998244348x + 998244351"},
    "characteristic_polynomial_fast":{"coefficients":"998244351 998244348 1","polynomial":"x^2 + 998244348x + 998244351","used":"true","attempts":"1"},
    "minimal_polynomial":{"coefficients":"0 0 1","polynomial":"x^2"},
    "frobenius_normal_form":{"factors":"x^2 + 3x + 1","form":"0 4; 1 2","basis":"0 1; 1 1","inverse":"4 1; 1 0"},
    "smith_normal_form":{"diagonal":"2 6","rank":"2","left":"1 0; -2 1","right":"1 -2; 0 1"},
    "hermite_normal_form":{"form":"2 8; 0 10","left":"0 1; -1 2","pivots":"0 1"},
    "black_box":{"y":"2 3"},
    "wiedemann":{"x":"5 8","trial":"1"},
    "gf2_polynomial":{"value":"49（110001₂ = x^5 + x^4 + 1）"},
    "finite_extension_field":{"value":"1 0","polynomial":"1","degree":"2"}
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
    // 例を順に選ぶ（C++ が例外を投げる例は、その理由を出して図を変えない）
    for(let i=1;i<mode.examples;++i){
      await click(`[data-example="${i}"]`);
      const shown=await errorsShown();
      if(shown){assert.match(shown,/C\+\+ は \w+ を投げます/,`${mode.id}: example ${i}`);continue;}
      await check(`Viewer.current.steps>0 && document.querySelector('[data-example="${i}"]').getAttribute('aria-pressed')==='true'`);
      await walk(`${mode.id} example ${i}`);
    }
    await mobile();
    // 最後の手順と最初の手順（998244353 の値の行列・長い多倍長整数・C++ の名前を含む題）で、横にはみ出さない
    for(const where of ["End","Home"]){
      await key(where);
      assert.equal(await evaluate("window.innerWidth===390 && document.documentElement.scrollWidth<=391"),true,`${mode.id} ${where}: 390px ${await evaluate(overflow)}`);
    }
    // 2 番目の例でも
    if(mode.examples>1){
      await click('[data-example="1"]');
      for(const where of ["End","Home"]){
        await key(where);
        assert.equal(await evaluate("document.documentElement.scrollWidth<=391"),true,`${mode.id} example 1 ${where}: 390px ${await evaluate(overflow)}`);
      }
    }
    await desktop();
  }
  // メニューは行列と演算 → 連立一次方程式・逆行列・部分空間 → 行列式など → 特性多項式・標準形 → ブラックボックス → 有限体の多項式
  assert.deepEqual(modes.map(m=>m.id),["matrix","product","power","semiring_matrix","sparse_matrix","gauss","inverse","gf2_gauss","xor","space_intersection","low_rank_update","determinant_any_mod","determinant_integer","pfaffian","permanent","hafnian","characteristic_polynomial","characteristic_polynomial_fast","minimal_polynomial","frobenius_normal_form","smith_normal_form","hermite_normal_form","black_box","wiedemann","gf2_polynomial","finite_extension_field"]);

  // ---- 図：行列の格子・値の帯・表 --------------------------------------------------------------------------
  // どこかの手順でその要素が図に出る
  const seen=selector=>check(`(()=>{let seen=false;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'Home',bubbles:true}));for(let i=0;i<Viewer.current.steps;i++){if(document.querySelector(${JSON.stringify(selector)}))seen=true;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true}));}return seen;})()`);
  for(const [mode,selectors] of [["gauss",["#figure .grid2d","#figure table.data"]],["inverse",["#figure .grid2d"]],["xor",["#figure table.data"]],
    ["gf2_gauss",["#figure .grid2d"]],["frobenius_normal_form",["#figure .grid2d","#figure table.data"]],["smith_normal_form",["#figure .grid2d"]],
    ["wiedemann",["#figure .strip"]],["gf2_polynomial",["#figure table.data"]]]){
    await load(mode);
    for(const selector of selectors)await seen(selector);
    await key("End");
    await shot(mode);
  }

  // ---- 入力を変える：項目を直すと図と結果が新しい入力になる（値は作業中に C++ の出力と比べた）-------------------
  for(const [mode,edits,want] of [
    ["matrix",{"a":"1 2\n3 4\n5 6"},{"matrix":"1 3 5; 2 4 6"}],
    ["product",{"modulus":"12"},{"matrix":"10 4; 7 10"}],
    ["power",{"exponent":"20","modulus":"17"},{"matrix":"15 16; 16 16"}],
    ["semiring_matrix",{"semiring":"max","a":"0 3\n-1 inf","exponent":"3"},{"matrix":"2 5; 1 2"}],
    ["sparse_matrix",{"mod":"7"},{"y":"5 5","offsets":"0 2 3"}],
    ["gauss",{"modulus":"17","rhs":"1 1"},{"status":"unique（一意）","rank":"2","particular":"12 6","basis":"（空）"}],
    ["inverse",{"a":"1 2\n2 4","mod":"17"},{"inverse":"nullopt（逆行列が無い）"}],
    ["gf2_gauss",{"b":"1 1"},{"status":"multiple","rank":"2","pivots":"0 1","particular":"01000000","basis":"11100000"}],
    ["xor",{"operation":"min","seed":"6"},{"value":"0"}],
    ["space_intersection",{"kind":"xor","xa":"3 5","xb":"6 1"},{"basis":"6","rank":"1","max":"6"}],
    ["low_rank_update",{"mod":"7"},{"inverse":"5 0; 0 1","ratio":"3"}],
    ["determinant_any_mod",{"modulus":"5"},{"det":"2"}],
    ["determinant_integer",{"a":"2 3\n4 5"},{"det":"-2"}],
    ["pfaffian",{"mod":"5"},{"pf":"3"}],
    ["permanent",{"a":"1 1 1\n1 1 1\n1 1 1"},{"per":"6"}],
    ["hafnian",{"a":"0 5\n5 0","type":"long long"},{"haf":"5"}],
    ["characteristic_polynomial",{"mod":"double"},{"coefficients":"-2 -5 1","polynomial":"x^2 − 5x − 2"}],
    ["characteristic_polynomial_fast",{"seed":"7","cutoff":"32"},{"coefficients":"998244351 998244348 1","polynomial":"x^2 + 998244348x + 998244351","used":"false","attempts":"0"}],
    ["minimal_polynomial",{"a":"2 0\n0 2","mod":"97"},{"coefficients":"95 1","polynomial":"x + 95"}],
    ["frobenius_normal_form",{"mod":"7"},{"factors":"x^2 + 5x + 1","form":"0 6; 1 2","basis":"0 1; 1 1","inverse":"6 1; 1 0"}],
    ["smith_normal_form",{"op":"congruence","b":"2 4"},{"solvable":"true","particular":"1 0","generators":"3 0 / 4 1","orders":"2 6"}],
    ["hermite_normal_form",{"a":"6 4\n2 8"},{"form":"2 8; 0 20","left":"0 1; -1 3","pivots":"0 1"}],
    ["black_box",{"op":"krylov","a":"1 1\n0 1","left":"1 0","right":"0 1","count":"4"},{"sequence":"0 1 2 3"}],
    ["wiedemann",{"mod":"7","b":"1 2"},{"x":"1 2","trial":"2"}],
    ["gf2_polynomial",{"a":"13"},{"value":"35（100011₂ = x^5 + x + 1）"}],
    ["finite_extension_field",{"op":"inverse"},{"value":"2 1","polynomial":"x + 2","degree":"2"}]
  ]){
    await load(mode);
    for(const [field,value] of Object.entries(edits))await set(`#field-${field}`,value);
    await click("#apply-fields");
    assert.equal(await errorsShown(),"",`${mode} ${JSON.stringify(edits)}`);
    assert.deepEqual((await current()).result,want,`${mode} ${JSON.stringify(edits)}`);
    await walk(`${mode} edited`);
  }

  // ---- 入力の誤り：項目の誤りは図を変えず、C++ が止まる入力はその理由を出す ---------------------------------------
  await load("inverse");
  const before=(await current()).result;
  await set("#field-a","1 2 3\n4 5 6");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('invalid_argument')");
  assert.deepEqual((await current()).result,before);
  await set("#field-a","1 x\n3 4");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.length>0");
  assert.deepEqual((await current()).result,before);
  const B62="4611686018427387904";
  for(const [mode,edits,message] of [["product",{a:"1 2\n3"},"invalid_argument"],["product",{modulus:"integer",a:"9223372036854775807",b:"2"},"overflow_error"],
    ["power",{exponent:"-1"},"範囲外"],["gauss",{epsilon:"0"},"invalid_argument"],["gf2_gauss",{variables:"9"},"invalid_argument"],
    ["sparse_matrix",{entries:"5 0 1"},"out_of_range"],["semiring_matrix",{a:"1 2"},"invalid_argument"],["determinant_integer",{a:"1 2"},"invalid_argument"],
    ["pfaffian",{a:"1 0\n0 0"},"invalid_argument"],["permanent",{type:"long long",a:`${B62} ${B62}\n${B62} ${B62}`},"overflow_error"],
    ["frobenius_normal_form",{a:"1 0 0 0 0\n0 1 0 0 0\n0 0 1 0 0\n0 0 0 1 0\n0 0 0 0 1"},"4×4"],["characteristic_polynomial_fast",{cutoff:"0"},"invalid_argument"],
    ["wiedemann",{b:"1"},"invalid_argument"],["smith_normal_form",{op:"congruence",b:"1 1",modulus:"0"},"invalid_argument"],
    ["gf2_polynomial",{a:"-1"},"invalid_argument"],["finite_extension_field",{modulus:"1 1 1"},"invalid_argument"],["low_rank_update",{u:"1 2"},"invalid_argument"]]){
    await load(mode);
    for(const [field,value] of Object.entries(edits))await set(`#field-${field}`,value);
    await click("#apply-fields");
    await check(`document.getElementById('fields-error').textContent.includes(${JSON.stringify(message)})`);
  }
  // 誤りを直すと消え、図は新しい入力になる
  await load("inverse");
  await set("#field-a","1 2 3\n4 5 6");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('invalid_argument')");
  await set("#field-a","1 2\n2 4");await set("#field-mod","17");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{inverse:"nullopt（逆行列が無い）"});

  // ---- 擬似コード：行列累乗・連立一次方程式はどの手順でも行を塗る。XOR 基底は入力と「基底の構築が完了」のほかで塗り、insert・max_xor の呼び出しを出す ----
  const nowLines="[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join()";
  for(const [mode,count,last] of [["power",6,"6"],["gauss",14,"13,14"],["xor",14,"13"]]){
    await load(mode);
    await key("Home");
    await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===${count}`);
    await check(`(()=>{for(let i=0;i<Viewer.current.steps;i++){if(i)document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));
      const title=document.getElementById('step-title').textContent,lit=!!document.querySelector('#code li.now');
      if(lit===('${mode}'==='xor'&&/^(ビットベクトルとして読む|基底の構築が完了)/.test(title)))return false;}return true;})()`);
    await check(`${nowLines}==='${last}'`);
  }
  // C++ の使用例は 3, 5, 6 を入れて max_xor(0)。2 手順目は insert(3) の始め
  await key("Home");
  await key("ArrowRight");
  await check(`${nowLines}==='1' && document.getElementById('code-calls').textContent==='呼び出し中：insert(3)'`);
  await key("End");
  await check(`document.getElementById('code-calls').textContent==='呼び出し中：max_xor(0)'`);
  for(const mode of ["matrix","product"]){await load(mode);await check("document.getElementById('code-section').hidden");}

  // ---- 名前で開く -----------------------------------------------------------------------------
  await load("matrix");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  for(const [word,mode] of [["Bareiss","determinant_integer"],["Ryser","permanent"],["Hessenberg","characteristic_polynomial"],["Woodbury","low_rank_update"],
    ["CSR","sparse_matrix"],["Berlekamp","wiedemann"],["共通部分","space_intersection"],["tropical","semiring_matrix"],["不変因子","frobenius_normal_form"],
    ["拡大体","finite_extension_field"],["交代行列","pfaffian"],["合同式","smith_normal_form"],["Strassen","characteristic_polynomial_fast"],["Fibonacci","power"]]){
    await set("#search-input",word);
    await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
    await check(`[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#${mode}')`);
  }
  await evaluate("document.getElementById('search-dialog').close()");
  // 名前の変わったモード（linear_algebra_extensions#det_mod → determinant_any_mod、transform_a#gf2 → gf2_gauss など）は新しい名前へ。
  // 同じ名前の gf2・charpoly が旧ページごとに別のヘッダを指すので、ページごとに移した先の名前が違う
  assert.ok(redirects.some(([page,mode,renamed])=>page==="transform_a" && mode==="gf2" && renamed==="gf2_gauss"));
  assert.ok(redirects.some(([page,mode,renamed])=>page==="linear_algebra_extensions" && mode==="gf2" && renamed==="gf2_polynomial"));
  assert.ok(redirects.some(([page,mode,renamed])=>page==="transform_a" && mode==="charpoly" && renamed==="characteristic_polynomial"));
  assert.ok(redirects.some(([page,mode,renamed])=>page==="linear_algebra_extensions" && mode==="charpoly" && renamed==="characteristic_polynomial_fast"));
  // 行列木定理は graph_combinatorics の全域木の数へ移した
  assert.equal(moved.target("b_16_20","matrix_tree"),"graph_combinatorics");

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("frobenius_normal_form");
  await mobile();
  assert.equal(await evaluate("document.documentElement.scrollWidth<=391"),true,await evaluate(overflow));
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`linear_algebra browser: ${modes.length} modes with every example and step, matrix grids/strips/tables, pseudo-code lines, 26 edited inputs, input errors, search and 390px layout passed`);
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
