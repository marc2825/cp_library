// 追加パッケージ不要。Chromium と Node.js 22 以降で、線形漸化式・母関数の図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/linear_recurrence_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
const pageUrl=pathToFileURL(path.join(root,"visualizations/linear_recurrence/index.html")).href;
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
  await load("matrix");
  const modes=await evaluate("Viewer.modes");
  // 旧 linear_recurrence の 4 件と、旧ページ（b_16_20 6 件・polynomial_extensions 4 件）から移した 10 件
  const redirects=Object.entries(moved.MOVED.linear_recurrence).flatMap(([page,list])=>list.map(mode=>[page,mode,moved.renamed(page,mode)]));
  assert.equal(redirects.length,10);
  const CORE=["matrix","kitamasa","berlekamp","bostan"];
  assert.equal(modes.length,CORE.length+redirects.length);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const [page,mode,renamed] of redirects) assert.ok(ids.has(renamed),`moved mode missing: ${page}#${mode} → ${renamed}`);
  for(const mode of CORE) assert.ok(ids.has(mode),`old linear_recurrence mode missing: ${mode}`);
  // 最初の例（C++ の使用例）の結果。計算は linear_recurrence_model_test.js・linear_recurrence_variants_model_test.js が
  // C++ の出力・素朴な実装と比べる。ここは画面へのつなぎを確かめる
  const results={
    "matrix":{"value":"55"},
    "kitamasa":{"value":"55","weights":"34 55"},
    "bostan":{"value":"55"},
    "recurrence_slice":{"values":"55 89 144 233 377 610"},
    "berlekamp":{"recurrence":"1 1","value":"55"},
    "infer_nth":{"recurrence":"1 1","value":"6765"},
    "reeds_sloane":{"recurrence":"1 1"},
    "p_recursive":{"values":"1 1 2 6 24 120"},
    "holonomic":{"value":"3628800"},
    "rational_generating_function":{"numerator":"1","denominator":"1 998244352 998244352","value":"13"},
    "coefficient_extraction":{"value":"3"},
    "polynomial_geometric_sum":{"value":"34"},
    "egf":{"values":"1 2 4 8 16"},
    "combinatorial_composition":{"values":"1 1 1 1 1"}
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
    // 最後の手順と最初の手順（998244353 の値の列・2^64 − 1・C++ の名前を含む題）で、横にはみ出さない
    for(const where of ["End","Home"]){
      await key(where);
      assert.equal(await evaluate("window.innerWidth===390 && document.documentElement.scrollWidth<=391"),true,`${mode.id} ${where}: 390px ${await evaluate(overflow)}`);
    }
    await desktop();
  }
  // メニューは定数係数の第 N 項 → 観測からの推定 → 多項式係数（P-recursive）→ 母関数
  assert.deepEqual(modes.map(m=>m.id),["matrix","kitamasa","bostan","recurrence_slice",
    "berlekamp","infer_nth","reeds_sloane",
    "p_recursive","holonomic",
    "rational_generating_function","coefficient_extraction","polynomial_geometric_sum","egf","combinatorial_composition"]);

  // ---- 図：行列・係数の帯・表 ----------------------------------------------------------------------------
  // どこかの手順でその要素が図に出る
  const seen=selector=>check(`(()=>{let seen=false;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'Home',bubbles:true}));for(let i=0;i<Viewer.current.steps;i++){if(document.querySelector(${JSON.stringify(selector)}))seen=true;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true}));}return seen;})()`);
  await load("matrix");
  await seen("#figure .grid2d");
  await key("End");
  await shot("matrix");
  await load("kitamasa");
  await seen("#figure .strip");
  await key("End");
  await shot("kitamasa");
  await load("berlekamp");
  await seen("#figure table.data");
  await key("End");
  await key("ArrowLeft");
  await shot("berlekamp");
  await load("holonomic");
  await seen("#figure table.data");
  await key("End");
  await shot("holonomic");
  await load("reeds_sloane");
  await seen("#figure .strip");
  await key("End");
  await shot("reeds-sloane");

  // ---- 入力を変える：項目を直すと図と結果が新しい入力になる（値は作業中に C++ の出力と比べた）-------------------
  // 状態と遷移行列（x ← x + 3 を 7 回、法 12）・法 1・n = 2^64 − 1・末尾だけ 1 の観測・空の観測・式の推定など
  for(const [mode,edits,want] of [
    ["matrix",{source:"custom",a:"2 1",matrix:"1 3 / 0 1",n:"7",modulus:"12"},{state:"11 1"}],
    ["matrix",{a:"2 5 9",b:"2 -3 4",n:"0",modulus:"17"},{value:"2"}],
    ["kitamasa",{modulus:"1"},{value:"0",weights:"0 0"}],
    ["kitamasa",{n:"18446744073709551615",modulus:"17"},{value:"15",weights:"3 15"}],
    ["berlekamp",{a:"0 0 1"},{recurrence:"0 0 1",value:"0"}],
    ["berlekamp",{a:""},{recurrence:"（空）",value:"0"}],
    ["berlekamp",{n:"18446744073709551615",modulus:"17"},{recurrence:"1 1",value:"15"}],
    ["bostan",{source:"recurrence",a:"0 1",b:"1 1",n:"18446744073709551615",modulus:"17"},{value:"15"}],
    ["bostan",{a:"1 1 1",b:"1 -1"},{value:"3"}],
    ["recurrence_slice",{start:"12"},{values:"144 233 377 610 987 1597"}],
    ["infer_nth",{samples:"1 2 4 8",n:"30",mod:"97"},{recurrence:"2",value:"33"}],
    ["reeds_sloane",{samples:"0 0 0"},{recurrence:"（空）"}],
    ["p_recursive",{count:"8"},{values:"1 1 2 6 24 120 720 5040"}],
    ["holonomic",{index:"9"},{value:"362880"}],
    ["holonomic",{operation:"infer",samples:"1 1 2 6 24 120 720 5040",order:"1",degree:"1"},{relation:"p0 = −t − 1、p1 = 1"}],
    ["rational_generating_function",{operation:"prefix",count:"8"},{numerator:"1",denominator:"1 998244352 998244352",value:"1 1 2 3 5 8 13 21"}],
    ["coefficient_extraction",{operation:"coefficients",p:"1",q:"1 -1 -1",n:"8"},{values:"1 1 2 3 5 8 13 21"}],
    ["polynomial_geometric_sum",{count:"18446744073709551615",mod:"17"},{value:"1"}],
    ["egf",{operation:"exp",a:"0 1",n:"5"},{values:"1 1 1 1 1"}],
    ["combinatorial_composition",{operation:"set"},{values:"1 1 499122177 166374059 291154603"}]]){
    await load(mode);
    for(const [field,value] of Object.entries(edits))await set(`#field-${field}`,value);
    await click("#apply-fields");
    assert.equal(await errorsShown(),"",`${mode} ${JSON.stringify(edits)}`);
    assert.deepEqual((await current()).result,want,`${mode} ${JSON.stringify(edits)}`);
    await walk(`${mode} edited`);
  }

  // ---- 入力の誤り：項目の誤りは図を変えず、C++ が止まる入力はその理由を出す ---------------------------------------
  await load("bostan");
  const before=(await current()).result;
  await set("#field-b","0 1");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('domain_error')");
  assert.deepEqual((await current()).result,before);
  await set("#field-a","x");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.length>0");
  assert.deepEqual((await current()).result,before);
  for(const [mode,edits,message] of [["matrix",{a:"1"},"invalid_argument"],["matrix",{source:"custom",a:"1 1",matrix:"1 2 / 3"},"正方行列"],
    ["berlekamp",{a:Array(21).fill("1").join(" ")},"20項"],["kitamasa",{n:"-1"},"範囲外"],["recurrence_slice",{count:"9",mod:"17"},"length_error"],
    ["infer_nth",{samples:Array(17).fill("1").join(" ")},"0〜16 個"],["reeds_sloane",{modulus:"0"},"invalid_argument"],
    ["p_recursive",{p:"[[0, 1], [1, -1]]"},"domain_error"],["holonomic",{index:"100",mod:"17"},"length_error"],
    ["holonomic",{operation:"infer",samples:"1 2 3"},"invalid_argument"],["rational_generating_function",{q:""},"domain_error"],
    ["coefficient_extraction",{operation:"coefficients",p:"1",q:"0 1",n:"3"},"domain_error"],["polynomial_geometric_sum",{ratio:"2147483648"},"int"],
    ["egf",{operation:"inv",a:"0 1"},"domain_error"],["combinatorial_composition",{operation:"set",f:"1"},"domain_error"]]){
    await load(mode);
    for(const [field,value] of Object.entries(edits))await set(`#field-${field}`,value);
    await click("#apply-fields");
    await check(`document.getElementById('fields-error').textContent.includes(${JSON.stringify(message)})`);
  }
  // 誤りを直すと消え、図は新しい入力になる
  await load("bostan");
  await set("#field-b","0 1");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('domain_error')");
  await set("#field-b","1 -1 -1");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{value:"55"});

  // ---- 擬似コード：Kitamasa 法は最初のほか、Berlekamp–Massey は最後のほかで行を塗る。Kitamasa 法は combine の中で呼び出しを出す ----
  const nowLines="[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join()";
  const callsText="(document.getElementById('code-calls').hidden?'':document.getElementById('code-calls').textContent)";
  const litAll=skip=>`(()=>{for(let i=1;i<Viewer.current.steps;i++){document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));
    const title=document.getElementById('step-title').textContent,lit=!!document.querySelector('#code li.now');if(lit===/${skip}/.test(title))return false;}return true;})()`;
  await load("kitamasa");
  await key("Home");
  await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===15 && ${nowLines}===''`);
  await check(litAll("^$"));
  await check(`${nowLines}==='10' && ${callsText}==='呼び出し中：kitamasa(a, c, n)'`);
  // 2 手順目は重みの準備、3 手順目からは combine の中
  await key("Home");
  await key("ArrowRight");
  await check(`${nowLines}==='3'`);
  await key("ArrowRight");
  await check(`${nowLines}==='12' && /^呼び出し中：kitamasa\\(a, c, n\\) → combine\\((r|b), b\\)$/.test(${callsText})`);
  await load("berlekamp");
  await key("Home");
  await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===12 && ${nowLines}==='1,2'`);
  await check(litAll("^計算の完了$"));
  await check(`${nowLines}===''`);
  await key("ArrowLeft");
  await check(`${nowLines}==='12' && ${callsText}===''`);
  for(const mode of ["matrix","bostan"]){await load(mode);await check("document.getElementById('code-section').hidden");}

  // ---- 名前で開く -----------------------------------------------------------------------------
  await load("matrix");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  for(const [word,mode] of [["Massey","berlekamp"],["Sloane","reeds_sloane"],["カタラン","p_recursive"],["零空間","holonomic"],["Bell","egf"],["巡回","combinatorial_composition"],["約分","rational_generating_function"],["companion","matrix"]]){
    await set("#search-input",word);
    await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
    await check(`[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#${mode}')`);
  }
  await evaluate("document.getElementById('search-dialog').close()");
  // 名前の変わったモード（polynomial_extensions#labelled → combinatorial_composition）は新しい名前へ
  assert.ok(redirects.some(([page,mode,renamed])=>page==="polynomial_extensions" && mode==="labelled" && renamed==="combinatorial_composition"));

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("matrix");
  await mobile();
  assert.equal(await evaluate("document.documentElement.scrollWidth<=391"),true,await evaluate(overflow));
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`linear_recurrence browser: ${modes.length} modes with every example and step, matrices/strips/tables, 20 edited inputs, input errors, search and 390px layout passed`);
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
