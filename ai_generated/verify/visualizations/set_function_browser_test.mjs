// 追加パッケージ不要。Chromium と Node.js 22 以降で、集合関数の図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/set_function_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
const pageUrl=pathToFileURL(path.join(root,"visualizations/set_function/index.html")).href;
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
  await load("submask");
  const modes=await evaluate("Viewer.modes");
  // 旧 set_function の 7 件と、旧ページ（b_16_20 4 件・polynomial_extensions 3 件・transform_a 1 件・advanced 1 件）から移した 9 件
  const redirects=Object.entries(moved.MOVED.set_function).flatMap(([page,list])=>list.map(mode=>[page,mode,moved.renamed(page,mode)]));
  assert.equal(redirects.length,9);
  const CORE=["submask","supermask","sos","subset-zeta","subset-mobius","superset-zeta","superset-mobius"];
  assert.equal(modes.length,CORE.length+redirects.length);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const [page,mode,renamed] of redirects) assert.ok(ids.has(renamed),`moved mode missing: ${page}#${mode} → ${renamed}`);
  for(const mode of CORE) assert.ok(ids.has(mode),`old set_function mode missing: ${mode}`);
  // 最初の例（C++ の使用例）の結果。計算は set_function_model_test.js・set_function_variants_model_test.js が
  // C++ の出力・素朴な実装と比べる。ここは画面へのつなぎを確かめる
  const results={
    "submask":{"sets": "10 8 2 0", "count": "4"},
    "supermask":{"sets": "2 3 6 7 10 11 14 15", "count": "8"},
    "sos":{"values": "3 4 7 10"},
    "subset-zeta":{"values": "1 3 4 10"},
    "subset-mobius":{"values": "1 2 3 4"},
    "superset-zeta":{"values": "10 6 7 4"},
    "superset-mobius":{"values": "1 2 3 4"},
    "ranked_zeta_transform":{"table": "1 1 1 1 / 0 2 3 5 / 0 0 0 4", "restored": "1 2 3 4"},
    "subset_convolution":{"values": "5 16 22 60"},
    "fast_subset_convolution":{"values": "1 3 4 10"},
    "intersection_convolution":{"table": "1 3 4 10 / 0 2 3 13 / 0 0 0 4"},
    "online_subset_convolution":{"values": "1 3 4 10"},
    "set_power_series":{"values": "1 2 3 11"},
    "sps_composition":{"values": "1 2 2 2"},
    "set_partition":{"table": "1 0 0 0 0 0 0 0 / 0 1 1 1 1 1 1 1 / 0 0 0 1 0 1 1 3 / 0 0 0 0 0 0 0 1"},
    "sps_power_projection":{"values": "1 9 12 0 0"}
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
    // 最後の手順と最初の手順（998244353 の値の列・64 ビットの mask・C++ の名前を含む題）で、横にはみ出さない
    for(const where of ["End","Home"]){
      await key(where);
      assert.equal(await evaluate("window.innerWidth===390 && document.documentElement.scrollWidth<=391"),true,`${mode.id} ${where}: 390px ${await evaluate(overflow)}`);
    }
    // 最後の例（64 ビットの mask など）でも
    if(mode.examples>1){
      await click(`[data-example="${mode.examples-1}"]`);
      for(const where of ["End","Home"]){
        await key(where);
        assert.equal(await evaluate("document.documentElement.scrollWidth<=391"),true,`${mode.id} last example ${where}: 390px ${await evaluate(overflow)}`);
      }
    }
    await desktop();
  }
  // メニューは列挙 → ゼータ・メビウス変換 → 部分集合畳み込み → 集合冪級数
  assert.deepEqual(modes.map(m=>m.id),["submask","supermask","sos","subset-zeta","subset-mobius","superset-zeta","superset-mobius","ranked_zeta_transform",
    "subset_convolution","fast_subset_convolution","intersection_convolution","online_subset_convolution",
    "set_power_series","sps_composition","set_partition","sps_power_projection"]);

  // ---- 図：段階の表・値の帯・表 ----------------------------------------------------------------------------
  // どこかの手順でその要素が図に出る
  const seen=selector=>check(`(()=>{let seen=false;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'Home',bubbles:true}));for(let i=0;i<Viewer.current.steps;i++){if(document.querySelector(${JSON.stringify(selector)}))seen=true;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true}));}return seen;})()`);
  await load("submask");
  await seen("#figure table.data");
  await key("End");
  await shot("submask");
  await load("subset-zeta");
  await seen("#figure .grid2d");
  await seen("#figure .strip");
  // 注目する集合への寄与の表は詳細欄に出る
  await check("document.getElementById('details').textContent.includes('への寄与')");
  await key("End");
  await shot("subset-zeta");
  await load("subset_convolution");
  await seen("#figure .grid2d");
  await key("End");
  await shot("subset-convolution");
  await load("online_subset_convolution");
  await seen("#figure table.data");
  await key("End");
  await shot("online");
  await load("set_partition");
  await seen("#figure .grid2d");
  await key("End");
  await shot("set-partition");

  // ---- 入力を変える：項目を直すと図と結果が新しい入力になる（値は作業中に C++ の出力と比べた）-------------------
  for(const [mode,edits,want] of [
["submask",{"mask":"5","bits":"3"},{"sets":"5 4 1 0","count":"4"}],
    ["submask",{"includeEmpty":"false"},{"sets":"10 8 2","count":"3"}],
    ["supermask",{"mask":"5","bits":"3"},{"sets":"5 7","count":"2"}],
    ["sos",{"operation":"min"},{"values":"3 1 3 1"}],
    ["subset-zeta",{"modulus":"12","values":"5 7 9 11"},{"values":"5 0 2 8"}],
    ["subset-mobius",{"values":"1 3 4 10 6 14 16 36","focus":"7"},{"values":"1 2 3 4 5 6 7 8"}],
    ["superset-zeta",{"values":"1 1 1 1 1 1 1 1"},{"values":"8 4 4 2 4 2 2 1"}],
    ["superset-mobius",{"modulus":"998244353"},{"values":"1 2 3 4"}],
    ["ranked_zeta_transform",{"mobius":"no"},{"table":"1 1 1 1 / 0 2 3 5 / 0 0 0 4"}],
    ["subset_convolution",{"b":"1 1 1 1"},{"values":"1 3 4 10"}],
    ["fast_subset_convolution",{"mod":"7"},{"values":"1 3 4 3"}],
    ["intersection_convolution",{"mod":"12"},{"table":"1 3 4 10 / 0 2 3 1 / 0 0 0 4"}],
    ["online_subset_convolution",{"a":"2 2 3 4"},{"values":"2 4 5 11"}],
    ["set_power_series",{"operation":"log","f":"1 2 3 11"},{"values":"0 2 3 5"}],
    ["sps_composition",{"outer":"1 1"},{"values":"1 1 1 0"}],
    ["set_partition",{"api":"sum"},{"values":"1 1 1 2 1 2 2 5"}],
    ["sps_power_projection",{"count":"3"},{"values":"1 9 12"}]
  ]){
    await load(mode);
    for(const [field,value] of Object.entries(edits))await set(`#field-${field}`,value);
    await click("#apply-fields");
    assert.equal(await errorsShown(),"",`${mode} ${JSON.stringify(edits)}`);
    assert.deepEqual((await current()).result,want,`${mode} ${JSON.stringify(edits)}`);
    await walk(`${mode} edited`);
  }

  // ---- 入力の誤り：項目の誤りは図を変えず、C++ が止まる入力はその理由を出す ---------------------------------------
  await load("set_power_series");
  const before=(await current()).result;
  await set("#field-f","1 2 3 5");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('domain_error')");
  assert.deepEqual((await current()).result,before);
  await set("#field-f","x");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.length>0");
  assert.deepEqual((await current()).result,before);
  for(const [mode,edits,message] of [["supermask",{mask:"8",bits:"3"},"invalid_argument"],["submask",{mask:"-1"},"非負"],
    ["sos",{values:"1 2 3"},"invalid_argument"],["subset-zeta",{values:"9223372036854775807 1",focus:"0"},"overflow_error"],["subset-mobius",{focus:"9"},"範囲外"],
    ["ranked_zeta_transform",{f:"1 2 3"},"invalid_argument"],["subset_convolution",{b:"1 1"},"invalid_argument"],
    ["fast_subset_convolution",{a:"2147483648 1 1 1"},"int"],["intersection_convolution",{g:""},"invalid_argument"],
    ["online_subset_convolution",{bits:"1"},"length_error"],["online_subset_convolution",{bits:"25"},"length_error"],
    ["sps_composition",{inner:"1 2 3"},"invalid_argument"],["set_partition",{api:"sum",mod:"12"},"static_assert"],
    ["sps_power_projection",{weights:"1 1"},"invalid_argument"]]){
    await load(mode);
    for(const [field,value] of Object.entries(edits))await set(`#field-${field}`,value);
    await click("#apply-fields");
    await check(`document.getElementById('fields-error').textContent.includes(${JSON.stringify(message)})`);
  }
  // 誤りを直すと消え、図は新しい入力になる
  await load("set_power_series");
  await set("#field-f","1 2 3 5");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('domain_error')");
  await set("#field-f","0 2 3 5");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,{values:"1 2 3 11"});

  // ---- 擬似コード：列挙はどの手順でも行を塗る。変換は段階の開始で for の行、更新で代入の行を塗り、ほかの手順は塗らない ---------------
  for(const [mode,count] of [["submask",6],["supermask",6],["sos",5],["subset-zeta",4],["subset-mobius",4],["superset-zeta",4],["superset-mobius",4]]){
    await load(mode);
    await key("Home");
    await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===${count}`);
    await check(`(()=>{const enumeration=${mode.endsWith("mask")},update='${mode==="sos"?"3,4,5":"3,4"}';
      for(let i=0;i<Viewer.current.steps;i++){if(i)document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));
        const title=document.getElementById('step-title').textContent,now=[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join();
        const want=enumeration?null:/段階を開始$/.test(title)?'1':/を更新$/.test(title)?update:'';
        if(enumeration?now==='':now!==want)return false;}
      return true;})()`);
  }
  await load("subset_convolution");
  await check("document.getElementById('code-section').hidden");

  // ---- 名前で開く -----------------------------------------------------------------------------
  await load("submask");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  for(const [word,mode] of [["SOS","sos"],["popcount","ranked_zeta_transform"],["disjoint","subset_convolution"],["PrimeField","fast_subset_convolution"],
    ["交差","intersection_convolution"],["relaxed","online_subset_convolution"],["Bell","set_partition"],["Horner","sps_composition"],["モーメント","sps_power_projection"]]){
    await set("#search-input",word);
    await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
    await check(`[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#${mode}')`);
  }
  await evaluate("document.getElementById('search-dialog').close()");
  // 名前の変わったモード（transform_a#ranked → ranked_zeta_transform など）は新しい名前へ
  assert.ok(redirects.some(([page,mode,renamed])=>page==="transform_a" && mode==="ranked" && renamed==="ranked_zeta_transform"));
  assert.ok(redirects.some(([page,mode,renamed])=>page==="advanced" && mode==="subset" && renamed==="subset_convolution"));
  // transform_a#intersection（線形空間の交差）は線形代数のページへ移した
  assert.equal(moved.target("transform_a","intersection"),"linear_algebra");

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("submask");
  await mobile();
  assert.equal(await evaluate("document.documentElement.scrollWidth<=391"),true,await evaluate(overflow));
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`set_function browser: ${modes.length} modes with every example and step, stage grids/strips/tables, pseudo-code lines, 17 edited inputs, input errors, search and 390px layout passed`);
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
