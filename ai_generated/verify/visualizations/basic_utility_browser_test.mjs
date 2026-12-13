// 追加パッケージ不要。Chromium と Node.js 22 以降で、基本ユーティリティの図解（新しい共通 UI、43 件）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/basic_utility_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
const pageUrl=pathToFileURL(path.join(root,"visualizations/basic_utility/index.html")).href;
// 最初の例の結果は、同じモデルを Node.js で動かした値と比べる（モデルと C++ の一致は basic_utility_model_test.js で確かめる）
const require=createRequire(import.meta.url),V="../../visualizations/";
globalThis.NTModular=require(V+"number_theory_basic/modular_model.js");globalThis.LongDouble=require(V+"numerical_analysis/long_double.js");
for(const [name,file] of [["BUModint","modint"],["BUEnumeration","enumeration"],["BUSearch","search"],["BUStructure","structure"],["BUMemory","memory"]])globalThis[name]=require(V+"basic_utility/"+file+"_model.js");
let nodePage;globalThis.Viewer={start:p=>{nodePage=p;}};globalThis.Figures={};globalThis.location={hash:""};globalThis.history={replaceState(){}};
require(V+"basic_utility/app.js");delete globalThis.Viewer;delete globalThis.location;delete globalThis.history;
const fieldsOf=(mode,input)=>Object.fromEntries(mode.fields.map(f=>[f.key,String(input[f.key]===undefined?"":input[f.key]).trim()]));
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
  const walkExpression=`(()=>{for(let i=0;i<Viewer.current.steps;i++){const figure=document.getElementById('figure');if(figure.textContent.includes('図を描けませんでした')||!figure.childElementCount)return i+': '+figure.textContent.slice(0,300);document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));}return '';})()`;
  const walk=async label=>{await key("Home");assert.equal(await evaluate(walkExpression),"",`${label}: figure`);};
  await desktop();
  await load("static_modint");
  const modes=await evaluate("Viewer.modes");
  assert.equal(modes.length,43);
  assert.deepEqual(modes.map(m=>m.id),nodePage.modes.map(m=>m.id));
  // foundation・foundation_structures・foundation_tools・big_integer・a_priority・b_1_6・utility_search から移した（big_integer の 4 モードは 1 件に）。
  // a_priority の商の列挙と b_1_6 の整数の k 乗根は、同じヘッダの図解がある基本数論のページへ移した
  const redirects=[...Object.entries(moved.MOVED.basic_utility).flatMap(([page,list])=>list.map(mode=>[page,mode,moved.renamed(page,mode),"basic_utility"])),
    ["a_priority","quotient_enumeration","quotient_enumeration","number_theory_basic"],["b_1_6","integer_kth_root","integer_kth_root","number_theory_basic"]];
  assert.equal(redirects.length,47);
  for(const mode of modes){
    await load(mode.id);
    state=await current();
    assert.equal(state.mode,mode.id);
    assert.equal(await text("#mode-name"),mode.title);
    assert.equal(await errorsShown(),"",`${mode.id}: error on first example`);
    const local=nodePage.modes.find(m=>m.id===mode.id);
    assert.deepEqual(state.result,JSON.parse(JSON.stringify(local.run(fieldsOf(local,local.examples[0].input)).result)),`${mode.id} result`);
    await walk(mode.id);
    await key("End");
    await check("Viewer.current.position===Viewer.current.steps-1 && document.getElementById('next').disabled");
    await check("!document.getElementById('results-section').hidden");
    await checkLinks();
    for(let i=1;i<mode.examples;++i){
      await click(`[data-example="${i}"]`);
      const shown=await errorsShown();
      // C++ が最初に例外を投げる例（名前に例外の種類）と、C++ では debug assert で止まる例は、図を出さずに理由を出す
      if(shown){assert.match(shown,/C\+\+ は \w+ を投げます|debug assert/,`${mode.id}: example ${i}`);assert.match(local.examples[i].name,/[a-z_]+_error|invalid_argument|out_of_range|debug assert/,`${mode.id}: example ${i} name`);continue;}
      await check(`Viewer.current.steps>0 && document.querySelector('[data-example="${i}"]').getAttribute('aria-pressed')==='true'`);
      await walk(`${mode.id} example ${i}`);
    }
    await mobile();
    for(let i=0;i<mode.examples;++i){
      await click(`[data-example="${i}"]`);
      for(const where of ["End","Home"]){
        await key(where);
        assert.equal(await evaluate("window.innerWidth===390 && document.documentElement.scrollWidth<=391"),true,`${mode.id} example ${i} ${where}: 390px ${await evaluate(overflow)}`);
      }
    }
    await desktop();
    if(["montgomery_modint","big_integer","permutation","meet_in_the_middle","range_set","permutation_tree","hash_map","arena","fast_io"].includes(mode.id)){await click('[data-example="0"]');await key("End");await key("ArrowLeft");await shot(mode.id);}
  }

  // ---- 入力を変える（値は basic_utility_model_test.js で C++ と比べたモデルの値）------------------------------
  for(const [mode,edits,want] of [
    ["static_modint", {"exponent":"-1"}, {"a":"7","b":"5","sum":"0","difference":"2","product":"11","power":"invalid_argument","inverse":"5","quotient":"11"}],
    ["big_integer", {"b":"0"}, {"a":"123456789012345678901234567890","a_hex":"18ee90ff6c373e0ee4e3f0ad2","b":"0","sum":"123456789012345678901234567890","difference":"123456789012345678901234567890","product":"0","quotient":"domain_error","remainder":"domain_error","gcd":"123456789012345678901234567890","lcm":"0"}],
    ["binary_rational", {"x":"0.1"}, {"x":"0.1","from_binary":"14757395258967641293 / 2^67","r":"1 / 2","to_long_double":"0.5","round_trip":"0.09999999999999999997"}],
    ["gray_code", {"bits":"3"}, {"codes":"0 1 3 2 6 7 5 4","encode":"4","decode":"5"}],
    ["permutation_rank", {"rank":"5"}, {"unrank":"2 1 0","rank":"5"}],
    ["meet_in_the_middle", {"target":"3"}, {"best_leq":"和 3、mask 1","count_leq":"8","count_equal":"2","count_range":"6"}],
    ["stern_brocot_tree", {"p":"5","q":"3"}, {"path":"R1 L1 R1","fraction":"5/3","given_fraction":"3/2"}],
    ["range_set", {"ops":"insert 0 3; insert 3 5; contains 4"}, {"intervals":"[0, 5)","interval_count":"1","answers":"1"}],
    ["dynamic_mex", {"ops":"insert 0; insert 2; mex; insert 1; mex"}, {"answers":"1 3","mex":"3","size":"3"}],
    ["hash_map", {"hash":"std"}, {"answers":"7,0 1 0","for_each":"（空）","size":"0","capacity":"8"}],
    ["arena", {"block":"1"}, {"answers":"0 1 2 10 20 30","size":"3","capacity":"3"}],
    ["grid", {"operation":"transpose"}, {"neighbors":"(0, 2) (1, 1) (0, 0)","count":"3","result":"ad / be / cf"}],
    ["fast_io", {"buffer":"4"}, {"values":"-42 hello 1.25","read":"true","output":"-42 hello ⏎ 1.25"}],
  ]){
    await load(mode);
    for(const [field,value] of Object.entries(edits))await set(`#field-${field}`,value);
    await click("#apply-fields");
    assert.equal(await errorsShown(),"",`${mode} ${JSON.stringify(edits)}`);
    assert.deepEqual((await current()).result,want,`${mode} ${JSON.stringify(edits)}`);
    await walk(`${mode} edited`);
  }

  // ---- 入力の誤り：C++ の例外の種類や入力の範囲を出し、図は変えない -----------------------------------------------------
  for(const [mode,edits,message] of [["static_modint",{mod:"0"},"1〜2^32 − 1"],["montgomery_modint",{mod:"10"},"invalid_argument"],
    ["barrett_reduction",{mod:"0"},"invalid_argument"],["permutation",{p:"0 0 1"},"invalid_argument"],["multiple_enumeration",{step:"0"},"debug assert"],
    ["range_set",{ops:"insert 5 3"},"debug assert"],["seeded_hash",{key:"[1, \"a\"]"},"同じ型"],["arena",{block:"9"},"1〜8"],["fast_io",{types:"int256"},"int256"]]){
    await load(mode);
    const was=(await current()).result;
    for(const [field,value] of Object.entries(edits))await set(`#field-${field}`,value);
    await click("#apply-fields");
    await check(`document.getElementById('fields-error').textContent.includes(${JSON.stringify(message)})`);
    assert.deepEqual((await current()).result,was);
  }

  // ---- 擬似コード：尺取り法・最大部分配列和・基数ソートはどの手順でも行を塗る。ほかの図解には付けない ----
  const nowLines="[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join()";
  for(const [mode,count,first,last] of [["two_pointers",8,"1","8"],["maximum_subarray",9,"1,2","9"],["radix_sort",10,"1,2","4,5,6,8,9"]]){
    await load(mode);
    await key("Home");
    await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===${count} && ${nowLines}==='${first}'`);
    await check(`(()=>{for(let i=1;i<Viewer.current.steps;i++){document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));if(!document.querySelector('#code li.now'))return false;}return true;})()`);
    await check(`${nowLines}==='${last}'`);
  }
  // 最大部分配列和の C++ の使用例（-2 3 -1 3 -5）：i = 1 は前の sum が負なので捨てて始め直し、best も更新する
  await load("maximum_subarray");
  await key("Home");
  await key("ArrowRight");
  await key("ArrowRight");
  await check(`${nowLines}==='5,6,8'`);
  for(const mode of ["static_modint","unimodal_search","range_set","hash_map"]){await load(mode);await check("document.getElementById('code-section').hidden");}

  // ---- 名前で開く -----------------------------------------------------------------------------
  await load("static_modint");
  await key("k",{ctrl:true});
  for(const [word,mode] of [["montgomery","montgomery_modint"],["多倍長","big_integer"],["popcount","bit_operations"],["カタラン","parentheses"],["kadane","maximum_subarray"],
    ["半分全列挙","meet_in_the_middle"],["stern","stern_brocot_tree"],["mex","dynamic_mex"],["開番地","hash_map"],["scanner","fast_io"]]){
    await set("#search-input",word);
    await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
    await check(`[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#${mode}')`);
  }
  await evaluate("document.getElementById('search-dialog').close()");

  assert.deepEqual(errors,[]);
  console.log(`basic utility browser: ${modes.length} modes with every example and step, edited inputs, error messages, search and 390px layout passed`);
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
