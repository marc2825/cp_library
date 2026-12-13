// 追加パッケージ不要。Chromium と Node.js 22 以降で、文字列アルゴリズムの図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/string_algorithm_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
const pageUrl=pathToFileURL(path.join(root,"visualizations/string_algorithm/index.html")).href;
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
  await load("z");
  const modes=await evaluate("Viewer.modes");
  // 旧 string_algorithm の 8 件と、旧ページ（string_extensions 11 件・b_21_25 7 件・final_a 4 件・advanced 2 件）から移した 24 件
  const redirects=Object.entries(moved.MOVED.string_algorithm).flatMap(([page,list])=>list.map(mode=>[page,mode,moved.renamed(page,mode)]));
  assert.equal(redirects.length,24);
  const CORE=["z","prefix","kmp","hash","trie","suffix","lcp","manacher"];
  assert.equal(modes.length,CORE.length+redirects.length);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const [page,mode,renamed] of redirects) assert.ok(ids.has(renamed),`moved mode missing: ${page}#${mode} → ${renamed}`);
  for(const mode of CORE) assert.ok(ids.has(mode),`old string_algorithm mode missing: ${mode}`);
  // 最初の例の結果。計算は string_algorithm_model_test.js・string_algorithm_variants_model_test.js が
  // C++ の出力・素朴な実装と比べる。ここは画面へのつなぎを確かめる
  const results={
    "z":{"values":"12 1 0 0 3 1 0 0 2 2 1 0"},
    "prefix":{"values":"0 0 1 2 3 0 1"},
    "kmp":{"values":"0 2 4"},
    "border_tree":{"parents":"0 0 0 1 2 3 4","borders":"2 4","periods":"2 4 6","is_border":"true","prefix_occurrences":"7 3 3 2 2 1 1"},
    "online_z":{"query":"4","values":"6 0 4 0 2 0"},
    "wildcard_pattern_matching":{"positions":"0 2 4"},
    "hash":{"hash":"835043316 835066741","other_hash":"550960214 745570123","equal":"false","lcp":"4"},
    "rolling_hash_2d":{"hash":"50382975 437864808","other_hash":"50382975 437864808","equal":"true"},
    "dynamic_rolling_hash":{"text":"zbxa","answers":"ok | ok | ok | 930744684 777765152"},
    "suffix":{"values":"5 3 1 0 4 2"},
    "lcp":{"values":"1 3 0 0 2"},
    "suffix_tree":{"nodes":"7","contains":"true","occurrences":"1 3"},
    "burrows_wheeler":{"last":"annb$aa","primary":"4","inverse":"banana"},
    "fm_index":{"interval":"[2, 4)","count":"2","locate":"1 3"},
    "lempel_ziv":{"factors":"a (0, 4) b (0, 6)","count":"4"},
    "multi_string_compare":{"answers":"3 -1"},
    "substring_period":{"is_period":"true","minimum_repetition_period":"2","repetition_count":"3"},
    "runs_enumeration":{"runs":"[0, 6) 周期 2"},
    "trie":{"size":"3","answers":"+ app → 1 / + apple → 1 / + app → 2 / + （空） → 1 / ? app → 2 / ^ app → 3 / - app → 1 / ? app → 1 / ? ap → 0 / ? （空） → 1"},
    "aho_corasick":{"node_count":"6","counts":"2 1","matches":"(1, 3) (0, 3) (0, 5)"},
    "suffix_automaton":{"states":"8","contains":"true","first_occurrence":"1","count_occurrences":"2","distinct_substrings":"12","longest_common_substring":"text[1, 5) = other[0, 4)（長さ 4）"},
    "suffix_automaton_utilities":{"distinct_substrings":"15","kth_substring":"ana","occurrences":"1 3"},
    "generalized_suffix_automaton":{"states":"22","contains":"true","count_occurrences":"3","occurrences":"(0, 1) (0, 3) (2, 0)","containing_documents":"0 2","distinct_substrings":"19","kth_substring":"a"},
    "longest_common_substring":{"first_left":"1","second_left":"0","length":"5","substring":"anana"},
    "subsequence_automaton":{"match":"1 2 4","distinct_subsequences":"20"},
    "manacher":{"odd":"1 1 1 1 1 2 1","even":"0 0 2 0 2 0 0","palindrome":"true"},
    "eertree":{"distinct_count":"5","palindromes":"a b aba bab ababa","counts":"3 2 2 1 1"},
    "double_ended_eertree":{"text":"baba","distinct_count":"4","total_occurrences":"6","longest_prefix":"3","longest_suffix":"3"},
    "palindrome_partition":{"minimum":"2","intervals":"aba | cdc"},
    "lyndon_factorization":{"factors":"b | an | an | a"},
    "minimum_rotation":{"index":"3","rotation":"abac"},
    "semi_local_lcs":{"string_substring":"2","substring_string":"3","prefix_suffix":"2","suffix_prefix":"0","prefix_substring":"2"}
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
    for(const where of ["End","Home"]){
      await key(where);
      assert.equal(await evaluate("window.innerWidth===390 && document.documentElement.scrollWidth<=391"),true,`${mode.id} ${where}: 390px ${await evaluate(overflow)}`);
    }
    if(mode.examples>1){
      await click('[data-example="1"]');
      for(const where of ["End","Home"]){
        await key(where);
        assert.equal(await evaluate("document.documentElement.scrollWidth<=391"),true,`${mode.id} example 1 ${where}: 390px ${await evaluate(overflow)}`);
      }
    }
    await desktop();
  }
  // メニューは照合・border → ハッシュ → 接尾辞配列・索引 → Trie・オートマトン → 回文 → 語の性質・比較
  assert.deepEqual(modes.map(m=>m.id),["z","prefix","kmp","border_tree","online_z","wildcard_pattern_matching","hash","rolling_hash_2d","dynamic_rolling_hash","suffix","lcp","suffix_tree","burrows_wheeler","fm_index","lempel_ziv","multi_string_compare","substring_period","runs_enumeration","trie","aho_corasick","suffix_automaton","suffix_automaton_utilities","generalized_suffix_automaton","longest_common_substring","subsequence_automaton","manacher","eertree","double_ended_eertree","palindrome_partition","lyndon_factorization","minimum_rotation","semi_local_lcs"]);

  // ---- 図：値の帯・格子・表 --------------------------------------------------------------------------
  const seen=selector=>check(`(()=>{let seen=false;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'Home',bubbles:true}));for(let i=0;i<Viewer.current.steps;i++){if(document.querySelector(${JSON.stringify(selector)}))seen=true;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true}));}return seen;})()`);
  for(const [mode,selectors] of [["z",["#figure .strip"]],["suffix_automaton",["#figure table.data"]],["subsequence_automaton",["#figure .grid2d"]],
    ["rolling_hash_2d",["#figure .grid2d"]],["aho_corasick",["#figure table.data"]],["semi_local_lcs",["#figure .strip"]],["eertree",["#figure table.data"]],["trie",["#figure table.data"]]]){
    await load(mode);
    for(const selector of selectors)await seen(selector);
    await key("End");
    await shot(mode);
  }

  // ---- 入力を変える：項目を直すと図と結果が新しい入力になる（値は作業中に C++ の出力と比べた）-------------------
  for(const [mode,edits,want] of [
    ["z",{"s":"abacaba"},{"values":"7 0 1 0 3 0 1"}],
    ["prefix",{"s":"aabaaab"},{"values":"0 1 0 1 2 2 3"}],
    ["kmp",{"pattern":"ab"},{"values":"0 2 4"}],
    ["border_tree",{"text":"abaababa","prefix":"8","border":"3"},{"parents":"0 0 0 1 1 2 3 2 3","borders":"1 3","periods":"5 7 8","is_border":"true","prefix_occurrences":"9 5 3 3 1 1 1 1 1"}],
    ["online_z",{"append":"bab"},{"query":"6","values":"8 0 6 0 4 0 2 0"}],
    ["wildcard_pattern_matching",{"pattern":"?c?"},{"positions":"2"}],
    ["hash",{"base":"257"},{"hash":"356509213 912738554","other_hash":"210201944 210201086","equal":"false","lcp":"4"}],
    ["rolling_hash_2d",{"other":"bc\nfg"},{"hash":"50382975 437864808","other_hash":"89282172 568512284","equal":"false"}],
    ["dynamic_rolling_hash",{"operations":"insert 0 q\nget 0 2"},{"text":"qabc","answers":"ok | 897584199 897583993"}],
    ["suffix",{"s":"abracadabra"},{"values":"10 7 0 3 5 8 1 4 6 9 2"}],
    ["lcp",{"s":"mississippi"},{"values":"1 1 4 0 0 1 0 2 1 3"}],
    ["suffix_tree",{"pattern":"na"},{"nodes":"7","contains":"true","occurrences":"2 4"}],
    ["burrows_wheeler",{"text":"abracadabra"},{"last":"ard$rcaaaabb","primary":"3","inverse":"abracadabra"}],
    ["fm_index",{"pattern":"an"},{"interval":"[2, 4)","count":"2","locate":"1 3"}],
    ["lempel_ziv",{"text":"abababab"},{"factors":"a b (0, 6)","count":"3"}],
    ["multi_string_compare",{"queries":"0 1 3 1 1 3"},{"answers":"2 0"}],
    ["substring_period",{"left":"3","right":"7"},{"is_period":"true","minimum_repetition_period":"2","repetition_count":"2"}],
    ["runs_enumeration",{"text":"aabaabaa"},{"runs":"[0, 2) 周期 1 | [3, 5) 周期 1 | [6, 8) 周期 1 | [0, 8) 周期 3"}],
    ["trie",{"operations":"+ cat\n+ car\n^ ca"},{"size":"2","answers":"+ cat → 1 / + car → 1 / ^ ca → 2"}],
    ["aho_corasick",{"text":"sheshe"},{"node_count":"6","counts":"2 2","matches":"(1, 3) (0, 3) (1, 6) (0, 6)"}],
    ["suffix_automaton",{"pattern":"c"},{"states":"8","contains":"true","first_occurrence":"2","count_occurrences":"2","distinct_substrings":"12","longest_common_substring":"text[1, 5) = other[0, 4)（長さ 4）"}],
    ["suffix_automaton_utilities",{"k":"5"},{"distinct_substrings":"15","kth_substring":"b","occurrences":"1 3"}],
    ["generalized_suffix_automaton",{"pattern":"an"},{"states":"22","contains":"true","count_occurrences":"4","occurrences":"(0, 1) (0, 3) (1, 1) (2, 0)","containing_documents":"0 1 2","distinct_substrings":"19","kth_substring":"a"}],
    ["longest_common_substring",{"second":"bandana"},{"first_left":"0","second_left":"0","length":"3","substring":"ban"}],
    ["subsequence_automaton",{"pattern":"ab","include_empty":"no"},{"match":"0 1","distinct_subsequences":"19"}],
    ["manacher",{"left":"3","right":"7"},{"odd":"1 1 1 1 1 2 1","even":"0 0 2 0 2 0 0","palindrome":"false"}],
    ["eertree",{"text":"abacaba"},{"distinct_count":"7","palindromes":"a b aba c aca bacab abacaba","counts":"4 2 2 1 1 1 1"}],
    ["double_ended_eertree",{"operations":"push_back a\npush_front a\npush_back b"},{"text":"aab","distinct_count":"3","total_occurrences":"4","longest_prefix":"2","longest_suffix":"1"}],
    ["palindrome_partition",{"text":"aabbaa"},{"minimum":"1","intervals":"aabbaa"}],
    ["lyndon_factorization",{"text":"abaab"},{"factors":"ab | aab"}],
    ["minimum_rotation",{"text":"cabab"},{"index":"1","rotation":"ababc"}],
    ["semi_local_lcs",{"b":"acab"},{"string_substring":"2","substring_string":"2","prefix_suffix":"2","suffix_prefix":"0","prefix_substring":"2"}]
  ]){
    await load(mode);
    for(const [field,value] of Object.entries(edits))await set(`#field-${field}`,value);
    await click("#apply-fields");
    assert.equal(await errorsShown(),"",`${mode} ${JSON.stringify(edits)}`);
    assert.deepEqual((await current()).result,want,`${mode} ${JSON.stringify(edits)}`);
    await walk(`${mode} edited`);
  }

  // ---- 入力の誤り：項目の誤りは図を変えず、C++ が止まる入力はその理由を出す ---------------------------------------
  await load("hash");
  const before=(await current()).result;
  await set("#field-base","100");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('invalid_argument')");
  assert.deepEqual((await current()).result,before);
  for(const [mode,edits,message] of [["hash",{base:"100"},"invalid_argument"],["manacher",{right:"99"},"out_of_range"],["subsequence_automaton",{modulus:"0"},"invalid_argument"],
    ["fm_index",{sample_rate:"0"},"invalid_argument"],["substring_period",{period:"99"},"invalid_argument"],["rolling_hash_2d",{grid:"ab\nc"},"invalid_argument"],
    ["dynamic_rolling_hash",{operations:"erase 9"},"out_of_range"],["border_tree",{prefix:"99"},"out_of_range"],["online_z",{position:"99"},"out_of_range"],
    ["double_ended_eertree",{operations:"pop_back"},"out_of_range"],["multi_string_compare",{queries:"5 0 0 0 0 0"},"out_of_range"],["semi_local_lcs",{right:"99"},"out_of_range"],
    ["suffix_automaton",{text:"aaaaaaaaaaaaa"},"12 バイト"],["kmp",{pattern:"aaaaaaaaaaaaaaaaa"},"16バイト"],["trie",{operations:"+ aaaaaaaaa"},"8バイト"],
    ["dynamic_rolling_hash",{operations:"fly 0"},"操作は"],["wildcard_pattern_matching",{wildcard:"??"},"1 バイト"]]){
    await load(mode);
    for(const [field,value] of Object.entries(edits))await set(`#field-${field}`,value);
    await click("#apply-fields");
    await check(`document.getElementById('fields-error').textContent.includes(${JSON.stringify(message)})`);
  }
  // 誤りを直すと消え、図は新しい入力になる
  await load("hash");
  await set("#field-base","100");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('invalid_argument')");
  await set("#field-base","911382323");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.deepEqual((await current()).result,results.hash);

  // ---- 擬似コード：中心の 5 件は、どの手順でも行を塗り、最後の手順は return の行。KMP の前半は prefix_function の中 ----------
  const nowLines="[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join()";
  for(const [mode,count] of [["z",13],["prefix",9],["kmp",12],["suffix",8],["lcp",12]]){
    await load(mode);
    await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===${count}`);
    await check(`(()=>{for(let i=0;i<Viewer.current.steps;i++){if(!document.querySelector('#code li.now'))return false;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));}return true;})()`);
    await key("End");
    await check(`${nowLines}==='${count}'`);
  }
  await load("kmp");
  await check(`${nowLines}==='2' && document.getElementById('code-calls').textContent==='呼び出し中：kmp_search(s, p) → prefix_function(p)'`);
  await load("manacher");
  await check("document.getElementById('code-section').hidden");

  // ---- 名前で開く -----------------------------------------------------------------------------
  await load("z");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  for(const [word,mode] of [["seaweed","semi_local_lcs"],["duval","lyndon_factorization"],["failure link","aho_corasick"],["endpos","suffix_automaton"],["series link","palindrome_partition"],
    ["deque","double_ended_eertree"],["lz77","lempel_ziv"],["畳み込み","wildcard_pattern_matching"],["kth","suffix_automaton_utilities"],["Kasai","lcp"]]){
    await set("#search-input",word);
    await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
    await check(`[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#${mode}')`);
  }
  await evaluate("document.getElementById('search-dialog').close()");
  // 名前の変わったモード（string_extensions#lz77 → lempel_ziv、final_a#hash_2d → rolling_hash_2d、advanced#aho → aho_corasick など）は新しい名前へ
  assert.ok(redirects.some(([page,mode,renamed])=>page==="advanced" && mode==="aho" && renamed==="aho_corasick"));

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("suffix_automaton");
  await mobile();
  assert.equal(await evaluate("document.documentElement.scrollWidth<=391"),true,await evaluate(overflow));
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`string_algorithm browser: ${modes.length} modes with every example and step, strips/grids/tables, pseudo-code lines of 5 core modes, 32 edited inputs, input errors, search and 390px layout passed`);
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
