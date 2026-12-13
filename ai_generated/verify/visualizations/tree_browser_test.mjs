// 追加パッケージ不要。Chromium と Node.js 22 以降で、木の図解（新しい共通 UI）を確かめる。
// 共通の枠そのもの（操作の編集・URL・キー・再生など）は range_query_browser_test.mjs が詳しく確かめる。
// node verify/visualizations/tree_browser_test.mjs --browser /path/to/chromium [--screenshot out.png]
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
const renamed=(page,mode)=>moved.RENAMED[page]?.[mode]||mode;
// 旧 tree_extensions の C++ で確かめた期待値（C++ のブリッジが書く visualization_expected.json）。新しいページの最初の例は C++ の使用例と同じ入力。
const expected=JSON.parse(fs.readFileSync(path.join(root,"verify/tree_extensions/visualization_expected.json"),"utf8"));
// 画面の結果を C++ の使用例が出力する値に直す。2 つ目の値が別の入力のときは、その入力に切り替えて読む
const list=text=>JSON.parse(String(text).replaceAll(" ",""));
const field=(text,name)=>Number(String(text).match(new RegExp(`${name}(-?\\d+)`))[1]);
const asCpp={
  // tree_center(g).vertices[0]、weighted_tree_center(g) の vertices[0]・vertex_radius・edge_id・offset_twice・radius_twice
  tree_center:async(state,{click,current})=>{
    const first=list(state.result.vertices)[0];
    await click("[data-example=\"1\"]");
    const w=(await current()).result;
    return [first,list(w.vertices)[0],w.vertex_radius,w.edge_id,w.offset_twice,w.radius_twice];
  },
  // prufer_encode(prufer_decode(5, {3, 3, 1}))、prufer_decode(1, {}).size()、prufer_decode(2, {}).edge_count()
  prufer_code:async(state,{set,click,current,evaluate})=>{
    await click("[data-example=\"1\"]");
    const code=list((await current()).result.code);
    await set("#field-kind","decode");await set("#field-n",1);await set("#field-edges","");await set("#field-code","");await click("#apply-fields");
    const size=await evaluate("document.querySelectorAll('#figure .graph .node').length");
    await set("#field-n",2);await click("#apply-fields");
    return [...code,size,(await current()).result.edges.split(" ").length];
  },
  // pos の区間 [l, r) に入る頂点 v の v + 1 を足す（Fenwick に hld.pos[v] へ v + 1 を入れた和）
  rerooted_subtree:async state=>{
    const pos=list(state.result.pos);
    const intervals=[...state.answers[0].matchAll(/\[(\d+), (\d+)\)/g)].map(m=>[Number(m[1]),Number(m[2])]);
    return [pos.reduce((sum,p,v)=>sum+(intervals.some(([l,r])=>l<=p&&p<r)?v+1:0),0)];
  },
  dynamic_top_tree:async state=>[field(state.answers[3],"上"),field(state.answers[6],"上"),field(state.answers[7],"m")],
  lazy_top_tree:async state=>[field(state.answers[5],"spine "),field(state.answers[8],"spine ")+field(state.answers[8],"off ")],
  dynamic_subtree_aggregate:async state=>[state.answers[4],state.answers[7],state.answers[8]],
  fully_dynamic_tree_dp:async state=>[state.answers[3],state.answers[6],state.answers[8]],
};
const pageUrl=pathToFileURL(path.join(root,"visualizations/tree/index.html")).href;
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
  await load("rooted");
  const modes=await evaluate("Viewer.modes");
  // 旧 tree の 7 件と、旧ページから移した 18 件（advanced の lct と b_7_11 の link_cut_tree は同じ 1 件にまとめた）
  const redirects=Object.entries(moved.MOVED.tree).flatMap(([page,list])=>list.map(mode=>[page,mode,renamed(page,mode)]));
  const movedIds=new Set(redirects.map(([,,mode])=>mode));
  assert.equal(redirects.length,19);
  assert.equal(movedIds.size,18);
  // ほかに、あとから足した HL 分解・重心分解の 2 件
  assert.equal(modes.length,7+movedIds.size+2);
  const ids=new Set(modes.map(mode=>mode.id));
  for(const [page,mode,id] of redirects) assert.ok(ids.has(id),`moved mode missing: ${page}#${mode}`);
  for(const mode of ["rooted","euler","lca","lifting","dp","rerooting","diameter"]) assert.ok(ids.has(mode),`old tree mode missing: ${mode}`);
  // 最初の例（docs/tree/*.md の C++ の使用例と同じ入力）の答えと結果。計算は tree_model_test.js・
  // tree_variants_model_test.js が C++ の出力・素朴な実装と比べる。ここは画面へのつなぎを確かめる
  const answers={
    heavy_light_decomposition:{0:"[0, 4)",1:"[1, 5)",2:"[4, 5)（逆順） [1, 4)",3:1},
    rerooted_subtree:{0:"[0, 2) [3, 5)"},
    contour_query:{2:12},
    static_top_tree:{1:9},
    dynamic_rerooting:{0:7,2:8},
    dynamic_tree_diameter:{1:"10 (0, 2)"},
    link_cut_tree:{0:"true",1:"true",2:"\"cba\"",3:"true",4:"false"},
    euler_tour_tree:{0:"true",1:"true",2:6,3:"true",4:5},
    dynamic_top_tree:{0:"true",1:"true",2:"true",3:"len3 m10 上16 下10",4:"true",5:"true",6:"len4 m10 上20 下10",7:"len1 m7 上4 下4"},
    lazy_top_tree:{0:"true",1:"true",2:"true",3:"true",4:"true",5:"spine 13 off 5",6:"true",7:"true",8:"spine 8 off 10"},
    dynamic_subtree_aggregate:{0:"true",1:"true",2:"true",3:"true",4:39,5:"true",6:"true",7:26,8:40},
    fully_dynamic_tree_dp:{0:"true",1:"true",2:"true",3:"9",4:"true",5:"true",6:"8",8:"6"},
  };
  const results={
    rooted:{"parent":"[-1, 0, 1, 1]","depth":"[0, 1, 2, 2]","subtree_size":"[4, 3, 1, 1]","tin":"[0, 1, 2, 3]","tout":"[4, 4, 3, 4]","preorder":"[0, 1, 2, 3]","postorder":"[2, 3, 1, 0]","distance_from_root":"[0, 1, 2, 2]","roots":"[0]"},
    euler:{"walk":"[0, 1, 2, 1, 3, 1, 0]","edge_walk":"[0, 1, 1, 2, 2, 0]","first":"[0, 1, 2, 4]","last":"[6, 5, 2, 4]","edge_in":"[0, 1, 3]","edge_out":"[5, 2, 4]"},
    lca:{"lca":1,"distance":8,"edge_distance":2,"vertex_path":"[2, 1, 3]","jump":1},
    lifting:{"jump":1,"levels":60},
    virtual_tree:{"vertices":"[1, 2, 4]","parent":"[-1, 0, 0]","roots":"[0]","edge_length":"[0, 1, 2]","marked":"[0, 1, 1]"},
    dp:{"dp":"{5, 4} {4, 1} {1, 1} {1, 1}","dp[0] の白 + 黒":9,"森全体（成分ごとの積）":9},
    rerooting:{"sum":"[5, 3, 5, 5]","count":"[4, 4, 4, 4]"},
    dsu_on_tree:{"answer":"[4, 2, 1, 1]","adds":5,"removes":5},
    heavy_light_decomposition:{"pos":"[0, 1, 4, 2, 3]","head":"[0, 0, 2, 0, 0]","heavy":"[1, 3, -1, 4, -1]"},
    rerooted_subtree:{"pos":"[0, 1, 4, 2, 3]","head":"[0, 0, 2, 0, 4]"},
    centroid_decomposition:{"parent":"[1, 3, 1, -1, 5, 3, 5]","level":"[2, 1, 2, 0, 2, 1, 2]","component_size":"[1, 3, 1, 7, 1, 3, 1]","roots":"[3]"},
    contour_query:{"records":5},
    tree_distance_distribution:{"answer":"[0, 2, 1]"},
    diameter:{"length":8,"endpoints":"(3, 2)","vertices":"[3, 1, 2]","edges":"[2, 1]"},
    tree_center:{"radius":1,"vertices":"[1]"},
    tree_hash:{"hash":"3:(637281608, 419749840) 1:(1, 1) 1:(1, 1)","height":"[1, 0, 0]","roots":"[0]"},
    tree_isomorphism:{"isomorphic":"true","mapping":"[1, 0, 2]"},
    prufer_code:{"edges":"0-3 2-3 3-1 1-4"},
    static_top_tree:{"nodes":5,"roots":"[4]"},
    dynamic_rerooting:{"nodes":5},
    dynamic_tree_diameter:{"nodes":5},
    link_cut_tree:{"n":3},
    euler_tour_tree:{"n":3,"allocated_nodes":7},
    dynamic_top_tree:{"n":4},
    lazy_top_tree:{"n":4},
    dynamic_subtree_aggregate:{"n":4},
    fully_dynamic_tree_dp:{"n":4},
  };
  assert.deepEqual(Object.keys(results).sort(),[...ids].sort());
  assert.deepEqual(Object.keys(expected).sort(),Object.keys(asCpp).sort());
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
    if(mode.id in expected){const got=await asCpp[mode.id](state,{set,click,current,evaluate});assert.equal(await errorsShown(),"");assert.deepEqual(got.map(String),expected[mode.id],`${mode.id} C++ expected`);await load(mode.id);}
    for(let i=1;i<mode.examples;++i){
      await click(`[data-example="${i}"]`);
      assert.equal(await errorsShown(),"",`${mode.id}: example ${i}`);
      await check(`Viewer.current.steps>0 && document.querySelector('[data-example="${i}"]').getAttribute('aria-pressed')==='true'`);
      await walk(`${mode.id} example ${i}`);
    }
    await mobile();
    // 最後の手順と最初の手順（C++ の構築の式など長い題）で、横にはみ出さない
    for(const where of ["End","Home"]){
      await key(where);
      assert.equal(await evaluate("window.innerWidth===390 && document.documentElement.scrollWidth<=391"),true,`${mode.id} ${where}: 390px ${await evaluate(overflow)}`);
    }
    await desktop();
  }
  // メニューは 根付き木の基本 → 木 DP → 分解と距離のクエリ → 木の形・同型 → Static Top Tree → 動的な木
  assert.deepEqual(modes.map(m=>m.id),["rooted","euler","lca","lifting","virtual_tree",
    "dp","rerooting","dsu_on_tree",
    "heavy_light_decomposition","rerooted_subtree","centroid_decomposition","contour_query","tree_distance_distribution",
    "diameter","tree_center","tree_hash","tree_isomorphism","prufer_code",
    "static_top_tree",
    "dynamic_rerooting","dynamic_tree_diameter","link_cut_tree","euler_tour_tree","dynamic_top_tree","lazy_top_tree","dynamic_subtree_aggregate","fully_dynamic_tree_dp"]);

  // ---- 図：根が上の木・往復列・ダブリングの表・点線の辺・取り除いた葉 ----------------------------------------------
  const nodeY=`[...document.querySelector('#figure .graph').querySelectorAll('.node')].map(n=>({root:n.classList.contains('root'),y:Number(n.querySelector('rect').getAttribute('y'))}))`;
  await load("rooted");
  await click("[data-example=\"1\"]");
  await key("End");
  const ys=await evaluate(nodeY);
  assert.ok(ys.some(n=>n.root),"root class");
  assert.ok(ys.filter(n=>n.root).every(n=>ys.every(m=>n.y<=m.y)),`root is drawn on top ${JSON.stringify(ys)}`);
  await check("[...document.querySelectorAll('#figure .graph path.edge')].every(p=>!p.getAttribute('marker-end'))");
  await shot("rooted");
  await load("euler");
  await key("End");
  await check("!!document.querySelector('#figure .strip')");
  await shot("euler");
  await load("lifting");
  await key("End");
  await check("!!document.querySelector('#figure .grid2d')");
  await shot("lifting");
  await load("rerooting");
  await key("End");
  await shot("rerooting");
  // どこかの手順でその要素が図に出る
  const seen=selector=>check(`(()=>{let seen=false;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'Home',bubbles:true}));for(let i=0;i<Viewer.current.steps;i++){if(document.querySelector(${JSON.stringify(selector)}))seen=true;document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true}));}return seen;})()`);
  // Link-Cut Tree：補助木の根から親への点線（path-parent）
  await load("link_cut_tree");
  await seen("#figure path.edge.dashed");
  await key("End");
  await shot("link-cut");
  // Prüfer の符号化：取り除いた葉は点線の枠
  await load("prufer_code");
  await click("[data-example=\"1\"]");
  await seen("#figure .graph .node.red");
  await key("End");
  await shot("prufer");
  await load("static_top_tree");
  await key("End");
  await shot("static-top-tree");
  await load("lazy_top_tree");
  await key("End");
  await shot("lazy-top-tree");

  // ---- 入力の誤り：項目の誤りは図を変えず、C++ が止まる入力はその理由を出す ---------------------------------------
  await load("rooted");
  await set("#field-edges","0 1\n1 2\n2 0");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('invalid_argument')");
  await load("diameter");
  await set("#field-n",2);await set("#field-edges","0 1 -1");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('assert')");
  await load("tree_center");
  await set("#field-kind","weighted");await set("#field-n",2);await set("#field-edges","0 1 -1");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('invalid_argument')");
  await load("lca");
  await set("#field-k","9223372036854775808");await click("#apply-fields");
  await check("document.getElementById('fields-error').textContent.includes('long long')");
  // 誤りを直すと消え、図は新しい入力になる
  await set("#field-k","0");await click("#apply-fields");
  assert.equal(await errorsShown(),"");
  assert.equal((await current()).result.jump,2);

  // ---- 擬似コード：LCA とダブリングは、どの手順でも計算モデルの行と同じ行を塗る。根付き木には欄を出さない ----------------------
  for(const [mode,count] of [["lca",17],["lifting",9]]){
    await load(mode);
    await key("Home");
    await check(`!document.getElementById('code-section').hidden && document.querySelectorAll('#code li').length===${count}`);
    await check(`(()=>{const input=Viewer.current.input,frames=TreeModel.run({...input,mode:'${mode}',k:String(input.k??'0')}).frames;if(frames.length!==Viewer.current.steps)return false;
      for(let i=0;i<frames.length;i++){if(i)document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));
        const now=[...document.querySelectorAll('#code li.now')].map(li=>li.dataset.line).join(),calls=document.getElementById('code-calls');
        if(now!==[].concat(frames[i].line).join()||calls.textContent!==(frames[i].calls?'呼び出し中：'+frames[i].calls:''))return false;}
      return true;})()`);
  }
  await load("rooted");
  await check("document.getElementById('code-section').hidden");

  // ---- 名前で開く -----------------------------------------------------------------------------
  await load("rooted");
  await key("k",{ctrl:true});
  await check(`document.getElementById('search-dialog').open && Number(document.getElementById('search-results').dataset.count)===${modes.length}`);
  await set("#search-input","Prüfer");
  await evaluate("document.getElementById('search-input').dispatchEvent(new Event('input'))");
  await check("[...document.querySelectorAll('#search-results a')].some(a=>a.getAttribute('href')==='#prufer_code')");
  await evaluate("document.getElementById('search-dialog').close()");

  // ---- 390px：縦に並び、図は横に流せる -----------------------------------------------------------------
  await load("lazy_top_tree");
  await mobile();
  assert.equal(await evaluate("document.documentElement.scrollWidth<=391"),true,await evaluate(overflow));
  await check("document.querySelector('main').getBoundingClientRect().top < document.querySelector('.input-panel').getBoundingClientRect().top");
  await shot("mobile");
  await desktop();

  assert.deepEqual(errors,[]);
  console.log(`tree browser: ${modes.length} modes with every example and step, ${Object.keys(expected).length} C++ expected results, rooted drawing/tours/tables/dashed edges/removed leaves, LCA/lifting pseudo-code lines, input errors, search and 390px layout passed`);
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
