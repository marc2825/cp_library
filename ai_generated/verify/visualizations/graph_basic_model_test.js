"use strict";
const assert=require("node:assert/strict"),M=require("../../visualizations/graph_basic/model.js");
let seed=37003,batches=0,snapshots=0;
const random=n=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return (seed>>>8)%n;};
function adjacency(g){const a=Array.from({length:g.n},()=>[]);g.edges.forEach(([u,v,w],id)=>{a[u].push([v,w,id]);if(!g.directed)a[v].push([u,w,id]);});return a;}
function oracle(g,source,unit=false){
  const adj=adjacency(g);let d=Array(g.n).fill(Infinity);d[source]=0;let previous=d.slice();
  for(let k=0;k<g.n;++k){previous=d.slice();const next=d.slice();for(let u=0;u<g.n;++u)for(const[v,w]of adj[u])next[v]=Math.min(next[v],d[u]+(unit?1:w));d=next;}
  const negative=Array(g.n).fill(false),queue=[];
  d.forEach((v,i)=>{if(v<previous[i]){negative[i]=true;queue.push(i);}});
  for(const u of queue)for(const[v]of adj[u])if(!negative[v]){negative[v]=true;queue.push(v);}
  return {dist:previous.map(x=>x===Infinity?null:x),negative};
}
function checkPath(g,s,unit=false){
  if(!s.pathVertices.length){assert.ok(s.dist[s.target]===null||s.negative[s.target]||(s.mode==="dfs"&&s.component[s.source]!==s.component[s.target]));return;}
  assert.equal(s.pathVertices[0],s.source);assert.equal(s.pathVertices.at(-1),s.target);
  assert.equal(s.pathVertices.length,s.pathEdges.length+1);assert.equal(new Set(s.pathVertices).size,s.pathVertices.length);
  let cost=0;s.pathEdges.forEach((id,i)=>{const[u,v,w]=g.edges[id],a=s.pathVertices[i],b=s.pathVertices[i+1];assert.ok(u===a&&v===b||!g.directed&&u===b&&v===a);cost+=unit?1:w;});
  assert.equal(cost,s.dist[s.target]);
}
function dfsOracle(g){
  const adj=adjacency(g),seen=Array(g.n).fill(false),pre=[],post=[],parent=Array(g.n).fill(-1),tin=Array(g.n).fill(-1),tout=Array(g.n).fill(-1);
  function visit(v){seen[v]=true;tin[v]=pre.length;pre.push(v);for(const[u]of adj[v])if(!seen[u]){parent[u]=v;visit(u);}tout[v]=pre.length;post.push(v);}
  if(g.n)visit(g.source);for(let v=0;v<g.n;++v)if(!seen[v])visit(v);return {pre,post,parent,tin,tout};
}
function cycleExists(g,scope=false){
  const adj=adjacency(g),reachable=new Set(),queue=scope?[g.source]:Array.from({length:g.n},(_,i)=>i);
  for(const u of queue){if(reachable.has(u))continue;reachable.add(u);for(const[v]of adj[u])if(!reachable.has(v))queue.push(v);}
  for(let id=0;id<g.edges.length;++id){const[u,v]=g.edges[id];if(!reachable.has(u))continue;if(u===v)return true;
    const seen=new Set([v]),q=[v];for(const x of q)for(const[y,,e]of adj[x])if((g.directed||e!==id)&&!seen.has(y)){seen.add(y);q.push(y);}if(seen.has(u))return true;
  }return false;
}
function msfOracle(g){
  const labels=ids=>{const adj=Array.from({length:g.n},()=>[]);for(const i of ids){const[u,v]=g.edges[i];adj[u].push(v);adj[v].push(u);}const c=Array(g.n).fill(-1);let groups=0;
    for(let v=0;v<g.n;++v)if(c[v]<0){const q=[v];c[v]=groups++;for(const x of q)for(const y of adj[x])if(c[y]<0){c[y]=c[v];q.push(y);}}return {labels:c,groups};};
  const all=labels(g.edges.map((_,i)=>i));let best=Infinity;
  for(let mask=0;mask<2**g.edges.length;++mask){const ids=g.edges.map((_,i)=>i).filter(i=>mask>>i&1);if(ids.length!==g.n-all.groups)continue;const c=labels(ids);if(c.labels.every((x,i)=>x===all.labels[i]))best=Math.min(best,ids.reduce((s,i)=>s+g.edges[i][2],0));}
  return {best,...all,labelsFor:labels};
}
function run(mode,g){const original=JSON.stringify(g),result=M.trace(mode,g);assert.equal(JSON.stringify(g),original);++batches;snapshots+=result.frames.length;assert.ok(result.frames.length);return result;}
for(let trial=0;trial<120;++trial){
  const n=random(8),directed=!!random(2),type=trial%3,edges=[];
  if(n)for(let i=0,m=random(10);i<m;++i)edges.push([random(n),random(n),type===0?random(2):type===1?random(9):random(13)-6]);
  const g={n,directed,edges,source:n?random(n):0,target:n?random(n):0,scope:false};
  const dfs=run("dfs",g).state,expectedDFS=dfsOracle(g);
  assert.deepEqual(dfs.order,expectedDFS.pre);assert.deepEqual(dfs.postorder,expectedDFS.post);assert.deepEqual(dfs.parent,expectedDFS.parent);assert.deepEqual(dfs.tin,expectedDFS.tin);assert.deepEqual(dfs.tout,expectedDFS.tout);if(n)checkPath(g,dfs,true);
  const floyd=run("floyd",g).state;
  for(let source=0;source<n;++source){const want=oracle(g,source);assert.deepEqual(floyd.negativeMatrix[source],want.negative);want.dist.forEach((v,i)=>{if(!want.negative[i])assert.equal(floyd.matrix[source][i],v);});}
  if(n){
    for(const mode of ["bfs","bellman",...(type<2?["dijkstra","path"]:[]),...(type===0?["zero-one"]:[])]){
      const {state,frames}=run(mode,g),want=oracle(g,g.source,mode==="bfs");
      assert.deepEqual(state.negative,want.negative);want.dist.forEach((v,i)=>{if(!want.negative[i])assert.equal(state.dist[i],v);});checkPath(g,state,mode==="bfs");
      for(const s of frames){for(let v=0;v<n;++v)if(s.parentEdge[v]>=0){const[u,w]=g.edges[s.parentEdge[v]];assert.ok(u===s.parent[v]&&w===v||!g.directed&&u===v&&w===s.parent[v]);}}
    }
    checkPath(g,floyd);
  }
  for(const scope of [false,...(n?[true]:[])]){
    const s=run("cycle",{...g,scope}).state;assert.equal(s.cycle!==null,cycleExists(g,scope));
    if(s.cycle){const{vertices,edges:ids}=s.cycle;assert.ok(ids.length>0);assert.equal(ids.length,vertices.length);assert.equal(new Set(ids).size,ids.length);
      ids.forEach((id,i)=>{const[u,v]=g.edges[id],a=vertices[i],b=vertices[(i+1)%vertices.length];assert.ok(u===a&&v===b||!g.directed&&u===b&&v===a);});}
  }
  if(directed){const s=run("topological",g).state;assert.equal(s.acyclic,!cycleExists(g));if(s.acyclic){const pos=new Map(s.order.map((v,i)=>[v,i]));assert.equal(pos.size,n);for(const[u,v]of edges)assert.ok(pos.get(u)<pos.get(v));}}
  else{
    const want=msfOracle(g);
    for(const mode of ["kruskal","prim"]){const s=run(mode,g).state;assert.equal(s.cost,want.best);assert.equal(s.componentCount,want.groups);assert.equal(s.selected.length,n-want.groups);assert.deepEqual(want.labelsFor(s.selected).labels,want.labels);assert.equal(s.selected.reduce((a,i)=>a+edges[i][2],0),s.cost);}
  }
}
const bad={n:5,directed:true,edges:[[0,1,1],[1,1,-1],[1,2,0],[3,3,-1]],source:0,target:2};
assert.deepEqual(run("bellman",bad).state.negative,[false,true,true,false,false]);
assert.deepEqual(run("floyd",bad).state.negativeMatrix[3],[false,false,false,true,false]);
const multi={n:2,directed:false,edges:[[0,1,7],[0,1,1]],source:0,target:1,scope:false};
assert.equal(run("cycle",multi).state.cycle.edges.length,2);assert.deepEqual(run("path",multi).state.pathEdges,[1]);
// 擬似コードの行：初期状態のほかはどの手順も行を指し、for の見出しを除く行はどれも一度は塗られる。手順の題と行の対応は C++ の処理の順に合う
const lineOf={
  bfs:[[/^始点 \d+ を追加/,[1]],[/^頂点 \d+ を取り出す/,[3]],[/訪問済み/,[5]],[/緩和する/,[6,7,8]],[/^探索が完了/,[2]],[/経路|parent\[|反転/,[9]]],
  "zero-one":[[/^始点 \d+ を追加/,[1]],[/^古い候補/,[4]],[/^頂点 \d+ を取り出す/,[3]],[/緩和する/,null],[/更新しない/,[6,7]],[/^探索が完了/,[2]],[/経路|parent\[|反転/,[12]]],
  dijkstra:[[/^始点 \d+ を追加/,[1]],[/^古い候補/,[4]],[/^頂点 \d+ を取り出す/,[3]],[/緩和する/,[8,9,10]],[/更新しない/,[6,7]],[/^探索が完了/,[2]],[/経路|parent\[|反転/,[11]]],
  dfs:[[/^根 \d+ から開始/,[3,4]],[/から戻る$/,[7,8]],[/^未訪問の \d+ へ進む/,[9,11,12]],[/は訪問済み$/,[9,10]],[/^全成分の DFS が完了/,[13]],[/経路|parent\[|反転/,[14]]],
  cycle:[[/^根 \d+ から開始/,[3]],[/から戻る$/,[6,7,8]],[/^親辺/,[9,10,11]],[/^未訪問の \d+ へ進む/,[9,12,13,14]],[/は訪問済み$/,[9]],[/^探索中の祖先へ戻る辺を発見/,[9,15,16]],[/^閉路はありません/,[17]]],
  topological:[[/^入次数 0 の頂点を集める/,[1,2]],[/を順序へ追加$/,[4]],[/^入次数\[\d+\] → /,f=>f.title.endsWith("→ 0")?[6,7,8]:[6]],[/^トポロジカル順序が完成/,[10]],[/nullopt/,[9]]],
  // 早期終了したときは、そこで return する（9 行目）。負閉路を調べ終えたら 15 行目の return
  bellman:[[/^緩和 \d+ 周目/,[2,3]],[/: 緩和する/,[5,6,7,8]],[/: 更新しない/,[5]],[/^更新がないため早期終了/,[9]],[/^さらに改善する辺/,[11,12,13]],[/^影響を \d+ へ伝播/,[14]],
    [/^負閉路の影響範囲を確定/,(f,frames)=>frames.some(x=>x.title.startsWith("更新がない"))?[9]:[15]],[/経路|parent\[|反転/,[16]]],
  floyd:[[/^対角を 0/,[1,2,3]],[/^中継頂点 k=/,[4,5]],[/= −∞$/,[7,8,9]],[/を -?\d+ へ更新$/,[10,12,13]],[/^全点対の距離/,[14]],[/経路|parent\[|反転/,[15]]],
  kruskal:[[/^辺を重み順にソート/,[1,2]],[/を採用$/,[4,6,7]],[/を除外$/,[4,5]],[/^最小全域森が完成/,[8]]],
  prim:[[/^成分の根 \d+ を追加/,[3,4]],[/^古い辺候補/,[6,7]],[/^辺 #\d+ で頂点 \d+ を追加/,[8,9,10,11]],[/^最小全域森が完成/,[12]]],
};
// for・while の見出しや、成り立たないと何もしない if は塗らない。Floyd–Warshall は更新しない組を手順にしないので、11 行目（continue）も塗らない
const unusedLines={bfs:[4],"zero-one":[5],dijkstra:[5],dfs:[1,2,5,6],cycle:[1,2,4,5],topological:[3,5],bellman:[1,4,10],floyd:[6,11],kruskal:[3],prim:[1,2,5]};
for(const mode of Object.keys(lineOf)){
  const code=M.code[mode],hit=new Set();
  assert.ok(code.length>=8&&code.length<=17,`${mode}: ${code.length} lines`);
  for(let trial=0;trial<200;++trial){
    const n=1+random(7),edges=[];
    const weight=()=>mode==="zero-one"?random(2):mode==="dijkstra"?random(9):random(13)-4;
    for(let i=0,m=random(11);i<m;++i)edges.push([random(n),random(n),weight()]);
    const directed=mode==="topological"?true:mode==="kruskal"||mode==="prim"?false:!!random(2);
    const g={n,directed,edges,source:random(n),target:random(n),scope:mode==="cycle"&&!random(3)};
    const {frames}=run(mode,g);
    assert.equal(frames[0].line,null,`${mode}: the initial frame has no line`);
    for(const f of frames.slice(1)){
      const lines=[].concat(f.line);
      for(const line of lines){assert.ok(Number.isInteger(line)&&line>=1&&line<=code.length,`${mode}: line ${f.line} for "${f.title}"`);hit.add(line);}
      const rule=lineOf[mode].find(([re])=>re.test(f.title));
      assert.ok(rule,`${mode}: no rule for "${f.title}"`);
      // 0-1 BFS の緩和は、重み 0 なら push_front（10 行目）、重み 1 なら push_back（11 行目）
      const want=typeof rule[1]==="function"?rule[1](f,frames):rule[1]||[8,9,g.edges[Number(f.title.match(/#(\d+)/)[1])][2]===0?10:11];
      assert.deepEqual(lines,want,`${mode}: "${f.title}"`);
    }
  }
  const missing=code.map((_,i)=>i+1).filter(line=>!hit.has(line)&&!unusedLines[mode].includes(line));
  assert.deepEqual(missing,[],`${mode}: lines never highlighted`);
}
console.log(`graph model: ${batches} batches / ${snapshots} snapshots, bounded-walk/BFS/DFS/subset oracles, cycles, negative influence, restored paths and parallel edges, pseudo-code lines of all 10 core modes passed`);
