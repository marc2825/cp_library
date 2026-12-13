(function(root,factory){const api=factory();if(typeof module==="object"&&module.exports)module.exports=api;else root.GraphBasicModel=api;})(globalThis,function(){
  "use strict";
  const clone=x=>JSON.parse(JSON.stringify(x));
  // 擬似コード（graph_basic/bfs.hpp・zero_one_bfs.hpp・dijkstra.hpp に沿う）。frame.line はこの行番号（1 始まり）
  const CODE={
    bfs:["dist[s] ← 0; queue.push(s)","while queue が空でない:","  v ← queue.pop()","  for e = (v → to) in g[v]:","    if dist[to] ≠ ∞: continue","    dist[to] ← dist[v] + 1","    parent[to] ← v","    queue.push(to)","t から parent をたどって復元"],
    "zero-one":["dist[s] ← 0; dq に (0, s)","while dq が空でない:","  (d, v) ← dq.pop_front()","  if d ≠ dist[v]: continue","  for e = (v → to, w) in g[v]:","    nd ← d + w","    if nd ≥ dist[to]: continue","    dist[to] ← nd","    parent[to] ← v","    w = 0 なら dq.push_front、","    w = 1 なら dq.push_back","t から parent をたどって復元"],
    dijkstra:["dist[s] ← 0; pq.push((0, s))","while pq が空でない:","  (d, v) ← pq の最小を取り出す","  if d ≠ dist[v]: continue","  for e = (v → to, w) in g[v]:","    nd ← d + w","    if nd ≥ dist[to]: continue","    dist[to] ← nd","    parent[to] ← v","    pq.push((nd, to))","t から parent をたどって復元"],
    // dfs.hpp の dfs_forest・cycle.hpp の find_cycle・topological_sort.hpp・bellman_ford.hpp・floyd_warshall.hpp・kruskal.hpp・prim.hpp に沿う
    dfs:["for r ← 始点, 0, 1, …, n−1:","  if r が訪問済み: continue","  r を根にする; pre += r","  stack ← [(r, 0)]","  while stack が空でない:","    (v, i) ← stack の top","    if i = |g[v]|:","      post += v; pop; continue","    to ← g[v][i].to; i += 1","    if to が訪問済み: continue","    parent[to] ← v; pre += to","    stack.push((to, 0))","return pre, post, parent, …","t から parent をたどって復元"],
    cycle:["for s ← (start か 0 .. n−1):","  if state[s] ≠ 0: continue","  state[s] ← 1; stack に積む","  while stack が空でない:","    (v, i) ← stack の top","    if i = |g[v]|:","      state[v] ← 2; pop","      continue","    e ← g[v][i]; i += 1","    if 無向 and e が親の辺:","      continue","    if state[e.to] = 0:","      parent[e.to] ← v","      state[e.to] ← 1; push","    else if state[e.to] = 1:","      閉路を復元して返す","return nullopt"],
    topological:["for 辺 (u → v): indeg[v] += 1","indeg 0 の頂点を queue へ","while queue が空でない:","  v ← queue.pop(); order += v","  for e = (v → to) in g[v]:","    indeg[to] ← indeg[to] − 1","    if indeg[to] = 0:","      queue.push(to)","if |order| < n: return nullopt","return order"],
    bellman:["dist[s] ← 0","for round ← 1 .. n−1:","  changed ← false","  for 辺 (u → v, w):","    if dist[u] + w < dist[v]:","      dist[v] ← dist[u] + w","      parent[v] ← u","      changed ← true","  if not changed: return","for 辺 (u → v, w):","  if dist[u] + w < dist[v]","     かつ neg[v] = false:","    neg[v] ← true; queue へ","queue から辿れる頂点も neg に","return","t から parent をたどって復元"],
    floyd:["d ← ∞; d[i][i] ← 0","for 辺 (i → j, w):","  d[i][j] ← min(d[i][j], w)","for k ← 0 .. n−1:","  cyc ← d[k][k] < 0","  for i, j で i→k→j が届く:","    if cyc or d[i][k] = −∞","       or d[k][j] = −∞:","      d[i][j] ← −∞; continue","    nd ← d[i][k] + d[k][j]","    if nd ≥ d[i][j]: continue","    d[i][j] ← nd","    par[i][j] ← par[k][j]","return d, par","s の行で t から復元"],
    kruskal:["辺を (重み, 番号) の順にソート","dsu ← Union-Find(n); count ← n","for 辺 (u, v, w) in その順:","  if not dsu.merge(u, v):","    continue","  cost ← cost + w","  edges に追加; count −= 1","return cost, edges, count"],
    prim:["for r ← 0 .. n−1:","  if used[r]: continue","  count += 1; used[r] ← true","  r から外への辺を pq へ","  while pq が空でない:","    (w, e) ← pq から最小を取る","    if 両端とも used: continue","    cost += w; edges += e","    x ← e の used でない端","    used[x] ← true","    x から外への辺を pq へ","return cost, edges, count"],
  };
  // 手順の種類 → 行（BFS は古い候補・更新しないが起きない。0-1 BFS の relax1 は重み 1 の辺を末尾へ積むとき）
  const LINE={
    bfs:{start:1,stale:null,pop:3,seen:5,relax:[6,7,8],keep:null,done:2,restore:9},
    "zero-one":{start:1,stale:4,pop:3,seen:null,relax:[8,9,10],relax1:[8,9,11],keep:[6,7],done:2,restore:12},
    dijkstra:{start:1,stale:4,pop:3,seen:null,relax:[8,9,10],keep:[6,7],done:2,restore:11},
    dfs:{restore:14},bellman:{restore:16},floyd:{restore:15},
  };
  function trace(mode,input){
    const s={...clone(input),mode,dist:Array(input.n).fill(null),parent:Array(input.n).fill(-1),parentEdge:Array(input.n).fill(-1),negative:Array(input.n).fill(false),color:Array(input.n).fill(0),order:[],postorder:[],work:[],selected:[],pathVertices:[],pathEdges:[],activeVertex:-1,activeEdge:-1,phase:"search",cost:0,componentCount:0};
    const frames=[],adj=Array.from({length:s.n},()=>[]);
    s.edges.forEach(([u,v,w],id)=>{adj[u].push({from:u,to:v,w,id});if(!s.directed)adj[v].push({from:v,to:u,w,id});});
    const at=kind=>(LINE[mode]&&LINE[mode][kind])||null;
    const frame=(title,detail,extra={},line=null)=>{Object.assign(s,extra,{title,detail,line});if(mode!=="path"||s.phase==="restore")frames.push(clone(s));};
    const relax=(u,e,weight=e.w)=>{
      if(s.dist[u]===null)return false;
      const next=s.dist[u]+weight;
      if(s.dist[e.to]!==null&&s.dist[e.to]<=next)return false;
      s.dist[e.to]=next;s.parent[e.to]=u;s.parentEdge[e.to]=e.id;return true;
    };
    const restore=()=>{
      s.phase="restore";s.work=[];s.activeEdge=-1;s.activeVertex=s.target;
      frame("親配列から経路を復元する",`頂点 ${s.target} から始点 ${s.source} へ、parent と parent_edge を逆に辿ります。`,{},at("restore"));
      if(s.dist[s.target]===null||s.negative[s.target]||(mode==="dfs"&&s.component[s.target]!==s.component[s.source])){
        frame("復元できる経路はありません",s.negative[s.target]?"負閉路の影響で最短距離が定まらないため、空の経路を返します。":"指定した始点から到達できないため、空の経路を返します。",{},at("restore"));return;
      }
      let v=s.target;s.pathVertices=[v];
      while(v!==s.source){
        const id=s.parentEdge[v],u=s.parent[v];if(u<0||s.pathVertices.length>s.n)throw new Error("invalid predecessor chain");
        s.pathEdges.push(id);s.pathVertices.push(u);s.work=s.pathVertices.map(String);
        frame(`parent[${v}] = ${u} / 辺 #${id}`,"頂点列と辺番号列を後ろから集めます。多重辺でも parent_edge により使った辺が区別できます。",{activeVertex:u,activeEdge:id},at("restore"));v=u;
      }
      s.pathVertices.reverse();s.pathEdges.reverse();s.work=s.pathVertices.map(String);
      frame("始点 → 終点の順に反転",s.pathEdges.length?`頂点列 ${s.pathVertices.join(" → ")}、辺番号 ${s.pathEdges.join(", ")}。`:`始点自身への経路は {${s.source}}、辺列は空です。`,{activeEdge:-1,activeVertex:-1},at("restore"));
    };
    frame("初期状態","距離が未確定の頂点は ∞。辺番号は入力した順の 0 始まりです。");
    if(["bfs","zero-one","dijkstra","path"].includes(mode)){
      s.dist[s.source]=0;s.color[s.source]=1;let queue=[[0,s.source]];
      const work=()=>{s.work=queue.map(([d,v])=>mode==="bfs"?String(v):`(${d},${v})`);};work();
      frame(`始点 ${s.source} を追加`,mode==="bfs"?"FIFO キューで、辺数の少ない順に訪問します。":"(仮距離, 頂点) を保持します。同じ頂点の古い候補も残る場合があります。",{},at("start"));
      while(queue.length){
        if(mode==="dijkstra"||mode==="path")queue.sort((a,b)=>a[0]-b[0]||a[1]-b[1]);
        const [d,v]=queue.shift();work();
        if(d!==s.dist[v]){frame(`古い候補 (${d},${v}) を破棄`,"現在の dist と一致しない候補では、辺を再走査しません。",{activeVertex:v,activeEdge:-1},at("stale"));continue;}
        s.color[v]=2;s.order.push(v);
        frame(`頂点 ${v} を取り出す`,mode==="bfs"?`辺数 ${d} の頂点から隣接先を見ます。`:`仮距離 ${d} の候補を処理します。`,{activeVertex:v,activeEdge:-1},at("pop"));
        for(const e of adj[v]){
          if(mode==="bfs"&&s.dist[e.to]!==null){frame(`辺 #${e.id}: 訪問済み`,"BFS は初回発見時に最短の辺数が確定するため再登録しません。",{activeEdge:e.id},at("seen"));continue;}
          const old=s.dist[e.to],changed=relax(v,e,mode==="bfs"?1:e.w);
          if(changed){const entry=[s.dist[e.to],e.to];if(mode==="zero-one"&&e.w===0)queue.unshift(entry);else queue.push(entry);s.color[e.to]=Math.max(1,s.color[e.to]);}
          if(mode==="dijkstra"||mode==="path")queue.sort((a,b)=>a[0]-b[0]||a[1]-b[1]);work();
          frame(`辺 #${e.id}: ${changed?"緩和する":"更新しない"}`,changed?`dist[${e.to}]: ${old===null?"∞":old} → ${s.dist[e.to]}。${mode==="zero-one"?(e.w===0?"重み 0 なので deque の先頭へ。":"重み 1 なので末尾へ。"):"親の頂点と辺番号も保存します。"}`:"現在の距離以下にならないので親も変えません。",{activeEdge:e.id},at(!changed?"keep":mode==="zero-one"&&e.w!==0?"relax1":"relax"));
        }
      }
      frame("探索が完了","BFS の距離は辺の本数、0-1 BFS / Dijkstra の距離は辺の重みの和です。",{activeEdge:-1,activeVertex:-1},at("done"));restore();
    }else if(mode==="dfs"||mode==="cycle"){
      s.component=Array(s.n).fill(-1);s.tin=Array(s.n).fill(-1);s.tout=Array(s.n).fill(-1);s.cycle=null;s.roots=[];
      const roots=mode==="cycle"&&s.scope? [s.source] : mode==="dfs"&&s.n ? [s.source,...Array.from({length:s.n},(_,i)=>i).filter(i=>i!==s.source)] : Array.from({length:s.n},(_,i)=>i);
      let found=false;
      for(const root of roots){
        if(s.color[root])continue;
        const component=s.roots.length;s.roots.push(root);s.dist[root]=0;s.color[root]=1;s.component[root]=component;s.tin[root]=s.order.length;s.order.push(root);
        const stack=[[root,0]];s.work=stack.map(([v])=>String(v));
        frame(`根 ${root} から開始`,"スタックには頂点と次に見る辺の位置を保持します。再帰呼出しを使わず、深いグラフも処理できます。",{activeVertex:root,activeEdge:-1},mode==="dfs"?[3,4]:3);
        while(stack.length){
          const top=stack[stack.length-1],v=top[0];
          if(top[1]===adj[v].length){s.color[v]=2;s.postorder.push(v);s.tout[v]=s.order.length;stack.pop();s.work=stack.map(([u])=>String(u));frame(`頂点 ${v} から戻る`,"帰りがけ順へ追加し、灰色（探索中）から緑（終了）へ変えます。",{activeVertex:v,activeEdge:-1},mode==="dfs"?[7,8]:[6,7,8]);continue;}
          const e=adj[v][top[1]++];s.activeEdge=e.id;
          if(mode==="cycle"&&!s.directed&&e.id===s.parentEdge[v]){frame(`親辺 #${e.id} の逆向きは除外`,"親の頂点ではなく辺番号で除外するため、同じ頂点間の別の辺は検出できます。",{activeVertex:v},[9,10,11]);continue;}
          if(s.color[e.to]===0){
            s.parent[e.to]=v;s.parentEdge[e.to]=e.id;s.dist[e.to]=s.dist[v]+1;s.component[e.to]=component;
            s.color[e.to]=1;s.tin[e.to]=s.order.length;s.order.push(e.to);stack.push([e.to,0]);s.work=stack.map(([u])=>String(u));
            frame(`未訪問の ${e.to} へ進む`,"現在の枝を先に深く辿ります。dist は DFS 木の深さで、最短距離ではありません。",{activeVertex:e.to},mode==="dfs"?[9,11,12]:[9,12,13,14]);
          }else if(mode==="cycle"&&s.color[e.to]===1){
            const vertices=[],edges=[];for(let cur=v;cur!==e.to;cur=s.parent[cur]){vertices.push(cur);edges.push(s.parentEdge[cur]);}
            vertices.push(e.to);vertices.reverse();edges.reverse();edges.push(e.id);s.cycle={vertices,edges};s.selected=edges.slice();found=true;
            frame("探索中の祖先へ戻る辺を発見",`閉路 ${vertices.join(" → ")} → ${vertices[0]}。自己ループは 1 辺、多重辺は 2 辺の閉路にもなります。`,{activeVertex:e.to},[9,15,16]);break;
          }else frame(`頂点 ${e.to} は訪問済み`,mode==="cycle"?"終了済みの頂点へ向かう辺だけでは閉路と判定しません。":"再訪せず、次の辺を調べます。",{activeVertex:v},mode==="dfs"?[9,10]:9);
        }
        if(found)break;
      }
      if(mode==="dfs"){frame("全成分の DFS が完了","preorder と postorder、親・深さ、各 DFS 木の部分木区間を取得できます。",{activeEdge:-1,activeVertex:-1},13);if(s.n)restore();}
      else if(!found)frame("閉路はありません",s.scope?"指定した始点から到達できる範囲に限定した結果です。":"全頂点を根候補として調べました。",{activeEdge:-1,activeVertex:-1},17);
    }else if(mode==="bellman"){
      s.dist[s.source]=0;s.round=0;let early=false;
      for(let round=1;round<s.n;++round){
        s.round=round;let changed=false;frame(`緩和 ${round} 周目`,"到達できる頂点から辺を走査します。最大 V−1 周で、負閉路のない最短路を求めます。",{activeEdge:-1},[2,3]);
        for(let id=0;id<s.edges.length;++id){
          const [u,v,w]=s.edges[id],arcs=s.directed?[[u,v]]:[[u,v],[v,u]];
          for(const[from,to]of arcs){if(s.dist[from]===null)continue;const old=s.dist[to],updated=relax(from,{to,w,id});changed||=updated;
            frame(`辺 #${id}: ${updated?"緩和する":"更新しない"}`,updated?`${old===null?"∞":old} → ${s.dist[to]}。同じ周に更新した距離も後続の走査で使います。`:"距離は変わりません。",{activeVertex:from,activeEdge:id},updated?[5,6,7,8]:5);}
        }
        if(!changed){early=true;frame("更新がないため早期終了","到達可能な負閉路があれば更新が止まらないため、この時点では影響頂点もありません。",{},9);break;}
      }
      const queue=[];
      // C++ と同じく辺番号の順に（無向なら from→to、to→from の順に）調べる
      const seed=(from,to,w,id)=>{if(s.dist[from]!==null&&(s.dist[to]===null||s.dist[from]+w<s.dist[to])&&!s.negative[to]){s.negative[to]=true;queue.push(to);s.work=queue.map(String);frame(`さらに改善する辺 #${id}`,"V−1 周のあとでも短くなる頂点は、負閉路の影響を受けています。距離を最短距離として使わず、フラグを付けます。",{activeVertex:to,activeEdge:id},[11,12,13]);}};
      s.edges.forEach(([u,v,w],id)=>{seed(u,v,w,id);if(!s.directed)seed(v,u,w,id);});
      for(let p=0;p<queue.length;++p){const v=queue[p];s.work=queue.slice(p+1).map(String);for(const e of adj[v])if(!s.negative[e.to]){s.negative[e.to]=true;queue.push(e.to);s.work=queue.slice(p+1).map(String);frame(`影響を ${e.to} へ伝播`,"負閉路から先へ進める頂点も、距離をいくらでも小さくできます。",{activeVertex:e.to,activeEdge:e.id},14);}}
      s.work=[];frame("負閉路の影響範囲を確定","始点から届かない負閉路は、この始点の結果には影響しません。",{activeEdge:-1,activeVertex:-1},early?9:15);restore();
    }else if(mode==="floyd"){
      // C++ の floyd_warshall と同じ手順。null は ∞（到達不能）、negativeMatrix は −∞（負閉路を経由できる組）。
      const n=s.n;s.matrix=Array.from({length:n},()=>Array(n).fill(null));s.negativeMatrix=Array.from({length:n},()=>Array(n).fill(false));
      const parent=Array.from({length:n},()=>Array(n).fill(-1)),parentEdge=clone(parent);
      for(let i=0;i<n;++i){s.matrix[i][i]=0;for(const e of adj[i]){if(s.matrix[i][e.to]!==null&&e.w>=s.matrix[i][e.to])continue;s.matrix[i][e.to]=e.w;parent[i][e.to]=i;parentEdge[i][e.to]=e.id;}}
      const update=()=>{if(n){s.dist=s.matrix[s.source].slice();s.parent=parent[s.source].slice();s.parentEdge=parentEdge[s.source].slice();s.negative=s.negativeMatrix[s.source].slice();}};update();
      const reach=(i,j)=>s.matrix[i][j]!==null||s.negativeMatrix[i][j];
      frame("対角を 0、直接の辺を最小重みで初期化","多重辺は最小の重みだけを使います。負の自己ループなら対角が負になります。",{activeVertex:-1,activeEdge:-1},[1,2,3]);
      for(let k=0;k<n;++k){
        const through=s.negativeMatrix[k][k]||(s.matrix[k][k]!==null&&s.matrix[k][k]<0);s.k=k;s.cell=null;
        frame(`中継頂点 k=${k} を許可`,through?`dist[${k}][${k}] < 0：${k} を通る負の閉路があります。${k} を経由できる組はすべて −∞ にします。`:"k は最も外側のループです。dist[i][k] + dist[k][j] と現在値を比べます。",{activeVertex:k,activeEdge:-1},[4,5]);
        for(let i=0;i<n;++i){
          if(!reach(i,k))continue;const left=through||s.negativeMatrix[i][k];
          for(let j=0;j<n;++j){
            if(!reach(k,j)||s.negativeMatrix[i][j])continue;
            if(left||s.negativeMatrix[k][j]){s.negativeMatrix[i][j]=true;s.matrix[i][j]=null;parent[i][j]=parentEdge[i][j]=-1;s.cell=[i,j];update();
              frame(`dist[${i}][${j}] = −∞`,`${i} → ${k} → ${j} の途中で負の閉路を何周でもできます。値を足さずに −∞ とし、親を消します。`,{},[7,8,9]);continue;}
            const next=s.matrix[i][k]+s.matrix[k][j];if(s.matrix[i][j]!==null&&next>=s.matrix[i][j])continue;
            s.matrix[i][j]=next;parent[i][j]=parent[k][j];parentEdge[i][j]=parentEdge[k][j];s.cell=[i,j];update();
            frame(`dist[${i}][${j}] を ${next} へ更新`,`頂点 ${k} 経由が短いため、最後の辺の親情報（行 ${k} の parent）を引き継ぎます。`,{},[10,12,13]);
          }
        }
      }
      s.cell=null;update();
      frame("全点対の距離と負閉路の影響を確定","−∞ の組は経路を復元できません。表示する始点の行から経路を復元します。",{activeVertex:-1},14);if(n)restore();
    }else if(mode==="topological"){
      s.indegree=Array(s.n).fill(0);for(const[,v]of s.edges)++s.indegree[v];
      const queue=Array.from({length:s.n},(_,i)=>i).filter(v=>s.indegree[v]===0);s.work=queue.map(String);
      frame("入次数 0 の頂点を集める","前提となる頂点が残っていないものから、FIFO キューへ入れます。",{},[1,2]);
      while(queue.length){const v=queue.shift();s.order.push(v);s.color[v]=2;s.work=queue.map(String);frame(`頂点 ${v} を順序へ追加`,"出辺を取り除く代わりに、隣接先の入次数を減らします。",{activeVertex:v,activeEdge:-1},4);
        for(const e of adj[v]){--s.indegree[e.to];if(!s.indegree[e.to])queue.push(e.to);s.work=queue.map(String);frame(`入次数[${e.to}] → ${s.indegree[e.to]}`,s.indegree[e.to]===0?"0 になったので処理可能です。":"まだ未処理の前提が残っています。",{activeEdge:e.id},s.indegree[e.to]===0?[6,7,8]:6);}}
      s.acyclic=s.order.length===s.n;frame(s.acyclic?"トポロジカル順序が完成":"閉路があるため nullopt",s.acyclic?`順序: ${s.order.join(" → ")||"空列"}`:"残った頂点には、閉路の先で待たされている頂点も含まれます。残りすべてが閉路上とは限りません。",{activeVertex:-1,activeEdge:-1},s.acyclic?10:9);
    }else if(mode==="kruskal"||mode==="prim"){
      if(mode==="kruskal"){
        // union_find/disjoint_set_union.hpp と同じ：par は根で −1、併合は大きさの大きい方を根に（同じなら from 側）、leader で経路圧縮
        s.par=Array(s.n).fill(-1);s.siz=Array(s.n).fill(1);s.componentCount=s.n;
        const root=x=>{let r=x;while(s.par[r]!==-1)r=s.par[r];while(x!==r){const next=s.par[x];s.par[x]=r;x=next;}return r;};
        const order=s.edges.map((_,i)=>i).sort((a,b)=>s.edges[a][2]-s.edges[b][2]||a-b);s.work=order.map(i=>`#${i}:${s.edges[i][2]}`);
        frame("辺を重み順にソート","同じ重みなら辺番号順。Union-Find で、端点が別成分かを判定します。",{},[1,2]);
        for(const id of order){const[u,v,w]=s.edges[id],a=root(u),b=root(v);s.work.shift();if(a!==b){let x=a,y=b;if(s.siz[x]<s.siz[y])[x,y]=[y,x];s.par[y]=x;s.siz[x]+=s.siz[y];s.selected.push(id);s.cost+=w;--s.componentCount;}
          frame(`辺 #${id} を${a!==b?"採用":"除外"}`,a!==b?`別成分を接続。総コスト ${s.cost}、残る成分数 ${s.componentCount}。`:"端点が同じ成分なので、加えると閉路になります。自己ループも除外します。",{activeEdge:id,activeVertex:-1},a!==b?[4,6,7]:[4,5]);}
      }else{
        const used=Array(s.n).fill(false),queue=[];
        const work=()=>{queue.sort((a,b)=>a[0]-b[0]||a[1]-b[1]);s.work=queue.map(([w,id])=>`#${id}:${w}`);};
        const visit=v=>{used[v]=true;s.color[v]=2;for(const e of adj[v])if(!used[e.to])queue.push([e.w,e.id]);work();};
        for(let root=0;root<s.n;++root){if(used[root])continue;++s.componentCount;visit(root);frame(`成分の根 ${root} を追加`,"非連結なら次の未訪問頂点から再開し、最小全域森を作ります。",{activeVertex:root,activeEdge:-1},[3,4]);
          while(queue.length){const[w,id]=queue.shift(),[u,v]=s.edges[id];work();if(used[u]&&used[v]){frame(`古い辺候補 #${id} を除外`,"両端とも既に木に入っているため、加えると閉路になります。",{activeEdge:id},[6,7]);continue;}
            s.selected.push(id);s.cost+=w;const to=used[u]?v:u;visit(to);frame(`辺 #${id} で頂点 ${to} を追加`,`木と外側を結ぶ候補の中で最小。総コスト ${s.cost}。`,{activeVertex:to,activeEdge:id},[8,9,10,11]);}}
      }
      frame("最小全域森が完成",`${s.componentCount} 成分、${s.selected.length} 辺、コスト ${s.cost}。負の重みも扱えます。`,{activeVertex:-1,activeEdge:-1},mode==="kruskal"?8:12);
    }else throw new Error("unknown mode");
    return {frames,state:clone(s)};
  }
  return {trace,code:CODE};
});
