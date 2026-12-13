'use strict';
const assert=require('node:assert/strict'),Model=require('../../visualizations/dp_optimization/model.js');
let seed=312016,batches=0,snapshots=0;const random=n=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed%n;};
function subsequences(a){return Array.from({length:1<<a.length},(_,mask)=>a.filter((_,i)=>mask>>i&1));}
function increasing(a,strict,decreasing){return a.every((x,i)=>!i||(decreasing?(strict?a[i-1]>x:a[i-1]>=x):(strict?a[i-1]<x:a[i-1]<=x)));}
function lcs(a,b){return Math.max(...subsequences([...a]).filter(sub=>{let pos=0;for(const x of sub){pos=b.indexOf(x,pos);if(pos<0)return false;pos++;}return true;}).map(x=>x.length));}
function edits(a,b){const queue=[[a,0]],seen=new Set([a]),limit=Math.max(a.length,b.length);for(let at=0;at<queue.length;++at){const[s,d]=queue[at];if(s===b)return d;const next=[];for(let i=0;i<s.length;++i){next.push(s.slice(0,i)+s.slice(i+1));for(const c of 'ab')next.push(s.slice(0,i)+c+s.slice(i+1));}if(s.length<limit)for(let i=0;i<=s.length;++i)for(const c of 'ab')next.push(s.slice(0,i)+c+s.slice(i));for(const t of next)if(!seen.has(t)){seen.add(t);queue.push([t,d+1]);}}throw new Error('edit path missing');}
function bag(items,capacity,mode){const table=Array(capacity+1).fill(null);function visit(i,w,value){if(i===items.length){table[w]=table[w]===null?value:Math.max(table[w],value);return;}const item=items[i],limit=mode==='zero-one'?1:mode==='unbounded'?Math.floor(capacity/item.weight):item.count;for(let k=0;k<=limit&&w+k*item.weight<=capacity;++k)visit(i+1,w+k*item.weight,value+k*item.value);}visit(0,0,0);return table;}
function mergeOracle(a){if(a.length<=1)return 0;let best=Infinity;for(let i=0;i<a.length-1;++i){const sum=a[i]+a[i+1],next=a.slice();next.splice(i,2,sum);best=Math.min(best,sum+mergeOracle(next));}return best;}
function rectOracle(height){let best=0;for(let l=0;l<height.length;++l)for(let r=l+1;r<=height.length;++r)best=Math.max(best,Math.min(...height.slice(l,r))*(r-l));return best;}
function gridOracle(grid){let best=0;for(let t=0;t<grid.length;++t)for(let b=t+1;b<=grid.length;++b)for(let l=0;l<(grid[0]?.length??0);++l)for(let r=l+1;r<=grid[0].length;++r)if(grid.slice(t,b).every(row=>row.slice(l,r).every(x=>!x)))best=Math.max(best,(b-t)*(r-l));return best;}
function digitLayer(upper,divisor,length,expanded=null){const table=Array.from({length:divisor},()=>[[0,0],[0,0]]),bound=Number(upper.slice(0,length)||0),oldBound=Number(upper.slice(0,length-1)||0);for(let value=0;value<=bound;++value){if(expanded){const prefix=Math.floor(value/10),sum=[...String(prefix)].reduce((s,c)=>s+Number(c),0),key=[sum%divisor,Number(prefix===oldBound),Number(prefix>0)].join(',');if(!expanded.has(key))continue;}const sum=[...String(value)].reduce((s,c)=>s+Number(c),0);table[sum%divisor][Number(value===bound)][Number(value>0)]++;}return table;}
function tspOracle(cost,start){const n=cost.length,table=Array.from({length:1<<n},()=>Array(n).fill(null));let best=null;function visit(path,mask,value){const v=path.at(-1);table[mask][v]=table[mask][v]===null?value:Math.min(table[mask][v],value);if(path.length===n){if(cost[v][start]!==null)best=best===null?value+cost[v][start]:Math.min(best,value+cost[v][start]);return;}for(let to=0;to<n;++to)if(!path.includes(to)&&cost[v][to]!==null)visit([...path,to],mask|1<<to,value+cost[v][to]);}if(n)visit([start],1<<start,0);if(n<=1)best=0;return{table,best};}
function check(input){const trace=Model.run(input),c=trace.config,{mode}=c,frames=trace.frames,last=frames.at(-1);batches++;snapshots+=frames.length;
 if(!Model.code[mode])assert.ok(frames.every(f=>!('line' in f)),`${mode}: no pseudo-code, so no line`);
 if(mode==='lis'){
  for(const f of frames){const size=f.ending.filter(x=>x!==null).length,all=subsequences(c.a.slice(0,size)).filter(a=>increasing(a,c.strict,c.decreasing));assert.equal(f.tails.length,Math.max(...all.map(a=>a.length)));for(let k=0;k<f.tails.length;++k){const ends=all.filter(a=>a.length===k+1).map(a=>a.at(-1));assert.equal(f.tails[k],c.decreasing?Math.max(...ends):Math.min(...ends));}for(let i=0;i<size;++i){const ending=subsequences(c.a.slice(0,i)).map(a=>[...a,c.a[i]]).filter(a=>increasing(a,c.strict,c.decreasing));assert.equal(f.ending[i],Math.max(...ending.map(a=>a.length)));}}
  assert.equal(last.result,last.selected.length);assert.ok(last.selected.every((v,i)=>!i||last.selected[i-1]<v));assert.ok(increasing(last.selected.map(i=>c.a[i]),c.strict,c.decreasing));
 }else if(mode==='lcs'||mode==='edit'){
  for(const f of frames)for(let i=0;i<f.table.length;++i)for(let j=0;j<f.table[i].length;++j)if(f.table[i][j]!==null)assert.equal(f.table[i][j],mode==='lcs'?lcs(c.a.slice(0,i),c.b.slice(0,j)):edits(c.a.slice(0,i),c.b.slice(0,j)));
  if(mode==='lcs'){assert.equal(last.result,lcs(c.a,c.b));assert.equal(last.matches.length,last.result);assert.ok(last.matches.every(([i,j],k)=>c.a[i]===c.b[j]&&(!k||last.matches[k-1][0]<i&&last.matches[k-1][1]<j)));}
  else{let i=0,j=0,cost=0,produced='';for(const op of last.operations){assert.equal(op.i,i);assert.equal(op.j,j);if(op.kind==='Keep'){assert.equal(c.a[i],c.b[j]);produced+=c.a[i++];j++;}else if(op.kind==='Erase'){i++;cost++;}else{produced+=c.b[j++];if(op.kind==='Replace')i++;cost++;}}assert.equal(produced,c.b);assert.equal(i,c.a.length);assert.equal(j,c.b.length);assert.equal(cost,last.result);}
 }else if(['zero-one','unbounded','bounded'].includes(mode)){
  const prefix=Array.from({length:c.items.length+1},(_,n)=>bag(c.items.slice(0,n),c.capacity,mode));
  for(const f of frames){if(f.item<0){assert.deepEqual(f.dp,prefix[0]);continue;}assert.deepEqual(f.old,prefix[f.item]);const item=c.items[f.item],expected=f.old.slice();
   if(['完了','品物の完了','重さ0'].includes(f.phase))expected.splice(0,expected.length,...prefix[f.phase==='重さ0'?f.item+1:f.processed]);
   else if(mode==='bounded'&&['候補キュー','重さの更新'].includes(f.phase)){for(let w=0;w<=c.capacity;++w)if(w%item.weight<f.residue||(w%item.weight===f.residue&&Math.floor(w/item.weight)<=f.t-(f.phase==='候補キュー'?1:0)))expected[w]=prefix[f.item+1][w];}
   else if(f.phase==='重さの更新'){for(let w=0;w<=c.capacity;++w)if(mode==='zero-one'?w>=f.position:w<=f.position)expected[w]=prefix[f.item+1][w];}
   assert.deepEqual(f.dp,expected,`${mode}: ${f.title}`);
   if(mode==='bounded'&&f.queue.length){const score=x=>x.value+(f.t-x.t)*item.value;assert.ok(f.queue.every((x,i)=>x.t<=f.t&&f.t-x.t<=item.count&&(!i||f.queue[i-1].t<x.t&&score(f.queue[i-1])>score(x))));for(const x of f.queue)assert.equal(x.value,f.old[f.residue+x.t*item.weight]);if(f.phase==='重さの更新'){const candidates=[];for(let j=Math.max(0,f.t-item.count);j<=f.t;++j){const value=f.old[f.residue+j*item.weight];if(value!==null)candidates.push(value+(f.t-j)*item.value);}assert.equal(score(f.queue[0]),Math.max(...candidates));}}
  }
  assert.equal(last.result,Math.max(...prefix.at(-1).filter(x=>x!==null)));
 }else if(mode==='bitset'){
  for(const f of frames){const set=new Set(subsequences(c.a.slice(0,f.processed)).map(a=>a.reduce((s,x)=>s+x,0)).filter(s=>s<=c.capacity));assert.deepEqual(f.bits,Array.from({length:c.capacity+1},(_,s)=>Number(set.has(s))));if(f.processed){const before=new Set(subsequences(c.a.slice(0,f.processed-1)).map(a=>a.reduce((s,x)=>s+x,0)));assert.deepEqual(f.before,Array.from({length:c.capacity+1},(_,s)=>Number(before.has(s))));assert.deepEqual(f.shifted,Array.from({length:c.capacity+1},(_,s)=>Number(before.has(s-c.a[f.processed-1]))));}}
  assert.equal(last.result,last.bits.reduce((a,b)=>a+b,0));
 }else if(mode==='interval'){
  for(const f of frames)for(let l=0;l<f.table.length;++l)for(let r=l;r<f.table.length;++r)if(f.table[l][r]!==null){const optimum=mergeOracle(c.a.slice(l,r));assert.ok(f.table[l][r]>=optimum);if(f.phase==='完了'||f.active&&r-l<f.active[1]-f.active[0])assert.equal(f.table[l][r],optimum);}
  assert.equal(last.result,mergeOracle(c.a));const groups=new Set(c.a.map((_,i)=>`${i},${i+1}`));let total=0;for(const[l,k,r]of last.merges){assert.ok(groups.delete(`${l},${k}`));assert.ok(groups.delete(`${k},${r}`));groups.add(`${l},${r}`);total+=c.a.slice(l,r).reduce((a,b)=>a+b,0);}assert.equal(total,last.result);
 }else if(mode==='digit'){
  for(const f of frames){const length=f.phase==='桁の遷移'?f.position:f.completedDigits;assert.deepEqual(f.dp,digitLayer(c.upper,c.divisor,length));if(f.phase==='桁の遷移')assert.deepEqual(f.next,digitLayer(c.upper,c.divisor,length+1,new Set(f.expanded.map(x=>x.join(',')))));}
  let answer=0;for(let x=c.includeZero?0:1;x<=Number(c.upper);++x)if([...String(x)].reduce((a,b)=>a+Number(b),0)%c.divisor===0)answer++;assert.equal(last.result,answer);
 }else if(mode==='subset'){
  if(c.kind==='tsp'){const expected=tspOracle(c.matrix,c.start);for(const f of frames){const source=f.phase==='集合の拡張'?f.cells[0][0]:-1;for(let mask=0;mask<f.table.length;++mask)for(let v=0;v<c.matrix.length;++v){if(f.table[mask][v]!==null){assert.notEqual(expected.table[mask][v],null);assert.ok(f.table[mask][v]>=expected.table[mask][v]);}if(mask<=source||f.phase==='完了')assert.equal(f.table[mask][v],expected.table[mask][v]);}}
   assert.equal(last.result,expected.best===null?'なし':expected.best);if(expected.best!==null&&c.matrix.length>1){assert.equal(last.route[0],c.start);assert.equal(last.route.at(-1),c.start);assert.equal(new Set(last.route.slice(0,-1)).size,c.matrix.length);assert.equal(last.route.slice(1).reduce((s,v,i)=>s+c.matrix[last.route[i]][v],0),last.result);}
  }else if(c.kind==='submasks'){const expected=Array.from({length:c.mask+1},(_,i)=>i).filter(x=>(x&c.mask)===x).reverse();for(const f of frames)assert.deepEqual(f.submasks,expected.slice(0,f.submasks.length));assert.deepEqual(last.submasks,expected);assert.equal(last.result,expected.length);}
  else for(const f of frames)for(let mask=0;mask<c.a.length;++mask){const allowed=(f.bit??1)-1|((mask&(f.bit??0))&&mask<=f.mask?f.bit:0);let expected=0;for(let sub=0;sub<=mask;++sub)if((sub&mask)===sub&&((mask^sub)&~allowed)===0){const odd=(mask^sub).toString(2).replaceAll('0','').length%2;expected+=c.a[sub]*(c.kind==='mobius'&&odd?-1:1);}assert.equal(f.values[mask],expected);}
 }else if(mode==='rectangle'||mode==='grid'){
  const optimum=mode==='rectangle'?rectOracle(c.a):gridOracle(c.grid);for(const f of frames){assert.ok(f.best.area<=optimum);assert.equal(f.best.area,f.best.height*(f.best.right-f.best.left));if(mode==='grid'&&f.best.area){assert.equal(f.best.area,(f.best.bottom-f.best.top)*(f.best.right-f.best.left));for(let i=f.best.top;i<f.best.bottom;++i)for(let j=f.best.left;j<f.best.right;++j)assert.equal(c.grid[i][j],0);}if(mode==='rectangle')for(let i=f.best.left;i<f.best.right;++i)assert.ok(c.a[i]>=f.best.height);assert.ok(f.stack.every((x,i)=>!i||f.stack[i-1].height<x.height));if(f.candidate&&f.candidate.bottom===(mode==='grid'?f.row+1:0))for(let i=f.candidate.left;i<f.candidate.right;++i)assert.ok(f.heights[i]>=f.candidate.height);}
  assert.equal(last.result,optimum);
 }
 return trace;
}
const words=[''];for(let length=1;length<=3;++length)for(let mask=0;mask<1<<length;++mask)words.push(Array.from({length},(_,i)=>mask>>i&1?'b':'a').join(''));
for(const a of words)for(const b of words)for(const mode of ['lcs','edit'])check({mode,a,b});
for(let trial=0;trial<100;++trial){const a=Array.from({length:random(8)},()=>random(9)-4);check({mode:'lis',a,strict:!!random(2),decreasing:!!random(2)});for(const mode of ['zero-one','unbounded','bounded']){const items=Array.from({length:random(5)},()=>[mode==='unbounded'?1+random(5):random(6),random(12)-4,...(mode==='bounded'?[random(4)]:[])]);check({mode,items,capacity:random(13)});}check({mode:'bitset',a:a.map(x=>Math.abs(x)*17),capacity:random(130)});check({mode:'interval',a:a.slice(0,6)});check({mode:'digit',upper:String(random(400)),divisor:1+random(7),includeZero:!!random(2)});const n=random(5);check({mode:'subset',matrix:Array.from({length:n},()=>Array.from({length:n},()=>random(4)?random(15)-5:null)),start:n?random(n):0});check({mode:'subset',kind:'submasks',mask:random(32)});for(const kind of ['zeta','mobius'])check({mode:'subset',kind,a:Array.from({length:1<<random(5)},()=>random(15)-7)});check({mode:'rectangle',a:a.map(Math.abs)});check({mode:'grid',grid:Array.from({length:random(5)},()=>Array.from({length:4},()=>random(2)))});}
for(const capacity of [0,1,63,64,65,127,128,129,192])check({mode:'bitset',a:[0,1,63,64,65,129],capacity});
for(const a of [[],[0,0,0],[2,2,2,2],[-3,-2,-1]])for(const strict of [false,true])for(const decreasing of [false,true])check({mode:'lis',a,strict,decreasing});
for(const includeZero of [false,true])for(const upper of ['0','000','00100'])check({mode:'digit',upper,divisor:3,includeZero});
check({mode:'grid',grid:[[],[]]});check({mode:'subset',matrix:[[null]]});
for(const input of [{mode:'lis',a:Array(13).fill(0)},{mode:'lcs',a:'あ'},{mode:'edit',a:'a'.repeat(11)},{mode:'bounded',items:[[0,1]]},{mode:'unbounded',items:[[0,1]]},{mode:'zero-one',items:[[1,2]],capacity:-1},{mode:'bitset',a:[1],capacity:193},{mode:'digit',upper:'-1'},{mode:'digit',upper:''},{mode:'digit',upper:'1234567'},{mode:'digit',divisor:0},{mode:'subset',matrix:[[0,1]]},{mode:'subset',matrix:[[null]],start:1},{mode:'subset',kind:'zeta',a:[]},{mode:'subset',kind:'zeta',a:[1,2,3]},{mode:'subset',kind:'submasks',mask:32},{mode:'rectangle',a:[-1]},{mode:'grid',grid:'0 1\n0'},{mode:'grid',grid:'0 2'}])assert.throws(()=>Model.run(input));
const snapshot=check({mode:'bounded',capacity:8,items:[[2,3,3],[3,-1,2]]});const before=JSON.stringify(snapshot.frames.slice(0,-1));snapshot.frames.at(-1).dp[0]=999;assert.equal(JSON.stringify(snapshot.frames.slice(0,-1)),before);
// 擬似コードの行（LIS・LCS・編集距離・ナップサック 3 種）：手順の題から決まる行を指し、塗らないと決めた行のほかはどの行も一度は塗られる
{
  const knap=[[/^重さ0だけに到達/,[1]],[/^品物 \d+ を処理/,[2]],[/^重さ \d+ を更新/,[4,5,6]],[/^品物 \d+ が完了/,undefined],[/^容量以下の最良値/,[7]]];
  const item=(f,c)=>c.items[Number(f.title.match(/^品物 (\d+)/)[1])];
  const rules={
    lis:[[/^末尾の最良値を持つ/,[1]],[/^挿入位置を二分探索/,[3]],[/^末尾を更新/,f=>f.lo?[5,6,7]:[6,7]],[/^前の要素をたどる/,[10,11]],[/^最長部分列が確定/,[12]]],
    lcs:[[/^空の接頭辞を初期化/,[1]],[/^dp\[\d+\]\[\d+\] を確定/,(f,c)=>{const [,i,j]=f.title.match(/^dp\[(\d+)\]\[(\d+)\]/).map(Number);return c.a[i-1]===c.b[j-1]?[4,5,6]:[4];}],
      // 復元は C++ では i と j がどちらも正の間だけ。図が (0, 0) まで続ける残りの手順は塗らない
      [/^一致する文字を採用/,[10]],[/^Aの末尾を使わない/,f=>f.active[1]?[11]:undefined],[/^Bの末尾を使わない/,f=>f.active[0]?[12]:undefined],[/^共通部分列を復元/,[13]]],
    edit:[[/^空の接頭辞を初期化/,[1]],[/^dp\[\d+\]\[\d+\] を確定/,[4,5,6,7,8]],[/^(Keep|Replace)$/,[12]],[/^Erase$/,[14]],[/^Insert$/,[15]],[/^編集操作を復元/,[16]]],
    'zero-one':knap,unbounded:knap,
    bounded:[[/^重さ0だけに到達/,[1]],[/^品物 \d+ を処理/,(f,c)=>{const it=item(f,c);return it.count&&it.weight&&it.weight<=c.capacity?[2,7]:[2];}],
      [/^重さ0の品物をまとめる/,(f,c)=>c.items[f.item].count?[5,6]:[3]],[/^期限切れの候補を除く/,[11]],[/^劣る末尾候補を除く/,[14]],
      [/^剰余 \d+、位置 \d+ を確定/,f=>f.old[f.target]!==null?[15,16]:[16]],
      // 個数 0 か容量より重い品物は、C++ では 3 行目で飛ばす
      [/^品物 \d+ が完了/,(f,c)=>{const it=item(f,c);return it.weight&&(!it.count||it.weight>c.capacity)?[3]:undefined;}],[/^容量以下の最良値/,[17]]],
  };
  // for・while の見出しと、手順にならない代入の行
  const unused={lis:[2,4,8,9],lcs:[2,3,7,8,9],edit:[2,3,9,10,11,13],'zero-one':[3],unbounded:[3],bounded:[4,8,9,10,12,13]};
  let x=88172645;const rand=n=>{x^=x<<13;x^=x>>>17;x^=x<<5;return (x>>>0)%n;};
  const word=()=>Array.from({length:rand(8)},()=>'abc'[rand(3)]).join('');
  const inputs=mode=>{
    if(mode==='lis')return {mode,a:Array.from({length:rand(10)},()=>rand(9)-4),strict:!!rand(2),decreasing:!rand(3)};
    if(mode==='lcs'||mode==='edit')return {mode,a:word(),b:word()};
    const capacity=rand(16),items=Array.from({length:rand(5)},()=>mode==='bounded'?[rand(5),rand(9)-2,rand(4)]:[mode==='unbounded'?1+rand(5):rand(5),rand(9)-2]);
    return {mode,items,capacity};
  };
  for(const mode of Object.keys(rules)){
    const hit=new Set();
    for(let trial=0;trial<200;++trial){
      const {config,frames}=Model.run(inputs(mode));
      for(const f of frames){
        const rule=rules[mode].find(([re])=>re.test(f.title));assert.ok(rule,`${mode}: no rule for "${f.title}"`);
        const want=typeof rule[1]==='function'?rule[1](f,config):rule[1];
        assert.deepEqual(f.line===undefined?undefined:[].concat(f.line),want,`${mode}: "${f.title}"`);
        [].concat(f.line??[]).forEach(line=>{assert.ok(line>=1&&line<=Model.code[mode].length);hit.add(line);});
      }
    }
    assert.deepEqual(Model.code[mode].map((_,i)=>i+1).filter(line=>!hit.has(line)&&!unused[mode].includes(line)),[],`${mode}: lines never highlighted`);
    for(const line of Model.code[mode])assert.ok([...line].reduce((w,ch)=>w+(ch.charCodeAt(0)>0x2e7f?2:1),0)<=30,`${mode}: "${line}" is wider than 30 columns`);
  }
}
console.log(`DP model: ${batches} batches / ${snapshots} snapshots; subsequences, edit-string BFS, item-count enumeration, decimal prefixes, merge orders, TSP permutations, all submasks, grid rectangles, word boundaries, snapshot isolation and pseudo-code lines passed`);
