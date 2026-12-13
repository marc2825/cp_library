(function(root){
'use strict';
const modes=[
 ['group_potentialized_disjoint_set_union','D-20 / 非可換群DSU','union_find',{n:3,edges:[[0,1,[1,0,2]],[1,2,[0,2,1]]],query:[0,2]}],
 ['fully_dynamic_connectivity','D-21 / Fully Dynamic Connectivity','union_find',{n:4,ops:[['add',0,1],['add',1,2],['add',0,2],['erase',0],['query',0,2],['erase',2],['query',0,2]]}],
 ['kinetic_segtree','D-22 / Kinetic Segment Tree','range_query',{lines:[[1,0],[-1,10]],time:6}],
 ['rbst_segment_tree','D-23 / RBST Segment Tree','ordered_structure',{values:['a','b','c','d'],insert:[2,'X'],reverse:[1,4],split:3,query:[1,4]}],
 ['division_segment_tree_beats','D-24 / Floor Division Beats','range_query',{values:[10,21,32,43],ops:[['divide',0,4,3],['add',1,3,2]]}],
 ['static_range_mode','D-25 / Static Range Mode','static_query',{values:[2,1,2,3,1,2],queries:[[0,6],[1,5]]}],
 ['static_range_lis','D-26 / Static Range LIS','static_query',{values:[3,1,2,2,4,0,5],queries:[[0,7],[1,5],[3,3]]}],
 ['static_range_inversions','D-27 / 静的転倒数','offline_query',{values:[3,1,2,1],queries:[[0,4],[1,4],[2,2]]}],
 ['dynamic_wavelet_matrix','D-28 / Dynamic Wavelet Matrix','range_query',{values:[5,1,4,1],bits:3,ops:[['insert',2,7],['set',0,2],['rank',1,5],['kth',0,5,2],['select',1,1],['erase',2],['freq',0,4,1,4]]}],
 ['dynamic_bit_vector','D-29 / Dynamic Rank/Select','ordered_structure',{values:[1,0,1,1],ops:[['insert',1,1],['erase',3]],rank:[1,4],selects:[[0,0],[1,2]]}],
 ['finger_tree','D-30 / Finger Tree','ordered_structure',{values:['a','b','c'],tail:['x','y'],split:2}],
 ['partially_retroactive_priority_queue','D-31 / Retroactive Priority Queue','ordered_structure',{times:[1,3,4,8],ops:[['insert',1,5],['insert',4,2],['delete_min',8],['observe'],['insert',3,1],['observe'],['erase',8],['observe']]}],
 ['persistent_lazy_rbst','D-32 / Persistent Lazy RBST','ordered_structure',{values:[1,2,3],apply:[0,2,10],reverse:[0,3],query:[0,2]}],
 ['orthogonal_range_query','D-33 / 多次元直交範囲','offline_query',{points:[[0,0,0],[1,2,3],[1,2,3]],weights:[4,5,6],boxes:[[[0,0,0],[2,3,4]],[[1,2,3],[2,3,4]]]}],
 ['dynamic_nearest_neighbor','D-34 / Dynamic Nearest Neighbor','range_query',{points:[[0,0,0],[3,0,0]],query:[2,0,0],move:[0,[2,0,0]],erase:1,query2:[2,1,0]}],
 ['fenwick_tree_nd','D-35 / Multidimensional Fenwick','range_query',{points:[[1,2,3],[4,5,6]],weights:[7,11],upper:[5,6,7],lower:[0,0,0],boxUpper:[3,4,5]}]
].map(([id,title,category,sample])=>({id,title,doc:`${category}/${id}.md`,sample}));
function requireThat(ok,message){if(!ok)throw new Error(message);}
function integer(x,lo=-1000000,hi=1000000){requireThat(Number.isSafeInteger(x)&&lo<=x&&x<=hi,'整数と許容範囲を確認してください');return x;}
function array(x,limit=200){requireThat(Array.isArray(x)&&x.length<=limit,'配列の形式・長さを確認してください');return x;}
function bounds(pair,n){array(pair,2);requireThat(pair.length===2,'区間は [l,r]');integer(pair[0],0,n);integer(pair[1],pair[0],n);return pair;}
function numericValues(input){return array(input.values,60).map(x=>integer(x));}
function strings(input){return array(input,60).map(x=>{requireThat(typeof x==='string'&&x.length<=8,'短い文字列を指定してください');return x;});}
function trace(id,input){
 requireThat(input&&typeof input==='object','JSON objectを指定してください');
 const steps=[],result=[];
 const emit=(title,detail,columns,rows,values=[])=>steps.push({title,detail,columns,rows,values});
 const output=(...xs)=>result.push(...xs.map(String));
 const sequence=(title,a,detail)=>emit(title,detail,['位置','値','prefix'],a.map((x,i)=>[i,x,a.slice(0,i+1).reduce((s,v)=>typeof v==='number'?s+v:s+v,typeof x==='number'?0:'')]));
 if(id==='group_potentialized_disjoint_set_union'){
   const n=integer(input.n,1,30),graph=Array.from({length:n},()=>[]),identity=[0,1,2],multiply=(a,b)=>b.map(x=>a[x]),inverse=a=>a.map((_,i)=>a.indexOf(i));
   for(const edge of array(input.edges)){requireThat(edge.length===3,'辺は [u,v,置換]');const [u,v,p]=edge;integer(u,0,n-1);integer(v,0,n-1);requireThat(JSON.stringify([...array(p,3)].sort())==='[0,1,2]','3要素の置換を指定してください');graph[u].push([v,p]);graph[v].push([u,inverse(p)]);}
   const [start,target]=array(input.query,2);integer(start,0,n-1);integer(target,0,n-1);const potential=Array(n).fill(null);potential[start]=identity;const queue=[start];
   for(const u of queue)for(const [v,p]of graph[u]){const next=multiply(potential[u],p);if(potential[v])requireThat(JSON.stringify(next)===JSON.stringify(potential[v]),'矛盾する制約です');else{potential[v]=next;queue.push(v);emit(`${u} → ${v}`,'積の順序を保持して根からの差を計算します',['頂点','根からの置換'],potential.map((x,i)=>[i,x?x.join(' '):'未接続']));}}
   if(potential[target])output(...potential[target]);else output('disconnected');
 }else if(id==='fully_dynamic_connectivity'){
   const n=integer(input.n,1,30),edges=[];
   function components(){const labels=Array(n).fill(-1);let count=0;for(let s=0;s<n;s++)if(labels[s]<0){const todo=[s];labels[s]=count;for(const u of todo)for(const e of edges)if(e.active){const v=e.u===u?e.v:e.v===u?e.u:-1;if(v>=0&&labels[v]<0){labels[v]=count;todo.push(v);}}count++;}return {labels,count};}
   let observed=0;
   for(const op of array(input.ops)){if(op[0]==='add'){integer(op[1],0,n-1);integer(op[2],0,n-1);edges.push({u:op[1],v:op[2],active:true});}else if(op[0]==='erase'){integer(op[1],0,edges.length-1);edges[op[1]].active=false;}else requireThat(op[0]==='query','未知の操作');const c=components();if(op[0]==='query'){integer(op[1],0,n-1);integer(op[2],0,n-1);output(Number(c.labels[op[1]]===c.labels[op[2]]),observed++?c.count:c.labels.filter(x=>x===c.labels[op[1]]).length);}emit(op.join(' '),'削除後の成分を確認します。図解では探索で連結を再計算します。',['辺ID','端点','生存'],edges.map((e,i)=>[i,`${e.u} — ${e.v}`,e.active?'○':'−']),[{label:'成分',value:c.labels.join(' ')}]);}
 }else if(id==='kinetic_segtree'){
   const lines=array(input.lines,60);requireThat(lines.length>0,'線形式を1本以上指定してください');for(const line of lines){requireThat(line.length===2,'線形値は [a,b]');line.forEach(x=>integer(x));}const t=integer(input.time,0,1000);
   function winner(time){let best=0;for(let i=1;i<lines.length;i++)if(lines[i][0]*time+lines[i][1]<lines[best][0]*time+lines[best][1])best=i;return best;}
   // 全トーナメント節のcertificateを再帰的に求める。
   function certificate(l,r){if(r-l===1)return [l,Infinity];const m=(l+r)>>1,[a,x]=certificate(l,m),[b,y]=certificate(m,r);const w=lines[a][1]<=lines[b][1]?a:b,loser=w===a?b:a;let expiry=Math.min(x,y);if(lines[loser][0]<lines[w][0]){const gap=lines[loser][1]-lines[w][1],speed=lines[w][0]-lines[loser][0];expiry=Math.min(expiry,Math.floor(gap/speed)+(gap%speed!==0||loser>w?1:0));}return[w,expiry];}
   const next=certificate(0,lines.length)[1];output(Number.isFinite(next)?next:'none');for(const time of [...new Set([0,Math.min(t,Number.isFinite(next)?next:t),t])]){const w=winner(time);emit(`時刻 ${time}`,'線形値を比較し、同値なら小さいindexが勝ちます',['位置','傾き','切片','現在値','勝者'],lines.map(([a,b],i)=>[i,a,b,a*time+b,i===w?'○':'']));}const w=winner(t);output(w,lines[w][0]*t+lines[w][1]);
 }else if(id==='rbst_segment_tree'){
   const a=strings(input.values);sequence('初期列',a,'列の順序に沿って非可換積を取ります');const [p,x]=input.insert;integer(p,0,a.length);strings([x]);a.splice(p,0,x);sequence('挿入',a,'位置をsplitして新要素を結合します');const [l,r]=bounds(input.reverse,a.length);a.splice(l,r-l,...a.slice(l,r).reverse());sequence('反転',a,'forward/backwardの集約を交換します');const [ql,qr]=bounds(input.query,a.length);output(a.join(''),a.slice(ql,qr).join(''));integer(input.split,0,a.length);output(a.slice(input.split).concat(a.slice(0,input.split)).join(''));emit('split / concat','左右の列を分けて順序を交換します',['左','右'],[[a.slice(0,input.split).join(''),a.slice(input.split).join('')]]);
 }else if(id==='division_segment_tree_beats'){
   // C++ と同じく中点で分ける木をたどり、完全に含まれる節点ごとに「代入・加算・子へ降りる」を決める。
   const a=numericValues(input);a.forEach(x=>integer(x,0));const n=a.length;
   const show=(title,detail,active)=>steps.push({title,detail,columns:[],rows:[],values:a.slice(),active});
   const fill=(l,r,f)=>{for(let i=l;i<r;i++)a[i]=f(a[i]);};
   function visit(l,r,ql,qr,x,kind){
     if(qr<=l||r<=ql)return;
     if(ql<=l&&r<=qr){
       if(kind==='assign'){fill(l,r,()=>x);show(`節点 [${l},${r}) に代入 ${x}`,'完全に含まれる節点に、代入の遅延を置きます。',[l,r]);return;}
       if(kind==='add'){fill(l,r,v=>v+x);show(`節点 [${l},${r}) に加算 ${x}`,'完全に含まれる節点に、加算の遅延を置きます。',[l,r]);return;}
       const part=a.slice(l,r),low=Math.min(...part),high=Math.max(...part),lowQ=Math.floor(low/x),highQ=Math.floor(high/x);
       if(r-l===1){a[l]=lowQ;show(`葉 a[${l}]：${low} → ${lowQ}`,`1 要素の節点なので、商 ${lowQ} をそのまま代入します。`,[l,r]);return;}
       if(lowQ===highQ){fill(l,r,()=>lowQ);show(`節点 [${l},${r})：代入にする`,`最小 ${low} と最大 ${high} を ${x} で割った商がどちらも ${lowQ} なので、${lowQ} の代入にまとめます。`,[l,r]);return;}
       if(lowQ-low===highQ-high){fill(l,r,v=>v+lowQ-low);show(`節点 [${l},${r})：加算にする`,`最小 ${low} → ${lowQ}、最大 ${high} → ${highQ} で減る量が ${low-lowQ} にそろうので、${lowQ-low} の加算にまとめます。`,[l,r]);return;}
       show(`節点 [${l},${r})：子へ降りる`,`最小 ${low} → ${lowQ}、最大 ${high} → ${highQ} で、商も減る量もそろわないので、左右の子に分けます。`,[l,r]);
     }
     const m=l+Math.floor((r-l)/2);visit(l,m,ql,qr,x,kind);visit(m,r,ql,qr,x,kind);
   }
   show('初期列',n?'各節点は区間の最小・最大・和を持ちます。割り算では、完全に含まれる節点ごとに、まとめて変換できるかを最小と最大で判定します。':'空の列です。',[0,0]);
   for(const [kind,l,r,x]of array(input.ops)){
     requireThat(['divide','add','assign'].includes(kind),'未知の操作');bounds([l,r],n);integer(x,kind==='divide'?1:0);
     if(l===r){show(`${kind} [${l},${r})`,'空区間なので、C++ は何もせずに戻ります。',[l,r]);continue;}
     if(kind==='divide'&&x===1){show(`divide [${l},${r}) を 1 で`,'1 で割っても値は変わらないので、C++ は何もせずに戻ります。',[l,r]);continue;}
     visit(0,n,l,r,x,kind);
   }
   // 空の列の最小は C++ と同じく LLONG_MAX、最大は 0。
   output(a.reduce((s,x)=>s+x,0),n?Math.min(...a):'9223372036854775807',n?Math.max(...a):0);
 }else if(['static_range_mode','static_range_lis','static_range_inversions'].includes(id)){
   const a=numericValues(input);for(const range of array(input.queries)){const[l,r]=bounds(range,a.length),part=a.slice(l,r);if(id==='static_range_mode'){const freq=new Map();part.forEach(x=>freq.set(x,(freq.get(x)||0)+1));const sorted=[...freq].sort((x,y)=>y[1]-x[1]||x[0]-y[0]);emit(`[${l},${r}) の頻度`,'最大頻度、同数なら小さい値を選びます',['値','頻度'],sorted);if(sorted.length)output(...sorted[0]);else output('empty');}else if(id==='static_range_lis'){const tails=[];for(let i=l;i<r;i++){let p=tails.findIndex(x=>x>=a[i]);if(p<0)p=tails.length;tails[p]=a[i];emit(`[${l},${r}) / 位置 ${i}`,'図解ではLISの意味をtails法で確認します。C++はSeaweedで前計算します。',['長さ','最小末尾'],tails.map((x,j)=>[j+1,x]));}output(tails.length);if(l===r)emit('空区間','長さは0です',[],[]);}else{const pairs=[];for(let i=l;i<r;i++)for(let j=i+1;j<r;j++)if(a[i]>a[j])pairs.push([i,j,a[i],a[j]]);emit(`[${l},${r}) の転倒`,'左が大きい組を数えます。C++はMo + Fenwickで端点を動かします。',['i','j','a[i]','a[j]'],pairs);output(pairs.length);}}
 }else if(id==='dynamic_bit_vector'){
   const a=numericValues(input);a.forEach(x=>integer(x,0,1));for(const op of array(input.ops)){if(op[0]==='insert'){integer(op[1],0,a.length);integer(op[2],0,1);a.splice(op[1],0,op[2]);}else{requireThat(op[0]==='erase','未知の操作');integer(op[1],0,a.length-1);a.splice(op[1],1);}emit(op.join(' '),'部分木に保持する0/1個数の意味をprefix頻度で確認します',['位置','bit','rank(0,i+1)','rank(1,i+1)'],a.map((x,i)=>[i,x,a.slice(0,i+1).filter(v=>v===0).length,a.slice(0,i+1).filter(v=>v===1).length]));}const[b,end]=input.rank;integer(b,0,1);integer(end,0,a.length);output(a.slice(0,end).filter(x=>x===b).length);for(const[bit,k]of array(input.selects)){integer(bit,0,1);integer(k,-1);output(a.map((x,i)=>x===bit?i:-1).filter(i=>i>=0)[k]??-1);}
 }else if(id==='dynamic_wavelet_matrix'){
   const a=numericValues(input),bits=integer(input.bits,1,20),limit=2**bits;a.forEach(x=>integer(x,0,limit-1));
   // 各段の表。更新の手順は全段を、問い合わせの手順は最下段（bit 0）の表を出し、列と表の形をそろえる（変わった値の比較が崩れないように）。
   const columns=['段内位置','値','bit','prefix 0'];
   function tables(){const out=[];let current=a.slice();for(let d=bits-1;d>=0;d--){const flag=current.map(x=>Math.floor(x/2**d)%2);out.push([d,current.map((x,i)=>[i,x,flag[i],flag.slice(0,i+1).filter(v=>v===0).length])]);current=current.filter((_,i)=>!flag[i]).concat(current.filter((_,i)=>flag[i]));}return out;}
   function layers(label){for(const [d,rows]of tables())steps.push({title:`${label} / bit ${d}`,detail:'0側を先に、1側を後に安定分割します',columns,rows,values:a.slice(),active:[0,0]});}
   // 問い合わせは配列を直接数えて答え、数えた区間を強調する（段をたどる手順は省く）。
   function ask(title,detail,l,r){steps.push({title,detail,columns,rows:tables().at(-1)?.[1]||[],values:a.slice(),active:[l,r]});}
   for(const op of array(input.ops)){const kind=op[0];if(kind==='insert'||kind==='set'){integer(op[1],0,a.length-(kind==='set'?1:0));integer(op[2],0,limit-1);if(kind==='insert')a.splice(op[1],0,op[2]);else a[op[1]]=op[2];layers(kind);}else if(kind==='erase'){integer(op[1],0,a.length-1);output(a.splice(op[1],1)[0]);layers(kind);}else if(kind==='rank'){integer(op[1],0,limit-1);integer(op[2],0,a.length);const v=a.slice(0,op[2]).filter(x=>x===op[1]).length;output(v);ask(`rank(${op[1]}, ${op[2]}) = ${v}`,`先頭から位置 ${op[2]} の手前までにある ${op[1]} を数えます。`,0,op[2]);}else if(kind==='select'){integer(op[1],0,limit-1);integer(op[2],0);const v=a.map((x,i)=>x===op[1]?i:-1).filter(i=>i>=0)[op[2]]??-1;output(v);ask(`select(${op[1]}, ${op[2]}) = ${v}`,v<0?`${op[1]} は ${op[2]+1} 個もないので −1 です。`:`${op[1]} の ${op[2]+1} 個目（0 から数えて ${op[2]} 番目）は位置 ${v} です。`,0,a.length);}else if(kind==='kth'){bounds(op.slice(1,3),a.length);integer(op[3],0);const sorted=a.slice(op[1],op[2]).sort((x,y)=>x-y),v=sorted[op[3]]??'none';output(v);ask(`kth_smallest(${op[1]}, ${op[2]}, ${op[3]}) = ${v}`,`区間の値を小さい順に並べると ${sorted.join(' ')||'（なし）'}。0 から数えて ${op[3]} 番目です。`,op[1],op[2]);}else if(kind==='freq'){bounds(op.slice(1,3),a.length);integer(op[3],0,limit);integer(op[4],0,limit);const v=a.slice(op[1],op[2]).filter(x=>op[3]<=x&&x<op[4]).length;output(v);ask(`range_freq(${op[1]}, ${op[2]}, ${op[3]}, ${op[4]}) = ${v}`,`区間 [${op[1]}, ${op[2]}) で ${op[3]} 以上 ${op[4]} 未満の値を数えます。`,op[1],op[2]);}else throw new Error('未知の操作');}
 }else if(id==='finger_tree'){
   const original=strings(input.values),a=original.concat(strings(input.tail));integer(input.split,0,a.length);sequence('元の版',original,'コピーしても元の版を保持します');
   const shape=(a,level=0)=>{if(a.length<=1)return [[level,'Single / Empty',a.join('')]];let leftCount=Math.min(4,Math.ceil(a.length/2));const rightCount=Math.min(4,a.length-leftCount);if(a.length-leftCount-rightCount===1)leftCount--;const left=a.slice(0,leftCount),right=a.slice(a.length-rightCount),middle=a.slice(leftCount,a.length-rightCount),groups=[];while(middle.length){let size=middle.length===4?2:Math.min(3,middle.length);groups.push(middle.splice(0,size).join(''));}return [[level,'prefix digit',left.join(' | ')],...shape(groups,level+1),[level,'suffix digit',right.join(' | ')]];};
   emit('digit / middle の概念図','1〜4要素のdigitと2/3要素nodeを再帰的に配置します。配置は説明用でC++と同一形状ではありません。',['深さ','部位','要素'],shape(a));const left=a.slice(0,input.split),right=a.slice(input.split);output(left.join(''),right.join(''));requireThat(right.length>0,'右側にpopできる要素が必要です');right.shift();output(right.join(''),original.join(''));sequence('右側をpop',right,'split前の版は変更されません');
 }else if(id==='partially_retroactive_priority_queue'){
   const times=array(input.times,60).map(x=>integer(x));requireThat(new Set(times).size===times.length,'時刻は重複なし');times.sort((a,b)=>a-b);const history=new Map();
   function replay(){const live=[];let valid=true;for(const t of times){const event=history.get(t);if(!event)continue;if(event[0]==='insert')live.push({t,key:event[1]});else{if(!live.length){valid=false;break;}live.sort((a,b)=>a.key-b.key||a.t-b.t);live.shift();}}return {valid,live};}
   for(const op of array(input.ops)){if(op[0]==='observe'){const{live}=replay();output(live.length?Math.min(...live.map(x=>x.key)):'none',live.length);continue;}integer(op[1]);requireThat(times.includes(op[1]),'未登録時刻');const old=history.get(op[1]);if(op[0]==='erase'){requireThat(old,'空の時刻です');history.delete(op[1]);}else{requireThat(!old,'時刻が使用中です');requireThat(['insert','delete_min'].includes(op[0]),'未知の操作');if(op[0]==='insert')integer(op[2]);history.set(op[1],[op[0],op[2]]);}const{valid,live}=replay();if(!valid){if(old)history.set(op[1],old);else history.delete(op[1]);emit('編集を拒否','空へのdelete-minが生じるため履歴を保持します',[],[]);continue;}const alive=new Set(live.map(x=>x.t));let height=0;emit(op.join(' '),'現在に残るinsert=0、消えたinsert=+1、delete-min=-1。prefix和0がbridgeです。',['時刻','操作','重み','prefix和','bridge'],times.map(t=>{const e=history.get(t),weight=!e?0:e[0]==='delete_min'?-1:alive.has(t)?0:1;height+=weight;return[t,e?e.join(' '):'空',weight,height,height===0?'○':''];}));}
 }else if(id==='persistent_lazy_rbst'){
   const old=numericValues(input),a=old.slice();sequence('元の版',old,'根の参照をコピーして保持します');const[l,r,delta]=input.apply;bounds([l,r],a.length);integer(delta);for(let i=l;i<r;i++)a[i]+=delta;sequence('区間作用後',a,'更新経路のみ新しいノードにします');const[x,y]=bounds(input.reverse,a.length);a.splice(x,y-x,...a.slice(x,y).reverse());sequence('反転後',a,'順方向と逆方向の積を交換します');const[ql,qr]=bounds(input.query,a.length);output(old.reduce((s,x)=>s+x,0),a.reduce((s,x)=>s+x,0),a.slice(ql,qr).reduce((s,x)=>s+x,0));
 }else if(['orthogonal_range_query','fenwick_tree_nd','dynamic_nearest_neighbor'].includes(id)){
   const points=array(input.points,60).map(p=>array(p,10).map(x=>integer(x)));requireThat(points.length>0,'点を1個以上指定してください');const d=points[0].length;requireThat(d>0&&points.every(p=>p.length===d),'次元を揃えてください');const point=p=>{requireThat(array(p,10).length===d,'次元を揃えてください');p.forEach(x=>integer(x));return p;};
   if(id==='dynamic_nearest_neighbor'){const active=points.map(()=>true);function query(q){point(q);let best=-1,dist=Infinity;const rows=points.map((p,i)=>{const value=p.reduce((s,x,k)=>s+(x-q[k])**2,0);if(active[i]&&value<dist){best=i;dist=value;}return[i,p.join(' '),active[i]?'○':'−',value];});emit('最近傍の候補','図解は全点距離を表示します。C++はKDのboxで候補を枝刈りします。',['ID','座標','生存','距離²'],rows);return[best,dist];}output(query(input.query)[0]);integer(input.move[0],0,points.length-1);points[input.move[0]]=point(input.move[1]);integer(input.erase,0,points.length-1);active[input.erase]=false;output(...query(input.query2));}
   else {const weights=array(input.weights,60).map(x=>integer(x));requireThat(weights.length===points.length,'重み数を揃えてください');function box(lo,hi){point(lo);point(hi);let count=0,sum=0;const rows=points.map((p,i)=>{const inside=p.every((x,k)=>lo[k]<=x&&x<hi[k]);if(inside){count++;sum+=weights[i];}return[p.join(' '),weights[i],inside?'○':'−'];});emit('半開boxの集約',`各軸 [${lo.join(', ')}] 以上、[${hi.join(', ')}] 未満`,['座標','重み','box内'],rows);return[count,sum];}if(id==='orthogonal_range_query'){requireThat(input.boxes.length===2,'boxを2個指定してください');output(box(...input.boxes[0])[0],box(...input.boxes[1])[1]);}else{point(input.upper);output(points.reduce((sum,p,i)=>sum+(p.every((x,k)=>x<input.upper[k])?weights[i]:0),0),box(input.lower,input.boxUpper)[1]);const axes=Array.from({length:d},(_,k)=>[...new Set(points.map(p=>p[k]))].sort((a,b)=>a-b));emit('疎なFenwickの更新経路','各軸の圧縮rankから i += lowbit(i) で親へ進みます。実装は親ごとに次元を減らして圧縮します。',['点','第1軸rank','第1軸Fenwick経路'],points.map(p=>{const rank=axes[0].indexOf(p[0])+1,path=[];for(let i=rank;i<=axes[0].length;i+=i&-i)path.push(i);return[p.join(' '),rank,path.join(' → ')];}));}}
 }else throw new Error('未知のモード');
 if(!steps.length)emit('空の入力','結果を確認してください',[],[]);
 return {steps,result};
}
const api={modes,trace};if(typeof module!=='undefined')module.exports=api;root.DataStructureAdvancedModel=api;
})(typeof window!=='undefined'?window:globalThis);
