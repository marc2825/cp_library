(function(root){
'use strict';
const MODES=['factorial','binomial','permutation','combination','catalan','multiset','inclusion'];
const clone=x=>JSON.parse(JSON.stringify(x,(_,v)=>typeof v==='bigint'?String(v):v));
function integer(value,label,lo,hi){if(typeof value==='number'&&!Number.isSafeInteger(value))throw new Error(`${label}は十進文字列で入力してください。`);const s=String(value??'').trim();if(!/^-?\d+$/.test(s))throw new Error(`${label}は整数にしてください。`);const x=BigInt(s);if(x<lo||x>hi)throw new Error(`${label}は${lo}〜${hi}の範囲にしてください。`);return x;}
function normalize(input){const mode=input.mode||'factorial';if(!MODES.includes(mode))throw new Error('未対応のモードです。');
 const c={mode,modulus:String(integer(input.modulus??(mode==='inclusion'?0:1000000007),'法',mode==='inclusion'?0n:-(1n<<63n),(1n<<63n)-1n))};
 if(mode!=='inclusion'&&BigInt(c.modulus)<=0n)throw new Error(`法 ${c.modulus} が正ではありません（C++ は invalid_argument を投げます）。`);
 if(mode==='inclusion'){
  c.universe=Number(integer(input.universe??8,'全体集合の要素数',0n,12n));c.target=input.target||'union';if(!['union','complement'].includes(c.target))throw new Error('包除の対象を選んでください。');
  let lines=Array.isArray(input.sets)?input.sets:String(input.sets??'').trim().split('\n').filter(s=>s.trim());if(lines.length>6)throw new Error('集合は6個以内にしてください。');
  c.sets=lines.map(line=>{const values=(Array.isArray(line)?line.map(String):String(line).trim().split(/[\s,]+/)).filter(x=>x&&x!=='-');return [...new Set(values.map(x=>Number(integer(x,'集合の要素',0n,BigInt(c.universe-1)))))].sort((a,b)=>a-b);});
 }else{
  c.n=Number(integer(input.n??5,'n',-5n,60n));c.k=Number(integer(input.k??2,'k',-5n,60n));c.bound=Number(integer(input.bound??6,'前計算の上限',-5n,30n));if(c.bound<0)throw new Error(`前計算の上限 ${c.bound} が負です（C++ は invalid_argument を投げます）。`);
  c.backend=['factorial','permutation'].includes(mode)?'factorial':input.backend||'factorial';if(!['factorial','pascal'].includes(c.backend))throw new Error('計算法を選んでください。');
  if(mode==='factorial'&&(c.n<0||c.n>c.bound))throw new Error(`factorial(${c.n}) は 0〜${c.bound} の表の外です（C++ は out_of_range を投げます）。`);
 }
 return c;
}
function defaults(mode){return {mode,n:mode==='catalan'?4:mode==='multiset'?3:5,k:['permutation','combination'].includes(mode)?3:mode==='multiset'?4:2,bound:mode==='catalan'?8:6,backend:'factorial',modulus:mode==='inclusion'?'0':'1000000007',universe:8,sets:'0 1 2 3\n2 3 4 5\n3 5 6',target:'union'};}
function scenario(mode,kind){const c=defaults(mode);if(kind==='basic')return c;
 if(kind==='empty'){c.n=0;c.k=0;c.bound=0;c.sets='';c.universe=0;}
 else if(kind==='composite'){c.modulus='12';c.backend='pascal';if(mode==='permutation'){c.n=2;c.k=1;c.bound=2;c.modulus='15';}}
 else if(kind==='nonunit'){c.modulus='7';c.bound=7;c.backend='factorial';}
 else if(kind==='mod-one')c.modulus='1';
 else if(kind==='large-mod')c.modulus='9223372036854775783';
 else if(kind==='out-of-range'){c.bound=2;c.n=5;c.k=2;}
 else if(kind==='overlap'){c.universe=3;c.sets='0 1 2\n0 1 2';c.target='complement';}
 else if(kind==='zero-types'){c.n=0;c.k=4;}
 else throw new Error('未対応の例です。');return c;
}
// 擬似コード：C++ の処理の順に合わせる。手順の line はこの配列の 1 始まりの行番号
const CODE={factorial:['fact[0] ← 1 mod m','for i ← 1 to max_n:','  fact[i] ← fact[i−1]·i mod m','inv ← fact[max_n] の逆元','if 逆元がない: domain_error','finv[max_n] ← inv','for i ← max_n down to 1:','  finv[i−1] ← finv[i]·i mod m','return fact[n], finv[n]'],
 inclusion:['result ← 0','for mask ← s to 2^m − 1:','  v ← intersection(mask)','  if popcount(mask) が奇数:','    result += σ·v','  else: result −= σ·v','return result']};
function inverse(a,m){let r0=a,r1=m,x0=1n,x1=0n;while(r1){const q=r0/r1;[r0,r1]=[r1,r0%r1];[x0,x1]=[x1,x0-q*x1];}return r0===1n?(x0%m+m)%m:null;}
function run(input){const c=normalize(input),m=BigInt(c.modulus),reduce=x=>m?(x%m+m)%m:x,frames=[],fact=[],invfact=[],pascal=[],terms=[];let phase='初期',stage='initial',i=null,selection=[],expression='',accumulator=null;
 const save=(title,description,more={})=>frames.push(clone({title,description,phase,stage,i,fact,invfact,pascal,terms,selection,expression,accumulator,result:'未確定',done:false,checkpoint:false,...more}));
 const L=line=>CODE[c.mode]?{line}:{};
 if(c.mode==='inclusion'){
  const weights=Array(c.universe).fill(0);let sum=0n;phase='包除';stage='inclusion';
  save('共通部分を数える',c.target==='union'?'空でない集合の選び方（mask = 1, 2, …）を順に見ます。選んだ集合の共通部分の大きさを、奇数個なら足し、偶数個なら引きます。':'mask = 0（何も選ばない＝全体集合）から始め、偶数個なら足し、奇数個なら引きます。',{weights,intersection:[],mask:null,sum,checkpoint:true,...L(1)});
  for(let mask=c.target==='union'?1:0;mask<(1<<c.sets.length);++mask){let bitCount=0;for(let bits=mask;bits;bits&=bits-1)++bitCount;const sign=(bitCount%2===1)===(c.target==='union')?1:-1;
   const intersection=Array.from({length:c.universe},(_,x)=>x).filter(x=>c.sets.every((set,j)=>!(mask>>j&1)||set.includes(x)));
   for(const x of intersection)weights[x]+=sign;sum=reduce(sum+BigInt(sign*intersection.length));terms.push({mask,bitCount,sign,count:intersection.length,contribution:BigInt(sign*intersection.length),sum});
   save(`mask = ${mask}：${sign>0?'足す':'引く'}`,`${bitCount} 個の集合の共通部分は ${intersection.length} 要素。${sign>0?'+':'−'}${intersection.length} で累計は ${sum} です。`,{mask,intersection,weights,sum,sign,...L(bitCount%2?[3,5]:[3,6])});
  }
  phase='完了';stage='done';save('結果','各要素の係数（その要素を何回数えたか）が、求める範囲の要素なら 1、それ以外なら 0 になりました。',{done:true,checkpoint:true,result:String(sum),weights,sum,intersection:[],mask:null,...L(7)});return {config:c,frames};
 }
 const {bound,n,k}=c;
 save('前計算を用意する',`0〜${bound} の表を作ります。法は ${m} です。`,{checkpoint:true});
 if(c.backend==='factorial'){
  stage='factorial';phase='階乗';fact.push(1n%m);invfact.push(...Array(bound+1).fill(null));i=0;save('0! = 1','空の積は 1 です（法 1 では 0）。',{checkpoint:true,...L(1)});
  for(i=1;i<=bound;++i){fact.push(fact[i-1]*BigInt(i)%m);save(`${i}! を作る`,`${fact[i-1]} × ${i} mod ${m} = ${fact[i]}`,L(3));}
  stage='inverse-anchor';phase='逆元';i=bound;const anchor=inverse(fact[bound],m);
  if(anchor===null){if(c.mode!=='factorial')throw new Error(`${bound}! = ${fact[bound]} は mod ${m} で逆元を持ちません。上限か法を変えるか、Pascal の三角形を選んでください（C++ は domain_error を投げます）。`);stage='done';phase='逆元なし';save('階乗だけは使えます',`factorials() は使えますが、${bound}! が mod ${m} で逆元を持たないので、FactorialTable の構築は domain_error で拒否されます。`,{done:true,checkpoint:true,result:String(fact[n]),inverseAvailable:false,...L([4,5])});return {config:c,frames};}
  invfact[bound]=anchor;save('最後の階乗の逆元を 1 回だけ求める',`${fact[bound]} × ${anchor} ≡ 1 (mod ${m})`,{checkpoint:true,...L([4,6])});stage='inverse-factorial';phase='逆階乗';
  for(i=bound;i>0;--i){invfact[i-1]=invfact[i]*BigInt(i)%m;save(`1/${i-1}! を作る`,`1/(${i-1})! = 1/${i}! × ${i} = ${invfact[i]} × ${i} mod ${m} = ${invfact[i-1]}`,L(8));}
 }else{
  stage='pascal';phase='Pascal';for(i=0;i<=bound;++i){const row=Array(i+1).fill(1n%m);for(let j=1;j<i;++j)row[j]=(pascal[i-1][j-1]+pascal[i-1][j])%m;pascal.push(row);save(`Pascal の三角形の ${i} 行目`,'端は 1、内側は C(n−1, k−1) + C(n−1, k)。足し算だけなので、合成数の法でも使えます。',{checkpoint:true});}
 }
 i=null;stage='query';phase='問い合わせ';
 const choose=(top,r)=>{if(top<0||r<0||r>top)return 0n;if(top>bound)throw new Error(`二項係数の n = ${top} が前計算の上限 ${bound} を超えています（C++ は out_of_range を投げます）。`);return c.backend==='pascal'?pascal[top][r]:fact[top]*invfact[r]%m*invfact[top-r]%m;};
 const finish=(value,description)=>{stage='done';phase='完了';save('結果',description,{done:true,checkpoint:true,result:String(value),...L(9)});return {config:c,frames};};
 if(c.mode==='factorial'){selection=[n];return finish(fact[n],`${n}! ≡ ${fact[n]}、1/${n}! ≡ ${invfact[n]} (mod ${m}) です。`);}
 if(c.mode==='catalan'){
  if(n<0)return finish(0n,'n < 0 は 0 です。');if(n>Math.floor(bound/2))throw new Error(`Catalan 数は 2n = ${2*n} まで前計算が必要です（C++ は out_of_range を投げます）。`);
  const all=choose(2*n,n),bad=choose(2*n,n+1);selection=[2*n,n];expression=`C(${2*n},${n}) − C(${2*n},${n+1})`;
  terms.push({label:`全ての並べ方 C(${2*n}, ${n})`,value:all});save('全ての並べ方',`${n} 組の括弧の並べ方は全部で C(${2*n}, ${n}) 通り。mod ${m} で ${all} です。`,{checkpoint:true});terms.push({label:`違反する並べ方 C(${2*n}, ${n+1})`,value:bad});save('違反する並べ方を数える',`閉じ括弧が先に多くなる並べ方は、最初に違反した所までの括弧を反転すると、開き括弧が ${n+1} 個の並べ方 C(${2*n}, ${n+1}) と一対一に対応します。mod ${m} で ${bad} です。`);accumulator=reduce(all-bad);return finish(accumulator,`C_n = C(2n, n) − C(2n, n+1)。n+1 の逆元は使いません。`);
 }
 let top=n,r=k;
 if(c.mode==='multiset'){
  if(n<0||k<0)return finish(0n,'n < 0 か k < 0 は 0 です。');if(!k)return finish(1n%m,'0 個選ぶ方法は 1 通りです（0 種類でも同じ）。');if(!n)return finish(0n,'0 種類から 1 個以上は選べません。');top=n+k-1;
  if(top>bound)throw new Error(`重複組合せは n + k − 1 = ${top} まで前計算が必要です（C++ は out_of_range を投げます）。`);selection=[top,k];expression=`H(${n},${k}) = C(${top},${k})`;save('星と仕切りを並べる',`${k} 個の星と ${n-1} 本の仕切りを並べる ${top} 箇所から、星の位置 ${k} 箇所を選びます。`,{checkpoint:true});
 }
 if(top<0||r<0||r>top)return finish(0n,'n < 0、k < 0、k > n のときは 0 です。');if(top>bound)throw new Error(`n = ${top} が前計算の上限 ${bound} を超えています（C++ は out_of_range を投げます）。`);selection=[top,r];
 expression=c.mode==='permutation'?`P(${top},${r}) = ${top}! / ${top-r}!`:`C(${top},${r}) = ${top}! / (${r}! × ${top-r}!)`;
 if(c.backend==='pascal'){const value=choose(top,r);terms.push({label:`Pascal[${top}][${r}]`,value});save('表から読む',`Pascal の三角形の ${top} 行 ${r} 列目を読みます。`,{checkpoint:true});return finish(value,expression);}
 const factors=[{label:`${top}!`,value:fact[top]},...(c.mode==='permutation'?[]:[{label:`1/${r}!`,value:invfact[r]}]),{label:`1/${top-r}!`,value:invfact[top-r]}];accumulator=1n%m;
 for(const factor of factors){accumulator=accumulator*factor.value%m;terms.push(factor);save(`${factor.label} を掛ける`,`${factor.value} を掛けて mod ${m} をとります。いまの積は ${accumulator} です。`,{checkpoint:terms.length===1});}
 return finish(accumulator,expression);
}
const api={MODES,normalize,defaults,scenario,run,code:CODE};if(typeof module!=='undefined'&&module.exports)module.exports=api;root.CombinatoricsModel=api;
})(typeof globalThis!=='undefined'?globalThis:this);
