"use strict";
const assert = require("node:assert/strict");
const model = require("../../visualizations/union_find/union_find_model.js");
let seed = 3206;
const random = n => { seed = (Math.imul(seed,1664525)+1013904223) >>> 0; return seed%n; };
function difference(edges,u,v) {
  const values = Array(edges.length).fill(null), todo = [u]; values[u] = 0;
  for (let i=0; i<todo.length; ++i) for (const [to,w] of edges[todo[i]]) {
    if (values[to] !== null) continue;
    values[to] = values[todo[i]]+w; todo.push(to);
  }
  return values[v];
}
function invariant(state) {
  const counts = Array(state.parent.length).fill(0);
  for (let v=0; v<state.parent.length; ++v) {
    let root=v, depth=0;
    while (state.parent[root] !== -1) { root=state.parent[root]; assert(++depth<=state.parent.length); }
    ++counts[root];
  }
  assert.equal(counts.filter(n=>n>0).length,state.count);
  counts.forEach((n,v)=>{ if (n) { assert.equal(state.size[v],n); assert.equal(state.weight[v],0); } });
}
for (const weighted of [false,true]) for (let trial=0; trial<150; ++trial) {
  const n=2+random(11), edges=Array.from({length:n},()=>[]);
  let state=model.initial(n,weighted);
  for (let step=0; step<100; ++step) {
    const u=random(n),v=random(n),known=difference(edges,u,v),kind=["merge","merge","leader","diff"][random(4)];
    let w=weighted ? random(41)-20 : 0;
    if (known !== null && random(3)===0) w=known;
    const before=JSON.stringify(state), result=model.trace(state,{kind,u,v,w});
    assert.equal(JSON.stringify(state),before,"history snapshots must not be mutated");
    if (kind==="merge") {
      const expected=known===null ? "Merged" : known===w ? "AlreadyConsistent" : "Contradiction";
      assert.equal(result.result,expected);
      if (known===null) { edges[u].push([v,w]); edges[v].push([u,-w]); }
    } else if (kind==="diff") assert.equal(result.result,known);
    result.frames.forEach(frame=>invariant(frame.state));
    state=result.state;
    for (let a=0; a<n; ++a) for (let b=0; b<n; ++b) {
      const x=model.inspect(state,a),y=model.inspect(state,b), expected=difference(edges,a,b);
      assert.equal(x.root===y.root ? y.potential-x.potential : null,expected);
    }
  }
}
// same・size・potential は C++ の same・size・potential と同じ値を返し、状態を壊さない。
for (const weighted of [false,true]) for (let trial=0; trial<60; ++trial) {
  const n=2+random(11), edges=Array.from({length:n},()=>[]);
  let state=model.initial(n,weighted);
  for (let step=0; step<60; ++step) {
    const u=random(n), v=random(n), kind=["merge","same","size","potential"][random(4)];
    const w=weighted ? random(41)-20 : 0, known=difference(edges,u,v);
    const result=model.trace(state,{kind,u,v,w});
    result.frames.forEach(frame=>invariant(frame.state));
    if (kind==="merge" && known===null) { edges[u].push([v,w]); edges[v].push([u,-w]); }
    if (kind==="same") assert.equal(result.result,known!==null);
    if (kind==="size") assert.equal(result.result,edges.map((_,x)=>difference(edges,u,x)).filter(x=>x!==null).length);
    if (kind==="potential") {
      const root=model.inspect(result.state,u).root;
      assert.equal(result.result,difference(edges,root,u));
      assert.equal(result.state.parent[u]===-1 || result.state.parent[u]===root,true,"potential compresses the path");
    }
    state=result.state;
  }
}
// 範囲外の頂点・未知の kind・整数でない差分は例外（以前は範囲外の頂点で親をたどり続けて止まらなかった）
for (const weighted of [false, true]) {
  const state = model.initial(4, weighted);
  for (const operation of [{kind: "leader", u: 4}, {kind: "same", u: 0, v: -1}, {kind: "merge", u: 0, v: 1.5, w: 0}, {kind: "size", u: "0"}, {kind: "unite", u: 0, v: 1}, null]) {
    assert.throws(() => model.trace(state, operation), Error, JSON.stringify(operation));
  }
}
assert.throws(() => model.trace(model.initial(3, true), {kind: "merge", u: 0, v: 1, w: 0.5}), Error);
assert.equal(model.trace(model.initial(3, false), {kind: "merge", u: 0, v: 1}).result, "Merged");
// 擬似コードの行：図の操作にある kind では、どの手順も擬似コードの行を指し、塗らない行（関数の見出しと merge の leader の呼び出し）以外はどれも一度は塗られる。
// 呼び出し中の経路は leader の中の手順にだけ付き、外側の操作から始まる
const unused = {plain: [1, 6, 7], weighted: [1, 6, 7]};
for (const [weighted, listing, kinds] of [[false, "plain", ["merge", "leader", "same", "size"]], [true, "weighted", ["merge", "leader", "same", "size", "diff", "potential"]]]) {
  const code = model.code[listing], hit = new Set();
  assert.ok(code.length >= 10 && code.length <= 15, `${listing}: pseudo-code has ${code.length} lines`);
  for (let trial = 0; trial < 60; ++trial) {
    const n = 2 + random(11);
    let state = model.initial(n, weighted);
    for (let step = 0; step < 40; ++step) {
      const u = random(n), v = random(n), kind = kinds[random(kinds.length)], w = weighted ? random(9) - 4 : 0;
      const result = model.trace(state, {kind, u, v, w});
      for (const frame of result.frames) {
        for (const line of [].concat(frame.line)) {
          assert.ok(Number.isInteger(line) && line >= 1 && line <= code.length, `${listing} ${kind}: line ${frame.line} for "${frame.title}"`);
          hit.add(line);
        }
        const inside = /親をたどる|代表元は|経路を圧縮/.test(frame.title);
        assert.equal(Boolean(frame.calls), inside, `${listing} ${kind}: calls "${frame.calls}" for "${frame.title}"`);
        if (inside) assert.ok(frame.calls.startsWith(`${kind}(${u}`), frame.calls);
      }
      state = result.state;
    }
  }
  const missing = code.map((_, i) => i + 1).filter(line => !hit.has(line) && !unused[listing].includes(line));
  assert.deepEqual(missing, [], `${listing}: lines never highlighted`);
  assert.deepEqual(unused[listing].filter(line => hit.has(line)), [], `${listing}: header lines highlighted`);
}
{ // 重み付きの leader(3)：3 → 2 → 1 → 0 と親をたどると、根で leader(3) → leader(2) → leader(1) → leader(0)
  let state = model.initial(4, true);
  for (const [u, v] of [[1, 0], [2, 1], [3, 2]]) { state.parent[u] = v; state.size[0] += 1; state.count -= 1; }
  state.size[1] = state.size[2] = state.size[3] = 1;
  const frames = model.trace(state, {kind: "leader", u: 3}).frames;
  const root = frames.find(f => f.title === "代表元は 0");
  assert.equal(root.calls, "leader(3) → leader(2) → leader(1) → leader(0)");
  assert.equal(root.line, 2);
  // 1 は根の直下なのでつなぎ直さない。2 は leader(2) の中、3 は leader(3) の中でつなぎ直す
  assert.deepEqual(frames.filter(f => /経路を圧縮/.test(f.title)).map(f => [f.title, f.calls, f.line]), [["頂点 2 の経路を圧縮", "leader(3) → leader(2)", 4], ["頂点 3 の経路を圧縮", "leader(3)", 4]]);
}
console.log("visualization model: 300 random sequences, 30000 operations, every frame checked; same/size/potential: 120 sequences; invalid input rejected; pseudo-code lines and call paths checked");
