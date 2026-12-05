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
console.log("visualization model: 300 random sequences, 30000 operations, every frame checked; same/size/potential: 120 sequences; invalid input rejected");
