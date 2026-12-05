// 描画から独立した教材用モデル。ブラウザと Node.js の両方で検証する。
// operation.kind: merge（u, v, w）・leader・size・potential（u）・same・diff（u, v）。範囲外の頂点や未知の kind は例外にする。
(function (root) {
  "use strict";
  const KINDS = new Set(["merge", "leader", "size", "potential", "same", "diff"]);
  const signed = x => (x < 0 ? `(${x})` : String(x));
  const copy = state => ({ ...state, parent: [...state.parent], size: [...state.size], weight: [...state.weight] });
  function initial(n, weighted) {
    return { parent: Array(n).fill(-1), size: Array(n).fill(1), weight: Array(n).fill(0), count: n, weighted };
  }
  function inspect(state, v) {
    let potential = 0;
    while (state.parent[v] !== -1) { potential += state.weight[v]; v = state.parent[v]; }
    return { root: v, potential, size: state.size[v] };
  }
  function trace(base, operation) {
    if (!operation || !KINDS.has(operation.kind)) throw new Error(`未知の操作「${operation && operation.kind}」です。`);
    const n = base.parent.length, single = ["leader", "size", "potential"].includes(operation.kind);
    for (const x of single ? [operation.u] : [operation.u, operation.v]) {
      if (!Number.isInteger(x) || x < 0 || x >= n) throw new Error(`頂点は 0〜${n - 1} の整数にしてください。`);
    }
    if (operation.kind === "merge" && base.weighted && !Number.isSafeInteger(operation.w)) throw new Error("差分 w は整数にしてください。");
    const state = copy(base), frames = [];
    const emit = (title, description, nodes = [], edges = [], tone = "normal") => {
      frames.push({ state: copy(state), title, description, nodes, edges, tone });
    };
    function find(v) {
      const path = [v];
      let current = v;
      while (state.parent[current] !== -1) {
        const next = state.parent[current];
        emit(`頂点 ${current} の親をたどる`, `${current} → ${next}。代表元に到達するまで親ポインタをたどります。`, [current, next], [current]);
        current = next; path.push(current);
      }
      emit(`代表元は ${current}`, `頂点 ${v} は代表元 ${current} の成分に属します。`, path);
      for (let i = path.length - 2; i >= 0; --i) {
        const node = path[i], old = state.parent[node];
        if (old === current) continue;
        const before = state.weight[node];
        state.weight[node] += state.weight[old]; state.parent[node] = current;
        emit(`頂点 ${node} の経路を圧縮`, state.weighted
          ? `親を ${old} から ${current} へ変更。差分も ${before} + ${signed(state.weight[old])} = ${state.weight[node]} に更新します。`
          : `親を ${old} から代表元 ${current} へ直接つなぎ直します。成分サイズと成分数は変わりません。`, [node, old, current], [node]);
      }
      return current;
    }
    const { u, v, kind } = operation;
    let result;
    if (kind === "leader") {
      result = find(u);
      emit(`leader(${u}) = ${result}`, `この成分のサイズは ${state.size[result]}、成分数は ${state.count} です。`, [u, result]);
    } else if (kind === "size") {
      const root = find(u);
      result = state.size[root];
      emit(`size(${u}) = ${result}`, `代表元 ${root} が成分のサイズ ${result} を持ちます。根以外のサイズは使いません。`, [u, root]);
    } else if (kind === "potential") {
      const root = find(u);
      result = state.weight[u];
      emit(`potential(${u}) = ${result}`, u === root ? `頂点 ${u} は代表元なので 0 です。`
        : `経路圧縮のあと、頂点 ${u} の親は代表元 ${root} です。親への差分 ${result} が、代表元を 0 とした相対値です。併合で代表元が変わると、この値も変わります。`, [u, root]);
    } else if (kind === "same") {
      const a = find(u), b = find(v);
      result = a === b;
      emit(`same(${u}, ${v}) = ${result}`, result ? `どちらも代表元 ${a} の成分です。` : `代表元が ${a} と ${b} で異なるので、別の成分です。`, [u, v, a, b]);
    } else {
      let a = find(u), b = find(v);
      if (kind === "diff") {
        result = a === b ? state.weight[v] - state.weight[u] : null;
        emit(result === null ? "差分はまだ分かりません" : `diff(${u}, ${v}) = ${result}`,
          result === null ? "別の成分に属するため、2頂点の相対的な位置は決まっていません。C++ 版では nullopt を返します。"
            : `p[${v}] − p[${u}] = ${state.weight[v]} − ${signed(state.weight[u])} = ${result}。`, [u, v]);
      } else if (a === b) {
        const known = state.weight[v] - state.weight[u];
        const valid = !state.weighted || known === operation.w;
        result = valid ? "AlreadyConsistent" : "Contradiction";
        emit(valid ? "既に同じ成分です" : "矛盾する制約を拒否します",
          !state.weighted ? "新しい併合は起きません。merge は false、成分数は変わりません。"
            : valid ? `p[${v}] − p[${u}] = ${known} と指定した w = ${operation.w} は一致します。AlreadyConsistent を返します。`
              : `p[${v}] − p[${u}] = ${known} と w = ${operation.w} は異なります。Contradiction を返し、以前の差分関係を保持します。`, [u, v], [], valid ? "normal" : "danger");
      } else {
        let shift = state.weighted ? state.weight[u] + operation.w - state.weight[v] : 0;
        emit("2つの成分を比較します", state.weighted
          ? `根 a = ${a}, b = ${b}。U = p[${u}] − p[${a}] = ${state.weight[u]}、V = p[${v}] − p[${b}] = ${state.weight[v]}（どちらも根からの相対値）。\np[b] − p[a] = U + w − V = ${state.weight[u]} + ${signed(operation.w)} − ${signed(state.weight[v])} = ${shift}。`
          : `代表元 ${a} のサイズは ${state.size[a]}、代表元 ${b} のサイズは ${state.size[b]} です。`, [a, b]);
        if (state.size[a] < state.size[b]) {
          [a, b] = [b, a]; shift = shift === 0 ? 0 : -shift;
          emit("小さい成分を下につなぐため、向きを入れ替える", state.weighted
            ? `根 ${b} を根 ${a} の下につなぎます。向きが逆になるので、根間の差分も符号を反転して ${shift} にします。`
            : `根 ${b} を、より大きい成分の根 ${a} の下につなぎます。`, [a, b]);
        }
        state.parent[b] = a; state.weight[b] = shift; state.size[a] += state.size[b]; --state.count;
        result = "Merged";
        emit("併合が完了しました", `根 ${b} の親は ${a} になりました。成分サイズは ${state.size[a]}、成分数は ${state.count} です。`, [a, b], [b]);
      }
    }
    return { frames, state: copy(state), result };
  }
  const api = { initial, inspect, trace };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.UnionFindModel = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
