---
title: Cartesian Tree
documentation_of: //static_query/cartesian_tree.hpp
---

# Cartesian Tree

数列から、通りがけ順（左の子 → 自分 → 右の子）に並べると添字の順 0, 1, …, N−1 になり、親の値が子の値以下になる二分木を O(N) で作ります。区間 [l, r) の最小値の位置は、l と r−1 の木の上での LCA です。「各要素が最小値になる区間」「最大長方形」など、最小値で区間を分割していく問題を木の問題に置き換えるときに使います。

[カテゴリ索引](README.md) / [実装](../../static_query/cartesian_tree.hpp) / [参考資料](references.md) / [図解：単調スタック（構築に使う手順）](../../visualizations/static_query/index.html#stack)

## usage

```cpp
#include <iostream>
#include <vector>
#include "static_query/cartesian_tree.hpp"
int main() {
    std::vector<int> a{3, 1, 4, 1, 5, 9, 2, 6};
    cp::CartesianTree<int> tree(a); // 最小値が根。同じ値は最左が上
    std::cout << tree.root << '\n';
    for (int v = 0; v < tree.size(); ++v) std::cout << tree.parent[v] << ' ';
    std::cout << '\n';
    cp::CartesianTree<int> rightmost(a, cp::CartesianTreeTieBreak::rightmost);
    cp::MaxCartesianTree<int> max_tree(a); // 最大値が根
    std::cout << rightmost.root << ' ' << max_tree.root << '\n';
}
```

出力:

```text
1
1 -1 3 1 6 4 3 6 
3 5
```

[動く使用例](../../examples/static_query/cartesian_tree.cpp)。リポジトリのルートを include パスに指定します。

## API・使用条件

| API / フィールド | 意味 |
|---|---|
| `CartesianTree<T, Compare=std::less<T>>(values, tie_break=leftmost)` | `values` から作る。`Compare(a, b)` が真なら a のほうが根に近い（既定は最小値が根） |
| `CartesianTree<T, Compare>(values, compare, tie_break=leftmost)` | 状態を持つ比較器を渡す |
| `MinCartesianTree<T>` / `MaxCartesianTree<T>` | `Compare` が `std::less<T>` / `std::greater<T>` の別名 |
| `root` | 根の添字。空列なら `-1` |
| `parent[v]` / `left[v]` / `right[v]` | 親・左の子・右の子の添字。無ければ `-1` |
| `parent_or_self(v)` | 根なら v 自身、それ以外は親（Library Checker の出力形式） |
| `build(values)` | 同じ比較器と tie break で作り直す |
| `size()` / `empty()` / `tie_break()` | 頂点数 / 空かどうか / 同順位の扱い |

- `tie_break` は同じ値（`!Compare(a,b) && !Compare(b,a)`）の扱いです。`leftmost` なら各区間で同順位のうち最も左、`rightmost` なら最も右の要素が上になります。
- `Compare` は strict weak ordering であること。`operator==` は使いません。
- 値そのものは保存しません。木の形（添字）だけを持ちます。
- 頂点は 0 始まり。要素数が `int` の上限を超えると `length_error` を投げます。

旧パス `data_structure/cartesian_tree.hpp` は、このヘッダを読み込んで同じ名前をグローバル名前空間にも置きます。

## 原理・計算量・注意点

時間 O(N)、空間 O(N)。比較は高々 4N 回です。

添字の順に要素を加え、根から右端までの経路をスタックで持ちます。新しい要素より優先度が低い要素をスタックから取り除き、最後に取り除いた要素を新しい要素の左の子、スタックに残った最後の要素の右の子に新しい要素を付けます。各要素は 1 回ずつ積まれて高々 1 回取り除かれるので O(N) です。再帰は使わないので、単調な列（深さ N の木）でもスタックあふれは起きません。

## 使用する問題・検証

[Cartesian Tree](https://judge.yosupo.jp/problem/cartesian_tree)（`parent_or_self` をそのまま出力）。

[検証入口](../../verify/run_static_query.py) で、同じ値を多く含む 12 要素以下のランダムな列について、最小・最大・状態を持つ比較器、2 種類の tie break のそれぞれで、区間ごとに根を選ぶ再帰的な定義（素朴解）と親・左右の子が一致することを確認しています。比較の回数、空列・1 要素、自分の配列を入力にした作り直し、20 万要素の単調な列、旧パスの名前も確認します。**オンライン AC は未確認**です。
