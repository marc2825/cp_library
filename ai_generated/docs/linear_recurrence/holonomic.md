---
title: Holonomic数列の推定と大きな添字（Q-36）
documentation_of: //linear_recurrence/holonomic.hpp
---

# Holonomic数列の推定と大きな添字（Q-36）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../linear_recurrence/holonomic.hpp) / [操作できる図解](../../visualizations/linear_recurrence/index.html#holonomic)

## API・使用条件

`infer_holonomic<Mod>(samples,order,degree)` → `std::optional<std::vector<std::vector<int>>>`。`holonomic_nth<Mod,Root>(initial,p,index,budget=65536)` → a[index]。

式は `Σ_(j=0..r) p[j](t)·a[t+j] = 0` です（p[j] は昇冪の係数）。

infer_holonomic は、階数 order・次数 degree 以下でこの式を満たす p[0..order] を観測から探します。order = 0、samples.size() < order、または式の数 samples.size() − order が未知数の数 (order+1)(degree+1) − 1 より少ないときは `invalid_argument`。p[order] ≠ 0 の解がなければ `nullopt` です。解が複数あるときは、掃き出しで得た零空間の基底のうち p[order] が 0 でない最初のものを返します（各 p[j] は末尾の 0 を除きます）。有限の観測に合う候補で、無限列で成り立つ証明ではありません。

holonomic_nth は、r = initial.size() 項の初期値とこの式から a[index] を求めます。initial が空か p.size() ≠ r + 1 なら `invalid_argument`、index < r なら initial[index] を返します。t = 0..index − r のどこかで `p[r](t)` ≡ 0 なら `domain_error` です（[p_recursive_prefix](p_recursive.md) と同じ条件）。count = index − r + 1 個の行列の積は多項式行列の block 法で求め、block = max(1, ⌊√(count/D)⌋)（D は行列の要素の最大次数）について block > budget/D、block·D ≥ Mod、block·D + 1 > fps_max_size、count/block > budget、count/block ≥ fps_max_size のどれかなら `length_error` です（分子の行列、分母 `Π p[r](t)` の順に確かめます。D = 0 なら検査せずに繰り返し二乗します）。既定の法・budget = 65536・D = 1 なら count ≤ 約 4.3×10^9 まで動きます。法 17・97 では fps_max_size が 8・16 なので、D = 1 でも count = 48・224 で `length_error` になります（それより小さい count では動きます）。

C++17、namespace `cp`。Mod は 2〜2×10^9 の素数で、holonomic_nth の既定は `Mod=998244353, Root=3`（NTT の素数と原始根）です。入力は法で正規化します。

## 原理・計算量

推定は、未知数 p[j][k]（(order+1)(degree+1) 個）の線形方程式の零空間を掃き出しで求めます。大きな添字は、状態 (a[t], …, a[t+r−1]) を進める r×r の多項式行列 M(t) と分母 `p[r](t)` に分け、Π M(t) を block 個ずつの多項式行列の積と多点評価で求めます。

推定は R×C 行列の掃き出しで O(R·C·min(R, C)) 時間（R = samples.size() − order、C = (order+1)(degree+1)）。大きな添字はおおよそ O(r³·M(√(count·D))·log count) 時間です。ここで M(n) は長さ n の NTT 多項式積の時間です。

## 使用例

[コンパイルして動かすソース](../../examples/linear_recurrence/holonomic.cpp)。

```cpp
#include "linear_recurrence/holonomic.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() {
    std::cout << cp::holonomic_nth({1}, {{-1, -1}, {1}}, 10) << "\n";
}
```

出力:

```text
3628800
```

## 使用する問題・検証範囲

階乗・超幾何型・P-recursive数列。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_linear_recurrence.py`でも、[素朴な別実装との乱択比較](../../verify/linear_recurrence/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類。体の演算だけの関数は法2・3・5・7でも）を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/linear_recurrence/index.html#holonomic)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
