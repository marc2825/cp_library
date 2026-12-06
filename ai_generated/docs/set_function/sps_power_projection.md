---
title: SPS Power Projection（Q-40）
documentation_of: //set_function/sps_power_projection.hpp
---

# SPS Power Projection（Q-40）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../set_function/sps_power_projection.hpp) / [操作できる図解](../../visualizations/set_function/index.html#sps_power_projection)

## API・使用条件

`sps_power_projection<Mod>(weights, f, count)` → result[k] = Σ_S weights[S]·(f^k)[S]（k = 0, …, count − 1）。f^k は部分集合畳み込み（互いに素な集合の積）での k 乗で、f^0 は空集合だけが 1 の表です。

weights と f は同じ長さ N = 2^b（正の 2 冪）。f の長さが 2 冪でなければ、次に weights の長さが f と違えば invalid_argument（この順に調べます）。count = 0 なら空を返します。f[∅] ≠ 0 でも使えます。除算を使わないので、小さい素数の法でも動きます。Mod は素数です（合成数はコンパイルエラー。部分集合畳み込みに素数体の型を使うため）。

C++17、namespace `cp`。既定は `Mod=998244353`。入力は法で正規化します。

## 原理・計算量

f = c + N（c = f[∅]、N は空集合の係数を 0 にした残り）と分けると、N^(b+1) = 0 なので f^k = Σ_(j≤b) C(k,j)·c^(k−j)·N^j です。先に moments[j] = Σ_S weights[S]·(N^j)[S]（j ≤ min(b, count − 1)）を部分集合畳み込みで求め、係数 C(k,j)·c^(k−j) の行は k ごとに (c + y) を掛けて更新します（二項係数で割りません）。

O(b³2^b + b·count) 時間・O(b2^b + count) 領域。

## 使用例

[コンパイルして動かすソース](../../examples/set_function/sps_power_projection.cpp)。

```cpp
#include "set_function/sps_power_projection.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() { print(cp::sps_power_projection({1, 1, 1, 1}, {0, 2, 3, 4}, 5)); }
```

出力:

```text
1 9 12 0 0
```

## 使用する問題・検証範囲

[Power Projection of Set Power Series](https://judge.yosupo.jp/problem/power_projection_of_set_power_series)。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_set_function.py`（`--sanitize` 対応）でも、[素朴な別実装との乱択比較](../../verify/set_function/random_test.cpp)（法2・3・5・7・17・97・998244353・10^9+7、例外の種類も）を debug/release で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。図解は C++ と同じ手順・同じ例外の条件で小さい入力を追います。図で省いていることは、図解の「図で省略していること」に書いています。
