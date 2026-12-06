---
title: 交差サイズ別の集合畳み込み（Q-42）
documentation_of: //set_function/intersection_convolution.hpp
---

# 交差サイズ別の集合畳み込み（Q-42）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../set_function/intersection_convolution.hpp) / [操作できる図解](../../visualizations/set_function/index.html#intersection_convolution)

## API・使用条件

`intersection_size_convolution<Mod>(f, g)` → result[k][S] = Σ_(A∪B=S, |A∩B|=k) f[A]·g[B]（k = 0, …, b の b + 1 行）。k = 0 の行は部分集合畳み込みと同じです。

f と g は同じ長さ N = 2^b（正の 2 冪）。f の長さが 2 冪でなければ、次に g の長さが f と違えば invalid_argument。加算・減算・乗算だけを使うので、Mod は 1〜2·10^9 のどれでもかまいません（合成数・法 1 も可）。

C++17、namespace `cp`。既定は `Mod=998244353`。入力は法で正規化します。

## 原理・計算量

f と g を要素数ごとの層に分けて部分集合ゼータ変換し、層の番号について多項式として掛けます（i + j = k の層の積の和）。メビウス変換すると、和集合が S で |A| + |B| = k の組の和になります。|A∩B| = |A| + |B| − |S| なので、これを k − |S| 行目に置きます。

O(b²2^b) 時間・O(b2^b) 領域。

## 使用例

[コンパイルして動かすソース](../../examples/set_function/intersection_convolution.cpp)。

```cpp
#include "set_function/intersection_convolution.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() {
    auto result = cp::intersection_size_convolution({1, 2, 3, 4}, {1, 1, 1, 1});
    for (const auto &row : result)
        print(row);
}
```

出力:

```text
1 3 4 10
0 2 3 13
0 0 0 4
```

## 使用する問題・検証範囲

重なりを許す集合DP、交差個数制約の計数。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_set_function.py`（`--sanitize` 対応）でも、[素朴な別実装との乱択比較](../../verify/set_function/random_test.cpp)（法1・2・3・4・5・7・12・17・97・10^9・998244353・10^9+7・2·10^9、例外の種類も）を debug/release で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。図解は C++ と同じ手順・同じ例外の条件で小さい入力を追います。図で省いていることは、図解の「図で省略していること」に書いています。
