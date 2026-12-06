---
title: SET・SEQ・CYCの母関数合成（Q-38）
documentation_of: //linear_recurrence/combinatorial_composition.hpp
---

# SET・SEQ・CYCの母関数合成（Q-38）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../linear_recurrence/combinatorial_composition.hpp) / [操作できる図解](../../visualizations/linear_recurrence/index.html#combinatorial_composition)

## API・使用条件

`labelled_generating_function_compose<Mod,Root>(f,n,LabelledConstruction::{set,sequence,cycle})` → 長さ n の FPS（x^k の係数。大きさ k の構造の数は k! を掛けた値です）。

f はラベルつきの成分の EGF を x^k の係数（数/k!）で持ったもので、f[0] = 0（空の成分がない）が必要です。f[0] ≢ 0 なら `domain_error`（ほかの検査より先、n = 0 でも）。n > fps_max_size なら `length_error` です（先頭 n 項を取り出す前に確かめます）。n = 0 なら空。set・sequence・cycle 以外の値は、n ≥ 1 のとき `invalid_argument`。ラベルなしの SET（Euler 変換）とは別物です。

C++17、namespace `cp`。既定は `Mod=998244353, Root=3`（NTT の素数と原始根）。結果はちょうど n 項です。

## 原理・計算量

SET = exp(f)、SEQ = 1/(1 − f)、CYC = −log(1 − f) を、3.17 の fps_exp・fps_inv・fps_log で計算します。

O(M(n)) 時間・O(n) 領域。ここで M(n) は長さ n の NTT 多項式積の時間です。

## 使用例

[コンパイルして動かすソース](../../examples/linear_recurrence/combinatorial_composition.cpp)。

```cpp
#include "linear_recurrence/combinatorial_composition.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() { print(cp::labelled_generating_function_compose({0, 1}, 5, cp::LabelledConstruction::sequence)); }
```

出力:

```text
1 1 1 1 1
```

## 使用する問題・検証範囲

集合・順序列・巡回列からなるラベル付き構造の計数。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_linear_recurrence.py`でも、[素朴な別実装との乱択比較](../../verify/linear_recurrence/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類。体の演算だけの関数は法2・3・5・7でも）を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/linear_recurrence/index.html#combinatorial_composition)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
