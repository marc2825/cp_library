---
title: 線形漸化式の連続大量項（Q-39）
documentation_of: //linear_recurrence/recurrence_slice.hpp
---

# 線形漸化式の連続大量項（Q-39）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../linear_recurrence/recurrence_slice.hpp) / [操作できる図解](../../visualizations/linear_recurrence/index.html#recurrence_slice)

## API・使用条件

`linear_recurrence_slice<Mod,Root>(initial,coefficients,start,count)` → a[start], …, a[start+count−1]。

a[t] = Σ_(j=0..d−1) c[j]·a[t−1−j]（t ≥ d）。c[0] が直前の項に掛かる係数で、[kitamasa](kitamasa.md) と同じ向きです。initial と coefficients は同じ長さ d ≥ 1 で、違えば `invalid_argument`。count = 0 なら空を返します（容量は確かめません）。start + count − 1 が uint64 を超えるとき、または max(count, d + 1) > fps_max_size のときは `length_error`。c[d−1] = 0 でも使えます。

C++17、namespace `cp`。既定は `Mod=998244353, Root=3`（NTT の素数と原始根）。start は uint64 です。入力は法で正規化します。

## 原理・計算量

Kitamasa で一度だけ開始位置へ移り（X^start を特性多項式で割った余りが、初期値に掛ける重み）、先頭 min(d, count) 項は重みに X を掛けて並べます。残りは、a[start..] の母関数 P/Q（Q = 1 − c[0]x − … − c[d−1]x^d、P = 先頭 d 項·Q mod x^d）を fps_inv で展開します。

O(d² log(start+1) + d² + M(d+count)) 時間・O(d+count) 領域。ここで M(n) は長さ n の NTT 多項式積の時間です。

## 使用例

[コンパイルして動かすソース](../../examples/linear_recurrence/recurrence_slice.cpp)。

```cpp
#include "linear_recurrence/recurrence_slice.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() { print(cp::linear_recurrence_slice({0, 1}, {1, 1}, 10, 6)); }
```

出力:

```text
55 89 144 233 377 610
```

## 使用する問題・検証範囲

巨大な開始位置からの漸化式区間出力。[Consecutive Terms of Linear Recurrent Sequence](https://judge.yosupo.jp/problem/consecutive_terms_of_linear_recurrent_sequence)（d が小さいとき。Kitamasa が O(d² log start) なので、d = 10^5 の制約には遅すぎます）。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_linear_recurrence.py`でも、[素朴な別実装との乱択比較](../../verify/linear_recurrence/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類。体の演算だけの関数は法2・3・5・7でも）を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/linear_recurrence/index.html#recurrence_slice)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
