---
title: 有理型母関数
documentation_of: //linear_recurrence/rational_generating_function.hpp
---

# 有理型母関数

x=0で正則な有理式を約分し、足し算・掛け算・prefix・遠い係数抽出を提供します。

[カテゴリ索引](README.md) / [3.16〜3.20 B項目の一覧](../b_16_20/README.md) / [操作できる図解](../../visualizations/linear_recurrence/index.html#rational_generating_function) / [一次資料と設計判断](../b_16_20/references.md)

## API・使用条件

`RationalGeneratingFunction<Mod,Root>(P={},Q={1})`、`numerator()`、`denominator()`、`prefix(n)`、`coefficient(uint64 index)`、`operator+/*`。

Q（末尾 0 を除く）が空か Q[0] ≡ 0 なら `domain_error`。P・Q の gcd で約分し、分母の定数項を 1 にそろえます（零式は 0/1）。約分の gcd は、末尾 0 を除いた P・Q の長さがどちらも fps_max_size 以下でないと `length_error` です。+・* は約分前の分子・分母（a.P·b.Q + b.P·a.Q と a.Q·b.Q、または a.P·b.P と a.Q·b.Q）を作ってから約分するので、それらの長さにも同じ条件がかかります。prefix(n) は n > fps_max_size で `length_error`。coefficient(index) は Bostan–Mori で、index は uint64 です。x = 0 に極がある式（Laurent 級数）は扱いません。

## usage

```cpp
#include <iostream>
#include <vector>
#include "../../linear_recurrence/rational_generating_function.hpp"

int main() {
    cp::RationalGeneratingFunction<> a({1}, {1, -1, -1});
    std::cout << a.coefficient(6) << "\n";
}
```

出力:

```text
13
```

[コンパイルして動く例](../../examples/linear_recurrence/rational_generating_function_b.cpp)。

## 計算量

構築はEuclid法で最悪O(D M(D))、prefixはO(M(n))、遠い係数はO(M(D) log(index+1))。加算・乗算は積と再約分の費用。保存O(D)。

## 使用する問題・検証範囲

[K-th Term of Linearly Recurrent Sequence](https://judge.yosupo.jp/problem/kth_term_of_linearly_recurrent_sequence)。

直接prefix漸化式、和・積、全初期係数とBostan–Moriを比較。 `python3 verify/run_b_16_20.py` / `--sanitize`。使用例とこのusageの一致、単独・重複include、debug/releaseを確認します。オンライン提出・AC、全ジャッジ最大制約での時間内完了は未確認です。`python3 verify/run_linear_recurrence.py`でも、[素朴な別実装との乱択比較](../../verify/linear_recurrence/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類。体の演算だけの関数は法2・3・5・7でも）を debug/release・ASan/UBSan で実行します。
