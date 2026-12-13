---
title: P-recursive数列
documentation_of: //linear_recurrence/p_recursive.hpp
---

# P-recursive数列

多項式係数を持つ既知の線形漸化式からprefixを逐次生成します。

[カテゴリ索引](README.md) / [3.16〜3.20 B項目の一覧](../b_16_20/README.md) / [操作できる図解](../../visualizations/linear_recurrence/index.html#p_recursive) / [一次資料と設計判断](../b_16_20/references.md)

## API・使用条件

`p_recursive_prefix<Mod>(initial,p,count)` → 先頭 count 項。式は `Σ_(j=0..r) p[j](t)·a[t+j] = 0`、p[j] は昇冪の係数、r = p.size() − 1 ≥ 1、initial は r 項です。

Mod は 2〜2×10^9 の素数（static_assert）。p.size() < 2 か initial.size() ≠ p.size() − 1 なら `invalid_argument`。t = 0, 1, … の各ステップで `p[r](t)` ≡ 0 になれば `domain_error` です（その先を割り出せません。非一意や矛盾は判定しません）。count が r 未満なら initial の先頭 count 項を返します。大きな添字は [holonomic_nth](holonomic.md)、観測からの式の推定は [infer_holonomic](holonomic.md) を使います。

## usage

```cpp
#include <iostream>
#include <vector>
#include "../../linear_recurrence/p_recursive.hpp"

int main() {
    auto a = cp::p_recursive_prefix(std::vector<int>{1}, std::vector<std::vector<int>>{{-1, -1}, {1}}, 6);
    std::cout << a[5] << "\n";
}
```

出力:

```text
120
```

[コンパイルして動く例](../../examples/linear_recurrence/p_recursive_b.cpp)。

## 計算量

生成N項、各pの長さの和DとしてO(N(D+r+log Mod))時間、出力を含むO(N)追加領域。

## 使用する問題・検証範囲

階乗、Catalan数、超幾何型の係数漸化式。

階乗と直接逐次計算、小さい法で先頭係数が消える条件を検証。 `python3 verify/run_b_16_20.py` / `--sanitize`。使用例とこのusageの一致、単独・重複include、debug/releaseを確認します。オンライン提出・AC、全ジャッジ最大制約での時間内完了は未確認です。`python3 verify/run_linear_recurrence.py`でも、[素朴な別実装との乱択比較](../../verify/linear_recurrence/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類。体の演算だけの関数は法2・3・5・7でも）を debug/release・ASan/UBSan で実行します。
