---
title: 指数型母関数（EGF）の演算
documentation_of: //linear_recurrence/egf.hpp
---

# 指数型母関数（EGF）の演算

EGFの配列をラベル付き個数a_nとして受け取り、階乗で通常係数へ変換して演算します。

[カテゴリ索引](README.md) / [3.16〜3.20 B項目の一覧](../b_16_20/README.md) / [操作できる図解](../../visualizations/linear_recurrence/index.html#egf) / [一次資料と設計判断](../b_16_20/references.md)

## API・使用条件

`egf_to_ordinary<Mod>(a)`、`egf_from_ordinary<Mod>(a)`、`egf_multiply<Mod,Root>(a,b,n)`、`egf_inv/log/exp<Mod,Root>(a,n)`。配列 a は Σ a[k]·x^k/k! を表します（a[k] はラベルつきで大きさ k の数）。

egf_multiply・inv・log・exp は n > fps_max_size なら `length_error` です（n ≤ fps_max_size < Mod なので k! はいつも逆元を持ちます）。a・b は先頭 n 項だけを使い、x^k の係数 a[k]/k! に直して 3.17 の FPS 演算をしてから k! を掛けて戻します。積は c[m] = Σ binom(m,k)·a[k]·b[m−k]。n ≥ 1 のとき、inv は a[0] ≡ 0（空を含む）で、log は a[0] ≢ 1 で、exp は a[0] ≢ 0 で `domain_error`。n = 0 なら空です。egf_to_ordinary・egf_from_ordinary は長さが Mod を超えると `domain_error`。和・差は通常の係数ごとの和・差です。

## usage

```cpp
#include <iostream>
#include <vector>
#include "../../linear_recurrence/egf.hpp"

int main() {
    auto c = cp::egf_multiply(std::vector<int>(5, 1), std::vector<int>(5, 1), 5);
    std::cout << c[4] << "\n";
}
```

出力:

```text
16
```

[コンパイルして動く例](../../examples/linear_recurrence/egf_b.cpp)。

## 計算量

変換O(n+log Mod)、積・inv/log/expはO(M(n)+n+log Mod)時間、O(n)領域。

## 使用する問題・検証範囲

ラベル付き集合の積・集合構成、[Exp of FPS](https://judge.yosupo.jp/problem/exp_of_formal_power_series)の階乗スケール変換。

Pascalの二項係数による直接積、階乗変換とexp/logの往復を比較。 `python3 verify/run_b_16_20.py` / `--sanitize`。使用例とこのusageの一致、単独・重複include、debug/releaseを確認します。オンライン提出・AC、全ジャッジ最大制約での時間内完了は未確認です。`python3 verify/run_linear_recurrence.py`でも、[素朴な別実装との乱択比較](../../verify/linear_recurrence/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類。体の演算だけの関数は法2・3・5・7でも）を debug/release・ASan/UBSan で実行します。
