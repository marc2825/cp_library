---
title: 線形漸化式の推定と第N項
documentation_of: //linear_recurrence/infer_nth.hpp
---

# 線形漸化式の推定と第N項

既存のBMによる推定とKitamasaによる延長の公開APIを共有します。

[カテゴリ索引](README.md) / [3.16〜3.20 B項目の一覧](../b_16_20/README.md) / [操作できる図解](../../visualizations/linear_recurrence/index.html#infer_nth) / [一次資料と設計判断](../b_16_20/references.md)

## API・使用条件

`linear_recurrence_from_prefix<Mod>(samples,uint64 n)` → 観測を延長した a[n]。Mod は 2〜2×10^9 の素数（static_assert）。係数 c[0] が直前の項に掛かります。

[Berlekamp–Massey](berlekamp_massey.md) で最短の式を求め、[Kitamasa](kitamasa.md) で延長します。n < samples.size() なら観測そのもの（法で正規化）を返し、空・全 0 の観測は零列として延長します。真の列が次数 d 以下の線形漸化式を持つなら、2d 項の観測で復元できます。有限の観測だけでは未知の将来は保証しません。例外は投げません。

## usage

```cpp
#include <iostream>
#include <vector>
#include "../../linear_recurrence/infer_nth.hpp"

int main() {
    std::cout << cp::linear_recurrence_from_prefix(std::vector<int>{0, 1, 1, 2, 3, 5, 8, 13}, 20) << "\n";
}
```

出力:

```text
6765
```

[コンパイルして動く例](../../examples/linear_recurrence/infer_nth_b.cpp)。

## 計算量

観測S個でO(S²+S log Mod)、推定次数dで延長O(d² log(n+1))時間、O(S+d)領域。

## 使用する問題・検証範囲

[Find Linear Recurrence](https://judge.yosupo.jp/problem/find_linear_recurrence)、[K-th Term of Linear Recurrence](https://judge.yosupo.jp/problem/kth_term_of_linearly_recurrent_sequence)。

既存漸化式の逐次生成、BMとKitamasaの既存比較を共有。 `python3 verify/run_b_16_20.py` / `--sanitize`。使用例とこのusageの一致、単独・重複include、debug/releaseを確認します。オンライン提出・AC、全ジャッジ最大制約での時間内完了は未確認です。`python3 verify/run_linear_recurrence.py`でも、[素朴な別実装との乱択比較](../../verify/linear_recurrence/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類。体の演算だけの関数は法2・3・5・7でも）を debug/release・ASan/UBSan で実行します。
