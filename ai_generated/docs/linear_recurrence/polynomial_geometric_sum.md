---
title: 等比数列の多項式重み付き和
documentation_of: //linear_recurrence/polynomial_geometric_sum.hpp
---

# 等比数列の多項式重み付き和

Σ_(k=0..count-1) polynomial(k)*ratio^kを巨大なcountでも計算します。

[カテゴリ索引](README.md) / [3.16〜3.20 B項目の一覧](../b_16_20/README.md) / [操作できる図解](../../visualizations/linear_recurrence/index.html#polynomial_geometric_sum) / [一次資料と設計判断](../b_16_20/references.md)

## API・使用条件

`polynomial_geometric_sum<Mod,Root>(polynomial,ratio,uint64 count)` → Σ_(k=0..count−1) P(k)·ratio^k。P は昇冪の係数です。

count = 0 か、P が空・零多項式なら 0（容量は確かめません）。P の次数を d（末尾 0 を除いた長さ − 1）として、d + 3 > fps_max_size なら `length_error`（法 17 では d ≤ 5、法 97 では d ≤ 13 まで）。ratio は int で、法で正規化します。0^0 = 1 とするので、ratio = 0 なら P(0) です。count は uint64 の最大値まで使えます。重み列 P(k)·r^k は (1 − rx)^(d+1) を掛けると多項式になり、さらに (1 − x) で割ると和の列になります。

## usage

```cpp
#include <iostream>
#include <vector>
#include "../../linear_recurrence/polynomial_geometric_sum.hpp"

int main() {
    std::cout << cp::polynomial_geometric_sum(std::vector<int>{0, 1}, 2, 4) << "\n";
}
```

出力:

```text
34
```

[コンパイルして動く例](../../examples/linear_recurrence/polynomial_geometric_sum_b.cpp)。

## 計算量

次数dとしてO(d²+M(d+1)log(count+1))時間、O(d+1)領域。

## 使用する問題・検証範囲

幾何級数・べき和・重み付き線形漸化式のprefix。[Sum of Exponential Times Polynomial](https://judge.yosupo.jp/problem/sum_of_exponential_times_polynomial)（d が小さいとき。O(d²) なので、d = 10^7 の制約には遅すぎます）。

直接有限和、ratio=0/1、uint64最大値、小さい法を比較。 `python3 verify/run_b_16_20.py` / `--sanitize`。使用例とこのusageの一致、単独・重複include、debug/releaseを確認します。オンライン提出・AC、全ジャッジ最大制約での時間内完了は未確認です。`python3 verify/run_linear_recurrence.py`でも、[素朴な別実装との乱択比較](../../verify/linear_recurrence/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類。体の演算だけの関数は法2・3・5・7でも）を debug/release・ASan/UBSan で実行します。
