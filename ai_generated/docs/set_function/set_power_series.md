---
title: SPSのexp / log / inv
documentation_of: //set_function/set_power_series.hpp
---

# SPSのexp / log / inv

互いに交わらない部分集合の畳み込みを積とする集合冪級数を扱います。

[カテゴリ索引](README.md) / [3.16〜3.20 B項目の一覧](../b_16_20/README.md) / [操作できる図解](../../visualizations/set_function/index.html#set_power_series) / [一次資料と設計判断](../b_16_20/references.md)

## API・使用条件

`sps_inv<Mod>(f)`、`sps_exp<Mod>(f)`、`sps_log<Mod>(f)` → vector<int>。積は部分集合畳み込み（互いに素な集合の積）です。

f の長さは N = 2^n（正の 2 冪）で、違えば invalid_argument（次の条件より先に調べます）。inv は f[∅] ≠ 0、exp は f[∅] = 0、log は f[∅] = 1 が要り、違えば domain_error（法で割った余りで判定）。Mod は素数です（合成数はコンパイルエラー）。入力は法で正規化します。

f = f0 + x_last·f1 と最後の要素で分け、exp の上半分は exp(f0)·f1、log は f1/f0、inv は −f1/f0² です。exp は集合分割の重みの和、log はその逆として定義し、整数での除算を使わないので、標数 ≤ n の小さい素数でも動きます。Σf^k/k! の式は、階乗が可逆な範囲でだけ成り立ちます。

## usage

```cpp
#include <iostream>
#include <vector>
#include "../../set_function/set_power_series.hpp"

int main() {
    auto a = cp::sps_exp(std::vector<int>{0, 2, 3, 5});
    std::cout << a[0] << " " << a[3] << "\n";
}
```

出力:

```text
1 11
```

[コンパイルして動く例](../../examples/set_function/set_power_series_b.cpp)。

## 計算量

O(n² 2^n)時間、O(n 2^n)作業領域。inv/logでは定数回の部分集合積を各分割段で実行します。

## 使用する問題・検証範囲

[Exp of Set Power Series](https://judge.yosupo.jp/problem/exp_of_set_power_series)。

ラベルなし集合分割の全列挙、独立した部分集合積による逆、法2/3と通常法を比較。 `python3 verify/run_b_16_20.py` / `--sanitize`。`python3 verify/run_set_function.py`（`--sanitize` 対応）でも、[素朴な別実装との乱択比較](../../verify/set_function/random_test.cpp)（法2・3・5・7・17・97・998244353・10^9+7、例外の種類も）を debug/release で実行します。使用例とこのusageの一致、単独・重複include、debug/releaseを確認します。オンライン提出・AC、全ジャッジ最大制約での時間内完了は未確認です。
