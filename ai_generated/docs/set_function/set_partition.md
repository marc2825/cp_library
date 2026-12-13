---
title: 集合分割DP
documentation_of: //set_function/set_partition.hpp
---

# 集合分割DP

各非空ブロックの重みの積を、全てのラベルなし集合分割にわたって足します。

[カテゴリ索引](README.md) / [3.16〜3.20 B項目の一覧](../b_16_20/README.md) / [操作できる図解](../../visualizations/set_function/index.html#set_partition) / [一次資料と設計判断](../b_16_20/references.md)

## API・使用条件

`set_partition_sum<Mod>(weights)` → 各集合 S について、S の集合分割すべての「ブロックの重みの積」の和。`set_partition_by_blocks<Mod>(weights)` → 同じ和をブロック数ごとに分けた [ブロック数][集合]（n + 1 行）。weights[∅] は使いません。空集合の分割は 0 ブロックの 1 通りです。

weights の長さは N = 2^n（正の 2 冪）で、違えば invalid_argument。set_partition_sum は sps_exp を使うので Mod は素数（合成数はコンパイルエラー）。set_partition_by_blocks は加算と乗算だけなので、Mod は 1〜2·10^9 のどれでもかまいません（合成数・法 1 も可。法 1 ではすべて 0）。入力は法で正規化します。

ブロック数別の版は、S の最小の要素を含むブロックを先に選んで、並べ方の重複を除きます。小さい n 向けで、SPS の exp と同じ速さは主張しません。

## usage

```cpp
#include <iostream>
#include <vector>
#include "../../set_function/set_partition.hpp"

int main() {
    auto a = cp::set_partition_by_blocks(std::vector<int>(8, 1));
    std::cout << a[2][7] << "\n";
}
```

出力:

```text
3
```

[コンパイルして動く例](../../examples/set_function/set_partition_b.cpp)。

## 計算量

総和はSPS expのO(n²2^n)時間・O(n2^n)領域。個数別はO(n3^n)時間・O(n2^n)領域。

## 使用する問題・検証範囲

[Exp of Set Power Series](https://judge.yosupo.jp/problem/exp_of_set_power_series)、重み付きBell・Stirling型の分割数え上げ。

restricted-growth stringで独立に列挙した全分割と、ブロック数別の総和を比較。 `python3 verify/run_b_16_20.py` / `--sanitize`。`python3 verify/run_set_function.py`（`--sanitize` 対応）でも、[素朴な別実装との乱択比較](../../verify/set_function/random_test.cpp)（法2・3・5・7・17・97・998244353・10^9+7。ブロック数別は法1・4・12・10^9・2·10^9でも。例外の種類も）を debug/release で実行します。使用例とこのusageの一致、単独・重複include、debug/releaseを確認します。オンライン提出・AC、全ジャッジ最大制約での時間内完了は未確認です。
