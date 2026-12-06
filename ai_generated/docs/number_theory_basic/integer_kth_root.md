---
title: 整数k乗根（数論入口）
documentation_of: //number_theory_basic/integer_kth_root.hpp
---

# 整数k乗根（数論入口）

[カテゴリ索引](README.md) / [B項目の対応表](../b_12_15/README.md) / [操作できる図解](../../visualizations/number_theory_basic/index.html#integer_kth_root) / [実装](../../number_theory_basic/integer_kth_root.hpp) / [一次資料と設計](../b_12_15/references.md)

3.1で整備済みのuint64整数k乗根を数論カテゴリから共有します。

## usage

```cpp
#include <iostream>
#include "number_theory_basic/integer_kth_root.hpp"
int main() {
    std::cout << cp::integer_kth_root(125,3) << '\n';
}
```

出力:

```text
5
```

## API・使用条件

`integer_kth_root(uint64_t n,unsigned k)`。k>=1、返値はfloor(n^(1/k))。0は0、k=0はinvalid_argument。

## 仕組み・境界条件

浮動小数点を使わず、乗算前にn/xと比較します。UINT64_MAXでも判定があふれません。基本ユーティリティの[実体](../basic_utility/integer_kth_root.md)を再利用します。

## 計算量

O(min(k,64) log(n+1))時間、O(1)領域。

## 使用する問題・検証

[Kth Root (Integer)](https://judge.yosupo.jp/problem/kth_root_integer)。 [動く小問題](../../examples/number_theory_basic/integer_kth_root_b.cpp)。

`python3 verify/run_b_12_15.py` / `--sanitize`。[検証](../../verify/b_12_15/number_test.cpp)の本ラッパー固有の検査は UINT64_MAX の平方根1件で、網羅的な検査は基本ユーティリティ側（`verify/basic_utility/random_test.cpp`）で行います。使用例は文書中のコードと一致を検査してコンパイル・実行します。オンライン提出・ACは未確認です。図解は C++ と同じ手順を小さい入力で 1 手順ずつ追えます。入力の上限などは図解の「図で省略していること」にあります。
