---
title: 母関数の係数抽出
documentation_of: //linear_recurrence/coefficient_extraction.hpp
---

# 母関数の係数抽出

有理式のprefixと、有限多項式の積の指定次数を抽出します。

[カテゴリ索引](README.md) / [3.16〜3.20 B項目の一覧](../b_16_20/README.md) / [操作できる図解](../../visualizations/linear_recurrence/index.html#coefficient_extraction) / [一次資料と設計判断](../b_16_20/references.md)

## API・使用条件

`generating_function_coefficients<Mod,Root>(P,Q,n)` → P/Q の先頭 n 項。`product_coefficient<Mod,Root>(factors,degree)` → 多項式の積の [x^degree]。

generating_function_coefficients は n > fps_max_size なら `length_error`、n = 0 なら空（Q は確かめません）、Q が空か Q[0] ≡ 0 なら `domain_error`。product_coefficient は degree ≥ fps_max_size なら `length_error`。空の因子列は 1 とみなし（degree = 0 なら 1、それ以外は 0）、空の多項式を含む積は 0 です。各段で degree + 1 項より上を切りながら 2 つずつ掛け合わせます。遠い係数は [bostan_mori](bostan_mori.md) を使います。

## usage

```cpp
#include <iostream>
#include <vector>
#include "../../linear_recurrence/coefficient_extraction.hpp"

int main() {
    std::cout << cp::product_coefficient(std::vector<std::vector<int>>{{1, 1}, {1, 1}, {1, 1}}, 2) << "\n";
}
```

出力:

```text
3
```

[コンパイルして動く例](../../examples/linear_recurrence/coefficient_extraction_b.cpp)。

## 計算量

有理prefixはO(M(n))、積は因子数kとして保守的にO(k M(degree+1))時間。領域は入力を除きO(k(degree+1))の保守的上界。

## 使用する問題・検証範囲

多項式の積による数え上げ、有理母関数の初期項生成。

直接積、逆数の係数漸化式と比較。 `python3 verify/run_b_16_20.py` / `--sanitize`。使用例とこのusageの一致、単独・重複include、debug/releaseを確認します。オンライン提出・AC、全ジャッジ最大制約での時間内完了は未確認です。`python3 verify/run_linear_recurrence.py`でも、[素朴な別実装との乱択比較](../../verify/linear_recurrence/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類。体の演算だけの関数は法2・3・5・7でも）を debug/release・ASan/UBSan で実行します。
