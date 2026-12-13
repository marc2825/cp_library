---
title: 高速な部分集合畳み込み
documentation_of: //set_function/fast_subset_convolution.hpp
---

# 高速な部分集合畳み込み

既存のranked-zetaによる高速な部分集合畳み込みを共有し、intの素数mod配列向けの入口を加えます。

[カテゴリ索引](README.md) / [3.16〜3.20 B項目の一覧](../b_16_20/README.md) / [操作できる図解](../../visualizations/set_function/index.html#fast_subset_convolution) / [一次資料と設計判断](../b_16_20/references.md)

## API・使用条件

`subset_convolution_mod<Mod>(const vector<int>& a, const vector<int>& b) -> vector<int>`。h[S] = Σ_(T⊆S) a[T]·b[S∖T] mod Mod。型を選べる版は [subset_convolution](subset_convolution.md) です。

a と b は同じ長さ N = 2^n（正の 2 冪）。a の長さが 2 冪でなければ、次に b の長さが a と違えば invalid_argument。入力は法で正規化します（負の値も可）。Mod は素数です。合成数はコンパイルエラーになります（内部の素数体の型が static_assert で止めます）。NTT は使わないので、998244353 以外の素数でも使えます。

subset_convolution を素数体の型で呼ぶ入口です。int のまま掛けて桁あふれすることはありません。SPS の演算もこの関数を使います。

## usage

```cpp
#include <iostream>
#include <vector>
#include "../../set_function/fast_subset_convolution.hpp"

int main() {
    auto c = cp::subset_convolution_mod(std::vector<int>{1, 2, 3, 4}, std::vector<int>{1, 1, 1, 1});
    std::cout << c[3] << "\n";
}
```

出力:

```text
10
```

[コンパイルして動く例](../../examples/set_function/fast_subset_convolution_b.cpp)。

## 計算量

N=2^nとしてO(n²N)時間、O(nN)領域。素朴な全submaskのO(3^n)より速いranked-zeta方式。

## 使用する問題・検証範囲

[Subset Convolution](https://judge.yosupo.jp/problem/subset_convolution)。

全submaskの直接積と各素数法で比較。既存変換の検証も実行。 `python3 verify/run_b_16_20.py` / `--sanitize`。`python3 verify/run_set_function.py`（`--sanitize` 対応）でも、[素朴な別実装との乱択比較](../../verify/set_function/random_test.cpp)（法2・3・5・7・17・97・998244353・10^9+7、例外の種類も）を debug/release で実行します。使用例とこのusageの一致、単独・重複include、debug/releaseを確認します。オンライン提出・AC、全ジャッジ最大制約での時間内完了は未確認です。
