---
title: 64bit Miller–Rabin
documentation_of: //number_theory_convolution/miller_rabin.hpp
---

# 64bit Miller–Rabin

[カテゴリ索引](README.md) / [図解](../../visualizations/number_theory_convolution/index.html#primality) / [実装](../../number_theory_convolution/miller_rabin.hpp) / [一次資料・設計判断](../advanced/references.md)

## usage

```cpp
#include <iostream>
#include "number_theory_convolution/miller_rabin.hpp"
int main() {
    std::cout << cp::is_prime_64(18446744073709551557ULL) << ' ' << cp::is_prime_64(341550071728321ULL) << '\n';
}
```

[実行できる使用例](../../examples/number_theory_convolution/miller_rabin.cpp)。C++17、namespace cp。ライブラリルートをincludeパスに追加してください。

## API・使用条件

`is_prime_64(uint64_t n)->bool`。0・1はfalse、uint64_t全域で決定的に判定。負数はAPIの入力ではありません。符号付き負値を暗黙変換して渡さないでください。外部ライブラリ・__int128・浮動小数点を使わず、安全なmod乗算を3.13から再利用します。

## 計算量・原理

7基底、O(log n)回のmod乗算。乗算は積がuint64内ならO(1)、そうでなければ加算倍増O(log n)。したがってビット演算を定数扱いした上界はO(log² n)、領域O(1)。

n−1=2^s dと分解し、a^dからの二乗列が素数の必要条件を満たすか確認します。基底2,325,9375,28178,450775,9780504,1795265022は64bit全域の決定的集合を使います。剰余乗算が不正確な実装ではこの保証は成立しません。

## 使用する問題・検証

[関連問題](https://judge.yosupo.jp/problem/primality_test)。関連問題は用途の例です。

[検証入口](../../verify/run_advanced.py)の[テスト](../../verify/advanced/algebra_test.cpp)は 10^5 未満の全ての数を篩と比べ、強擬素数（341550071728321・3825123056546413051）と 64 ビットの素数・合成数（2^61−1、2^64−59、2^64−1、2^63−1）を確かめます。ジャッジ形式の例（5 個の問い合わせ）も通します。実際の範囲は[検証一覧](../advanced/README.md)を参照。オンライン提出のACは未確認です。

図解は C++ と同じ手順（2〜37 の試し割り、7 個の底、二乗の列）を 64 ビットの入力のまま追えます。[図で省略していること](../../visualizations/number_theory_convolution/index.html#primality)は図解のページにあります。
