---
title: 商の点だけを持つ累積和の表（QuotientPrefix）
documentation_of: //number_theory_convolution/quotient_prefix.hpp
---

# 商の点だけを持つ累積和の表（QuotientPrefix）

累積和 F(x) = f(1) + … + f(x) を、x = ⌊N/j⌋（j = 1, 2, …, N）の形の点だけで持つ表です。この形の値は 2√N 個ほどしかないので、N が 10^12 程度でも表を作れます。素数の個数・和、乗法的関数の和、Dirichlet 積の累積和などはこの点の値だけで計算でき、このカテゴリの多くの関数がこの表を入力・出力に使います。

[カテゴリ索引](README.md) / [実装](../../number_theory_convolution/quotient_prefix.hpp) / [Dirichlet 積の累積和](dirichlet_prefix_product.md) / [素数の和](prime_sum.md) / [図解：商 floor(n/i) の列挙（表が持つ点）](../../visualizations/number_theory_basic/index.html#quotient_enumeration)

## usage

```cpp
#include <cstdint>
#include <iostream>
#include "number_theory_convolution/quotient_prefix.hpp"
int main() {
    // f(i)=i の累積和 F(x)=x(x+1)/2 を、x=⌊10/j⌋ の形の 5 点だけで持つ
    cp::QuotientPrefix<long long> table(10, [](std::uint64_t x) { return static_cast<long long>(x * (x + 1) / 2); });
    for (auto q : table.quotients()) std::cout << q << ':' << table.sum(q) << ' ';
    std::cout << '\n';
    std::cout << table.total() << ' ' << table.root() << '\n';
    table.set(3, 100); // F(3) を書き換える
    std::cout << table.sum(3) << ' ' << table.sum(0) << '\n';
}
```

出力:

```text
10:55 5:15 3:6 2:3 1:1 
55 3
100 0
```

[動く使用例](../../examples/number_theory_convolution/quotient_prefix.cpp)。リポジトリのルートを include パスに指定します。

## API・使用条件

| API | 意味 |
|---|---|
| `QuotientPrefix<T>(N, prefix, max_root=5000000)` | 各商 x について `prefix(x)` を 1 回ずつ呼び、F(x) として保存する。`prefix` は `std::uint64_t` を受け取り `T` を返す |
| `sum(x)` | F(x)。`x` は 0 か、⌊N/j⌋ の形の値であること。それ以外は `invalid_argument` |
| `total()` | F(N) |
| `set(x, value)` | F(x) を `value` に書き換える（ふるいなどで表を更新するとき） |
| `quotients()` | 保存している商の列（降順。N, ⌊N/2⌋, … , 1） |
| `limit()` / `root()` | N / ⌊√N⌋ |

- `sum(0)` は常に `T(0)` です。`N = 0` なら商は 1 個もない空の表です。
- ⌊√N⌋ が `max_root` を超えると `length_error` を投げます。既定の 5,000,000 は N ≦ 2.5×10^13 程度に当たります。
- 表に無い点（例えば N = 10 のときの x = 4）の値は補間しません。
- 表自体は値を保存するだけなので `T` に条件はありません。表を使う関数（Dirichlet 積の累積和など）の型の条件は、それぞれの解説を見てください。

## 原理・計算量・注意点

構築は `prefix` の呼び出しが O(√N) 回、空間は O(√N) です。`sum`・`set` は O(1) です。

x ≦ √N の商は x そのもので、x > √N の商は ⌊N/x⌋ ≦ √N で区別できます。この 2 つの添字で配列を引くので、連想配列を使わずに O(1) で値を取り出せます。⌊⌊N/a⌋/b⌋ = ⌊N/(ab)⌋ なので、表の値から計算した結果も同じ商の集合に収まります。

## 使用する問題・検証

[Counting Primes](https://judge.yosupo.jp/problem/counting_primes)、[Sum of Multiplicative Function](https://judge.yosupo.jp/problem/sum_of_multiplicative_function)（このカテゴリの [prime_sum](prime_sum.md)・[multiplicative_summatory](multiplicative_summatory.md) が内部で使います）。

[検証入口](../../verify/run_number_theory_extensions.py) で単独 include・重複 include を確認しています。表の中身は、表を使う関数（Dirichlet 積の累積和・素数の和・乗法的関数の和など）のテストを通して確認しています。**オンライン AC は未確認**です。
