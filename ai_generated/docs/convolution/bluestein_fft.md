---
documentation_of: //convolution/bluestein_fft.hpp
---

# Bluestein FFT（Q-21）

任意長のDFTを、chirp列との畳み込みに帰着して求めます。

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../convolution/bluestein_fft.hpp) / [操作できる図解](../../visualizations/convolution/index.html#bluestein_fft)

## API・使用条件

`bluestein_fft(vector<complex<Real>>&,inverse=false)`。

任意長、空も可。符号・正規化はfftと同じ。有限値のみ。巨大添字では二乗位相の浮動誤差も生じる。

C++17・`namespace cp`。Realはfloat/double/long double。入力に非有限の値があればinvalid_argument。途中や結果が非有限ならoverflow_error。例外のときは配列を変えません。

## 原理・計算量

2ij=i²+j²-(i-j)²を用いてchirpの畳み込みへ変換する。

O(n log n)時間・O(n)領域。

## 使用例

[コンパイルして動かすソース](../../examples/convolution/bluestein_fft.cpp)。

```cpp
#include "convolution/bluestein_fft.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() {
    std::vector<std::complex<double>> a{{1, 0}, {2, 0}, {3, 0}};
    cp::bluestein_fft(a);
    for (auto x : a)
        std::cout << std::llround(x.real() * 1000000) << " " << std::llround(x.imag() * 1000000) << "\n";
}
```

出力:

```text
6000000 0
-1500000 -866025
-1500000 866025
```

## 使用する問題・検証範囲

任意長のスペクトル解析・DFT。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。

`python3 verify/run_convolution.py`でも、[素朴な別実装との乱択比較](../../verify/convolution/random_test.cpp)を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/convolution/index.html#bluestein_fft)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
