# 文字列・圧縮索引 Sの図解（11モード）

[開く](index.html) / [API・検証](../../docs/string_extensions/README.md) / [全図解](../README.md)

> 文字列アルゴリズムの 11 件（[subsequence → subsequence_automaton](../string_algorithm/index.html#subsequence_automaton)・[lz77 → lempel_ziv](../string_algorithm/index.html#lempel_ziv)・[bwt → burrows_wheeler](../string_algorithm/index.html#burrows_wheeler)・[fm_index](../string_algorithm/index.html#fm_index)・[semi_local → semi_local_lcs](../string_algorithm/index.html#semi_local_lcs)・[borders → border_tree](../string_algorithm/index.html#border_tree)・[sam_utilities → suffix_automaton_utilities](../string_algorithm/index.html#suffix_automaton_utilities)・[deque_eertree → double_ended_eertree](../string_algorithm/index.html#double_ended_eertree)・[online_z](../string_algorithm/index.html#online_z)・[generalized_sam → generalized_suffix_automaton](../string_algorithm/index.html#generalized_suffix_automaton)・[period_queries → substring_period](../string_algorithm/index.html#substring_period)）は、新しい UI の[文字列アルゴリズムの図解](../string_algorithm/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します（名前の変わったモードは新しい名前へ）。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> これでこのページの図解はすべて分野ごとのページへ移りました。[このページ](index.html)は移した先の一覧を表示します。

JSONを編集し、文字の遷移・候補区間・回文・周期を前後移動・再生で確認できます。文字列はUTF-8 byte列、数値配列は0〜255を直接指定します。文字数ではなくbyte位置を扱い、図にはhexも表示します。外部通信・CDNは不要です。

一般の文字列は48byte以下、BWT/FMは24byte以下、LCSは各16byte以下、SAMは各24byte・文書合計48byte以下です。両端操作は80回以下で、追加値は1byte（整数も可）。非ASCIIの部分文字列の結果はhexで表示します。

BWTの整列、FMの区間縮小、seaweedの交換、SAMの状態生成を追います。図解のrankは直接計数、回文は全区間の直接列挙、Zは直接比較、SAMのk番目は部分文字列集合を使う小規模な説明モデルです。C++のpacked rank、surface更新、ancestor探索、経路数の飛越しとは実行手順が異なります。LCSのサンプルでは複数のqueryに同じ境界値を使うため、A/B双方に入る境界を指定します。

11使用例の結果をC++実行と共有し、モデル検証とChromiumの入力編集・ナビゲーション・再生・エラー復帰・390px表示で確認します。

```sh
node verify/visualizations/string_extensions_model_test.js
node verify/visualizations/string_extensions_browser_test.mjs --browser /path/to/chromium
```
