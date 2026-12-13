# 構文解析・有限オートマトン

[カテゴリ索引](../README.md) / [all.hpp](../../parsing/all.hpp)

追加項目 X（3 項目）のAPI・使用例・独立比較は[ヒューリスティック探索E・構文解析X](../search_parsing_extensions/README.md)にあります。式parser/AST、DFA/NFAの決定化・最小化・積・桁DP、Thompson正規表現を扱います。図解は[構文解析の図解](../../visualizations/parsing/index.html)（3 件）にあります。

旧parsing_template.hpp/parse_tree.hppは新しい式parserをincludeする入口です。問題専用mainと旧グローバル定義は除去しています。[移行と対応文法](../search_parsing_extensions/expression_parser.md)を参照してください。

式 parser などが投げる `ParseError`（`std::invalid_argument` の派生。`kind()` で `ParseErrorKind`、`position()` で入力の何バイト目か）と、木の大きさと深さの上限 `ParseLimits{max_nodes=1000000, max_depth=256}` は [parse_error.hpp](../../parsing/parse_error.hpp) にあります。

## ローカル検証

```sh
python3 verify/run_parsing.py
python3 verify/run_parsing.py --sanitize
node verify/visualizations/parsing_model_test.js
node verify/visualizations/parsing_browser_test.mjs --browser /path/to/chromium
```

parsing/ の全ヘッダの単独 include と標準ヘッダの include 漏れ、3 件の解説のコード・出力と使用例の一致、リンクを検査し、[乱択テスト](../../verify/parsing/random_test.cpp)で式（乱択した木の直接の評価・結合の向き・ParseError の種類と位置）、DFA/NFA（長さ 6 までの全語での言語・Myhill–Nerode による最小状態数・桁 DP の直接の数え上げ）、正規表現（std::regex との全体一致）を素朴な別実装と比べます。E/X をまとめた検証は[search_parsing_extensions](../search_parsing_extensions/README.md)にもあります。
