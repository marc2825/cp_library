// parsing/ の 3 件（式の構文解析と評価・DFA/NFA の操作・正規表現から NFA）を、素朴な別実装と乱択で比べる。
// ・式：乱択した木を、結合の向きと優先順位に合わせて最小のかっこで文字列にし、木を直接評価した値と比べる。節点が帰りがけ順で、
//   子の番号が親より小さく、根が最後であることと、ParseError の種類と位置も確かめる。
// ・DFA/NFA：長さ 6 までの全語で言語を比べ（補集合・最小化・積・部分集合構成）、最小化の状態数を Myhill–Nerode で数え、
//   dfa_digit_count を 0〜上限の直接の読み取りと比べる。
// ・正規表現：std::regex（ECMAScript、全体一致）と比べる。
// verify/run_parsing.py が debug/release（と --sanitize）で実行する。
#if defined(__GNUC__) && !defined(__clang__)
// libstdc++ の <regex> は -O1 とサニタイザで -Wmaybe-uninitialized を誤検出する（std_function.h の中）
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <regex>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>
#include "parsing/all.hpp"

namespace {
using std::string;
using std::vector;
std::mt19937_64 rng(322);
std::size_t checks = 0;
void check(bool ok, const string& what) {
    ++checks;
    if (!ok) {
        std::cerr << "FAILED: " << what << "\n";
        std::exit(1);
    }
}
int rnd(int lo, int hi) { return std::uniform_int_distribution<int>(lo, hi)(rng); }
bool chance(int percent) { return rnd(0, 99) < percent; }

// ---- 式 -----------------------------------------------------------------------------------------------
struct Node {
    int kind = 0; // 0 数, 1 変数, 2 単項, 3 二項
    long long value = 0;
    char name = 0, op = 0;
    std::unique_ptr<Node> left, right;
};
std::unique_ptr<Node> tree(int depth) {
    auto n = std::make_unique<Node>();
    if (depth > 3 || chance(30)) {
        if (chance(75)) n->value = rnd(0, 30);
        else { n->kind = 1; n->name = "xy"[rnd(0, 1)]; }
        return n;
    }
    if (chance(15)) { n->kind = 2; n->op = "-+"[rnd(0, 1)]; n->left = tree(depth + 1); return n; }
    n->kind = 3;
    n->op = "+-*/%^"[rnd(0, 5)];
    n->left = tree(depth + 1);
    n->right = tree(depth + 1);
    return n;
}
int strength(const Node& n) { return n.kind <= 1 ? 9 : n.kind == 2 ? 3 : n.op == '+' || n.op == '-' ? 1 : n.op == '^' ? 4 : 2; }
string render(const Node& n) {
    if (n.kind == 0) return std::to_string(n.value);
    if (n.kind == 1) return string(1, n.name);
    const auto wrap = [](const Node& c, bool need) { return need ? "(" + render(c) + ")" : render(c); };
    if (n.kind == 2) return string(1, n.op) + wrap(*n.left, strength(*n.left) < 3 || n.left->kind == 2);
    const int p = strength(n), l = strength(*n.left), r = strength(*n.right);
    const bool ln = n.op == '^' ? l <= p : l < p, rn = n.op == '^' ? r < p : r <= p;
    return wrap(*n.left, ln) + " " + n.op + " " + wrap(*n.right, rn);
}
// 値。C++ が ParseError を投げる入力は nullopt（0 での除算・負の指数）。指数は 12 までにする（それより大きければ skip）
std::optional<cp::BigInt> value(const Node& n, const std::map<std::string, cp::BigInt>& vars, bool& skip) {
    if (n.kind == 0) return cp::BigInt(n.value);
    if (n.kind == 1) return vars.at(string(1, n.name));
    if (n.kind == 2) { auto v = value(*n.left, vars, skip); if (!v) return v; return n.op == '-' ? -*v : *v; }
    auto a = value(*n.left, vars, skip), b = value(*n.right, vars, skip);
    if (!a || !b) return std::nullopt;
    switch (n.op) {
    case '+': return *a + *b;
    case '-': return *a - *b;
    case '*': return *a * *b;
    case '/': if (!*b) return std::nullopt; return *a / *b;
    case '%': if (!*b) return std::nullopt; return *a % *b;
    default: {
        if (*b < 0) return std::nullopt;
        if (*b > 12) { skip = true; return cp::BigInt(0); }
        cp::BigInt r = 1;
        for (int k = 0; k < b->to_integral<int>(); ++k) r *= *a;
        return r;
    }
    }
}
void expressions(int trials) {
    for (int trial = 0; trial < trials; ++trial) {
        const auto t = tree(0);
        const string text = render(*t);
        const std::map<std::string, cp::BigInt> vars{{"x", cp::BigInt(rnd(-4, 4))}, {"y", cp::BigInt(rnd(1, 3))}};
        bool skip = false;
        const auto want = value(*t, vars, skip);
        if (skip) continue;
        const auto tr = cp::parse_expression(text);
        const auto& nodes = tr.nodes();
        bool order = tr.root() == int(nodes.size()) - 1;
        for (std::size_t i = 0; i < nodes.size(); ++i)
            order = order && nodes[i].left < int(i) && nodes[i].right < int(i) && nodes[i].begin < nodes[i].end && nodes[i].end <= text.size();
        check(order, "expression postorder: " + text);
        try {
            const auto got = cp::evaluate_integer_expression(tr, vars);
            check(want && got == *want, "expression value: " + text);
        } catch (const cp::ParseError& e) {
            check(!want && (e.kind() == cp::ParseErrorKind::division_by_zero || e.kind() == cp::ParseErrorKind::negative_exponent), "expression error: " + text);
        }
        // 汎用の evaluate_expression（long long）も、値が小さければ同じ
        if (want && *want < cp::BigInt(1000000000) && *want > cp::BigInt(-1000000000)) {
            bool small = true;
            const auto generic = cp::evaluate_expression<cp::BigInt>(
                tr, [](std::string_view s) { return cp::BigInt(string(s)); }, [&](std::string_view s) { return vars.at(string(s)); },
                [](char op, const cp::BigInt& v) { return op == '-' ? -v : v; },
                [&](char op, const cp::BigInt& a, const cp::BigInt& b) {
                    cp::BigInt r = 1;
                    if (op == '+') {
                        r = a + b;
                    } else if (op == '-') {
                        r = a - b;
                    } else if (op == '*') {
                        r = a * b;
                    } else if (op == '/' || op == '%') {
                        if (!b) small = false;
                        else r = op == '/' ? a / b : a % b;
                    } else if (b < 0 || b > 12) {
                        small = false;
                    } else {
                        for (int k = 0; k < b.to_integral<int>(); ++k) r *= a;
                    }
                    return r;
                });
            if (small) check(generic == *want, "evaluate_expression: " + text);
        }
    }
    // 結合の向き・単項の符号・切り捨て
    const auto eval = [](const string& s) { return cp::evaluate_integer_expression(cp::parse_expression(s)); };
    check(eval("2^3^2") == 512 && eval("10-4-3") == 3 && eval("-2^2") == -4 && eval("-7/2") == -3 && eval("-7%2") == -1 && eval("2*-3") == -6, "associativity and signs");
    // ParseError の種類と位置
    const auto error = [](const string& s, cp::ParseErrorKind kind, std::size_t position, cp::ParseLimits limits = {}) {
        try { (void)cp::evaluate_integer_expression(cp::parse_expression(s, limits)); }
        catch (const cp::ParseError& e) { return e.kind() == kind && e.position() == position; }
        return false;
    };
    check(error("1 +", cp::ParseErrorKind::expected_operand, 3), "expected operand");
    check(error("(1", cp::ParseErrorKind::expected_closing, 2), "expected closing");
    check(error("1 2", cp::ParseErrorKind::unexpected_token, 2), "unexpected token");
    check(error("x", cp::ParseErrorKind::unknown_identifier, 0), "unknown identifier");
    check(error("4 / (2-2)", cp::ParseErrorKind::division_by_zero, 2), "division by zero");
    check(error("2^-1", cp::ParseErrorKind::negative_exponent, 1), "negative exponent");
    check(error("((1))", cp::ParseErrorKind::depth_limit, 2, {1000000, 1}), "depth limit");
    check(error("1+2", cp::ParseErrorKind::node_limit, 3, {2, 256}), "node limit");
}

// ---- DFA / NFA ----------------------------------------------------------------------------------------
vector<vector<int>> words(int alphabet, int length) {
    vector<vector<int>> out{{}};
    for (std::size_t i = 0; i < out.size(); ++i)
        if (int(out[i].size()) < length)
            for (int c = 0; c < alphabet; ++c) { auto w = out[i]; w.push_back(c); out.push_back(w); }
    return out;
}
cp::DFA random_dfa(int alphabet, int states) {
    cp::DFA d(states, alphabet, rnd(0, states - 1));
    for (int q = 0; q < states; ++q)
        for (int c = 0; c < alphabet; ++c) if (chance(80)) d.set_transition(q, c, rnd(0, states - 1));
    for (int q = 0; q < states; ++q) if (chance(40)) d.set_accepting(q);
    return d;
}
void automata(int trials) {
    for (int trial = 0; trial < trials; ++trial) {
        const int alphabet = rnd(1, 3);
        const auto a = random_dfa(alphabet, rnd(1, 4)), b = random_dfa(alphabet, rnd(1, 4));
        const auto all = words(alphabet, 6);
        const auto complement = cp::complement_dfa(a);
        const auto minimal = cp::minimize_dfa(a);
        for (const auto& w : all) {
            check(complement.accepts(w) == !a.accepts(w), "complement");
            check(minimal.automaton.accepts(w) == a.accepts(w), "minimized language");
        }
        // Myhill–Nerode：到達できる状態を、長さ 6 までの後続の語での受理の並びで分ける
        std::set<int> reachable{a.start()};
        for (const auto& w : all) { int q = a.start(); for (int c : w) q = a.transition(q, c); reachable.insert(q); }
        std::set<vector<bool>> classes;
        for (int q : reachable) {
            vector<bool> signature;
            for (const auto& w : all) { int r = q; for (int c : w) r = a.transition(r, c); signature.push_back(a.accepting(r)); }
            classes.insert(signature);
        }
        check(int(classes.size()) == minimal.automaton.size(), "minimal size");
        for (int q = 0; q < a.size(); ++q) check((minimal.original_to_state[q] >= 0) == bool(reachable.count(q)), "unreachable states map to -1");
        for (auto op : {cp::AutomatonBoolean::intersection, cp::AutomatonBoolean::unite, cp::AutomatonBoolean::difference, cp::AutomatonBoolean::symmetric_difference}) {
            const auto product = cp::dfa_product(a, b, op);
            for (const auto& w : all) {
                const bool x = a.accepts(w), y = b.accepts(w);
                const bool want = op == cp::AutomatonBoolean::intersection ? x && y : op == cp::AutomatonBoolean::unite ? x || y : op == cp::AutomatonBoolean::difference ? x && !y : x != y;
                check(product.automaton.accepts(w) == want, "product");
            }
        }
        // NFA：状態の集合を直接たどる
        const int states = rnd(1, 4);
        cp::NFA nfa(states, alphabet, rnd(0, states - 1));
        vector<std::tuple<int, int, int>> edges;
        for (int k = rnd(0, 7); k-- > 0;) { edges.emplace_back(rnd(0, states - 1), rnd(-1, alphabet - 1), rnd(0, states - 1)); nfa.add_transition(std::get<0>(edges.back()), std::get<1>(edges.back()), std::get<2>(edges.back())); }
        for (int q = 0; q < states; ++q) if (chance(40)) nfa.set_accepting(q);
        const auto closure = [&](std::set<int> set) {
            vector<int> stack(set.begin(), set.end());
            while (!stack.empty()) { const int q = stack.back(); stack.pop_back(); for (auto [x, s, y] : edges) if (x == q && s == -1 && set.insert(y).second) stack.push_back(y); }
            return set;
        };
        const auto det = cp::determinize(nfa);
        for (const auto& w : all) {
            auto cur = closure({nfa.start()});
            for (int c : w) { std::set<int> next; for (auto [x, s, y] : edges) if (cur.count(x) && s == c) next.insert(y); cur = closure(next); }
            bool want = false;
            for (int q : cur) want = want || nfa.accepting(q);
            check(nfa.accepts(w) == want && det.automaton.accepts(w) == want, "NFA and determinize");
        }
    }
    // 桁 DP：0〜上限の整数を DFA で直接読む
    for (int trial = 0; trial < trials / 2; ++trial) {
        const auto d = random_dfa(10, rnd(1, 3));
        const int upper = rnd(0, 999);
        for (bool canonical : {true, false}) {
            long long want = 0;
            for (int x = 0; x <= upper; ++x) {
                string digits = std::to_string(x);
                if (!canonical) digits = string(std::to_string(upper).size() - digits.size(), '0') + digits;
                int q = d.start();
                for (char ch : digits) q = d.transition(q, ch - '0');
                want += d.accepting(q);
            }
            check(cp::dfa_digit_count(std::to_string(upper), d, canonical) == want, "dfa_digit_count");
        }
    }
}

// ---- 正規表現 -----------------------------------------------------------------------------------------
string atom(int depth);
string regex_pattern(int depth) {
    string out;
    for (int alt = rnd(1, 2); alt-- > 0;) {
        if (!out.empty()) out += '|';
        for (int k = rnd(0, 3); k-- > 0;) { out += atom(depth); if (chance(30)) out += "*+?"[rnd(0, 2)]; }
    }
    return out;
}
string atom(int depth) {
    const int r = rnd(0, 99);
    if (depth < 2 && r < 20) return "(" + regex_pattern(depth + 1) + ")";
    if (r < 35) return vector<string>{"[ab]", "[^a]", "[a-c]", "."}[rnd(0, 3)];
    return string(1, "abc"[rnd(0, 2)]);
}
void regexes(int trials) {
    for (int trial = 0; trial < trials; ++trial) {
        const string pattern = regex_pattern(0);
        const auto nfa = cp::regex_to_nfa(pattern);
        const std::regex reference("(?:" + pattern + ")");
        for (int k = 0; k < 6; ++k) {
            string word;
            for (int m = rnd(0, 5); m-- > 0;) word += "abcd"[rnd(0, 3)];
            check(cp::regex_full_match(nfa, word) == std::regex_match(word, reference), "regex full match: " + pattern + " / " + word);
        }
    }
    const auto error = [](const string& p, cp::ParseErrorKind kind, std::size_t position) {
        try { (void)cp::regex_to_nfa(p); } catch (const cp::ParseError& e) { return e.kind() == kind && e.position() == position; }
        return false;
    };
    check(error("a**", cp::ParseErrorKind::unexpected_token, 2), "stacked repetition");
    check(error("*a", cp::ParseErrorKind::unexpected_token, 0), "leading operator");
    check(error("[b-a]", cp::ParseErrorKind::invalid_range, 4), "reversed range");
    check(error("\\x4", cp::ParseErrorKind::invalid_escape, 1), "short hex escape");
    check(error("(a", cp::ParseErrorKind::expected_closing, 2), "unclosed group");
    check(error("[]", cp::ParseErrorKind::expected_closing, 1), "empty class");
    check(cp::regex_full_match(cp::regex_to_nfa("\\x41\\n[\\x00-\\x01]"), string("A\n\x01", 3)), "escapes");
}
} // namespace

int main() {
    expressions(3000);
    automata(400);
    regexes(1500);
    std::cout << "parsing random test: " << checks << " checks passed\n";
}
