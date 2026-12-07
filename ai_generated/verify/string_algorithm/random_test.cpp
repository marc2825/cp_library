// string_algorithm/ の 24 件（基本の 8 件以外：オートマトン・回文木・接尾辞配列を土台にする索引・照合・ハッシュ・border・Semi-local LCS）を、
// 素朴な別実装と乱択で比べる。基本の 8 件（Z・Prefix Function・KMP・ローリングハッシュ・Trie・接尾辞配列・LCP 配列・Manacher）は
// unit_test.cpp と query_driver.cpp（Python との比較）が確かめる。
// ・文字は小さいアルファベット（a・b・c）を中心に、0x00・0xFF・空白などのバイトも混ぜる（unsigned char の順で比べること）。
// ・部分文字列・部分列・回文の全列挙、回転の整列、LCS の DP、定義どおりの Z・border・周期・run と比べ、例外の種類も確かめる。
// verify/run_string_algorithm.py が debug/release（と --sanitize）で実行する。
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include "string_algorithm/all.hpp"

namespace {
using std::string;
using std::vector;
std::mt19937_64 rng(321);
std::size_t checks = 0;
void check(bool ok, const string& what) {
    ++checks;
    if (!ok) {
        std::cerr << "FAILED: " << what << "\n";
        std::exit(1);
    }
}
template <class F> string thrown(F&& f) {
    try {
        f();
    } catch (const std::invalid_argument&) {
        return "invalid_argument";
    } catch (const std::out_of_range&) {
        return "out_of_range";
    } catch (const std::length_error&) {
        return "length_error";
    } catch (const std::logic_error&) {
        return "logic_error";
    }
    return "";
}
int rnd(int lo, int hi) { return std::uniform_int_distribution<int>(lo, hi)(rng); }
bool chance(int percent) { return rnd(0, 99) < percent; }
const vector<string> ALPHABETS = {"ab", "ab", "abc", "a", string("a\xff", 2), string("a\0b", 3), "ab "};
string word(int lo, int hi, const string& alpha) {
    string s;
    for (int k = rnd(lo, hi); k-- > 0;) s.push_back(alpha[rnd(0, int(alpha.size()) - 1)]);
    return s;
}
string piece(const string& s) {
    const int l = rnd(0, int(s.size())), r = rnd(l, std::min(int(s.size()), l + 4));
    return s.substr(l, r - l);
}
bool less_bytes(const string& a, const string& b) { return a < b; } // std::char_traits<char> は unsigned char の順で比べる
vector<int> occurrences(const string& t, const string& p) {
    vector<int> out;
    for (int i = 0; i + int(p.size()) <= int(t.size()); ++i)
        if (t.compare(i, p.size(), p) == 0) out.push_back(i);
    return out;
}
vector<string> substrings(const string& s) {
    std::set<string> set;
    for (std::size_t i = 0; i < s.size(); ++i)
        for (std::size_t j = i + 1; j <= s.size(); ++j) set.insert(s.substr(i, j - i));
    return {set.begin(), set.end()};
}
bool palindrome(const string& s) { return std::equal(s.begin(), s.begin() + s.size() / 2, s.rbegin()); }
int lcs(const string& a, const string& b) {
    vector<vector<int>> dp(a.size() + 1, vector<int>(b.size() + 1));
    for (std::size_t i = 1; i <= a.size(); ++i)
        for (std::size_t j = 1; j <= b.size(); ++j) dp[i][j] = a[i - 1] == b[j - 1] ? dp[i - 1][j - 1] + 1 : std::max(dp[i - 1][j], dp[i][j - 1]);
    return dp[a.size()][b.size()];
}
vector<int> z_naive(const string& s) {
    vector<int> z(s.size());
    for (std::size_t i = 0; i < s.size(); ++i) { std::size_t k = 0; while (i + k < s.size() && s[k] == s[i + k]) ++k; z[i] = int(k); }
    return z;
}
bool is_period(const string& w, std::size_t p) {
    for (std::size_t k = 0; k + p < w.size(); ++k) if (w[k] != w[k + p]) return false;
    return true;
}

// ---- オートマトン ---------------------------------------------------------------------------------------
void automata(int trials) {
    for (int trial = 0; trial < trials; ++trial) {
        const string alpha = ALPHABETS[rnd(0, int(ALPHABETS.size()) - 1)], t = word(0, 12, alpha), p = chance(60) ? piece(t) : word(0, 4, alpha), o = word(0, 12, alpha);
        cp::SuffixAutomaton sam(t);
        const auto occ = occurrences(t, p);
        check(sam.contains(p) == (!occ.empty() || p.empty()), "SAM contains");
        const auto first = sam.first_occurrence(p);
        check(p.empty() ? first == 0 : (occ.empty() ? !first : first == occ[0]), "SAM first_occurrence");
        check(sam.count_occurrences(p) == (p.empty() ? t.size() + 1 : occ.size()), "SAM count_occurrences");
        const auto subs = substrings(t);
        check(sam.distinct_substrings() == subs.size(), "SAM distinct_substrings");
        check(sam.state_count() <= std::max<std::size_t>(1, 2 * t.size()), "SAM state count <= 2n - 1");
        // 最長共通部分文字列：長さ最大、同じなら second_left、次に first_left（その部分文字列の text での最初の出現）が小さい
        int bf = 0, bs = 0, bl = 0;
        for (std::size_t j = 0; j < o.size(); ++j)
            for (std::size_t i = 0; i < t.size(); ++i) {
                std::size_t k = 0;
                while (i + k < t.size() && j + k < o.size() && t[i + k] == o[j + k]) ++k;
                if (int(k) > bl || (int(k) == bl && k && int(j) < bs)) { bl = int(k); bs = int(j); bf = int(i); }
            }
        if (bl) bf = occurrences(t, o.substr(bs, bl))[0];
        const auto c = sam.longest_common_substring(o), free = cp::longest_common_substring(t, o);
        check(c.length == bl && c.second_left == bs && c.first_left == bf, "SAM longest_common_substring");
        check(free.first_left == c.first_left && free.second_left == c.second_left && free.length == c.length, "longest_common_substring function");
        // 追記してもオンラインに数え直せる
        const string more = word(0, 4, alpha);
        sam.append(more);
        check(sam.count_occurrences(p) == (p.empty() ? t.size() + more.size() + 1 : occurrences(t + more, p).size()), "SAM append then count");
        // 補助索引：k 番目と全出現位置
        const string u = word(0, 9, alpha);
        cp::SuffixAutomatonUtilities index(u);
        const auto us = substrings(u);
        check(index.distinct_substrings() == us.size(), "utilities distinct");
        const std::uint64_t k = std::uint64_t(rnd(0, int(us.size()) + 1));
        const auto kth = index.kth_substring(k);
        check(k < us.size() ? kth && *kth == us[k] : !kth, "utilities kth_substring");
        const string q = chance(60) ? piece(u) : word(0, 3, alpha);
        vector<int> want = occurrences(u, q);
        if (q.empty()) { want.clear(); for (int i = 0; i <= int(u.size()); ++i) want.push_back(i); }
        check(index.occurrences(q) == want, "utilities occurrences");
        // 一般化 SAM：文書ごとの出現、含む文書、区切りをまたがない部分文字列
        vector<string> docs;
        for (int d = rnd(0, 3); d-- > 0;) docs.push_back(word(0, 6, alpha));
        cp::GeneralizedSuffixAutomaton g(docs);
        const string gp = chance(60) && !docs.empty() ? piece(docs[rnd(0, int(docs.size()) - 1)]) : word(0, 3, alpha);
        vector<cp::GeneralizedSuffixAutomaton::Occurrence> gw;
        vector<int> containing;
        std::set<string> all;
        for (int d = 0; d < int(docs.size()); ++d) {
            auto at = occurrences(docs[d], gp);
            if (gp.empty()) { at.clear(); for (int i = 0; i <= int(docs[d].size()); ++i) at.push_back(i); }
            for (int i : at) gw.push_back({d, i});
            if (!at.empty()) containing.push_back(d);
            for (const auto& s : substrings(docs[d])) all.insert(s);
        }
        check(g.occurrences(gp) == gw && g.count_occurrences(gp) == gw.size(), "generalized occurrences");
        check(g.containing_documents(gp) == containing, "generalized containing_documents");
        check(g.contains(gp) == (!docs.empty() && (!gw.empty() || gp.empty())), "generalized contains");
        check(g.distinct_substrings() == all.size(), "generalized distinct");
        const vector<string> sorted(all.begin(), all.end());
        const std::uint64_t gk = std::uint64_t(rnd(0, int(sorted.size()) + 1));
        const auto gkth = g.kth_substring(gk);
        check(gk < sorted.size() ? gkth && *gkth == sorted[gk] : !gkth, "generalized kth");
        // Aho–Corasick：pattern ごとの回数と（ID, 終わり）の集合。build の前は logic_error
        const string text = word(0, 14, alpha);
        vector<string> pats;
        for (int i = rnd(0, 5); i-- > 0;) pats.push_back(chance(50) ? piece(text) : word(0, 3, alpha));
        cp::AhoCorasick ac;
        for (const auto& x : pats) ac.insert(x);
        check(thrown([&] { (void)ac.count_occurrences(text); }) == "logic_error", "Aho-Corasick needs build");
        ac.build();
        const auto counts = ac.count_occurrences(text);
        std::multiset<std::pair<int, int>> got, expected;
        ac.scan(text, [&](int id, int end) { got.insert({id, end}); });
        for (int id = 0; id < int(pats.size()); ++id) {
            vector<int> at = occurrences(text, pats[id]);
            if (pats[id].empty()) { at.clear(); for (int i = 0; i <= int(text.size()); ++i) at.push_back(i); }
            check(counts[id] == at.size(), "Aho-Corasick count_occurrences");
            for (int i : at) expected.insert({id, i + int(pats[id].size())});
        }
        check(got == expected, "Aho-Corasick scan");
        // 部分列：貪欲な照合と、全部分集合の列挙（mod）
        const string st = word(0, 11, alpha), sp = word(0, 4, alpha);
        const int start = rnd(0, int(st.size()));
        cp::SubsequenceAutomaton sa(st);
        std::optional<vector<int>> wantMatch = vector<int>{};
        int at = start;
        for (char ch : sp) {
            while (at < int(st.size()) && st[at] != ch) ++at;
            if (at == int(st.size())) { wantMatch.reset(); break; }
            wantMatch->push_back(at++);
        }
        check(sa.match(sp, start) == wantMatch && sa.contains(sp, start) == bool(wantMatch), "subsequence match");
        std::set<string> subseq;
        for (int mask = 0; mask < 1 << st.size(); ++mask) { string x; for (std::size_t i = 0; i < st.size(); ++i) if (mask >> i & 1) x.push_back(st[i]); subseq.insert(x); }
        for (std::uint64_t mod : {std::uint64_t(1), std::uint64_t(2), std::uint64_t(7), std::uint64_t(1000000007), ~std::uint64_t(0)}) {
            const bool include = chance(50);
            const std::uint64_t total = subseq.size() - (include ? 0 : 1);
            check(cp::distinct_subsequences(st, mod, include) == total % mod, "distinct_subsequences");
        }
    }
}

// ---- 回文 ------------------------------------------------------------------------------------------
void palindromes(int trials) {
    for (int trial = 0; trial < trials; ++trial) {
        const string t = word(0, 13, vector<string>{"ab", "aba", "abc", "a", string("a\xff", 2)}[rnd(0, 4)]);
        std::map<string, std::size_t> pals;
        for (std::size_t i = 0; i < t.size(); ++i)
            for (std::size_t j = i + 1; j <= t.size(); ++j) if (palindrome(t.substr(i, j - i))) ++pals[t.substr(i, j - i)];
        cp::Eertree tree(t);
        check(tree.distinct_count() == int(pals.size()), "eertree distinct");
        const auto counts = tree.occurrence_counts();
        std::map<string, std::size_t> got;
        for (std::size_t v = 2; v < tree.nodes().size(); ++v) {
            const auto& node = tree.nodes()[v];
            got[t.substr(node.first_end - node.length + 1, node.length)] = counts[v];
        }
        check(got == pals, "eertree occurrence_counts");
        vector<int> dp(t.size() + 1, int(t.size()) + 1);
        dp[0] = 0;
        for (std::size_t i = 1; i <= t.size(); ++i)
            for (std::size_t j = 0; j < i; ++j) if (palindrome(t.substr(j, i - j))) dp[i] = std::min(dp[i], dp[j] + 1);
        const auto part = cp::palindrome_partition(t);
        check(part.prefix_minimum == dp && int(part.intervals.size()) == dp[t.size()], "palindrome_partition minimum");
        int end = 0;
        for (auto [l, r] : part.intervals) { check(l == end && r > l && palindrome(t.substr(l, r - l)), "palindrome_partition intervals"); end = r; }
        check(end == int(t.size()), "palindrome_partition covers");
        // 両端回文木：操作ごとに今の文字列の回文を数え直す
        cp::DoubleEndedEertree deque;
        string s;
        for (int k = rnd(0, 14); k-- > 0;) {
            if (!s.empty() && chance(35)) {
                if (chance(50)) { check(deque.pop_back() == static_cast<unsigned char>(s.back()), "deque pop_back value"); s.pop_back(); }
                else { check(deque.pop_front() == static_cast<unsigned char>(s.front()), "deque pop_front value"); s.erase(s.begin()); }
            } else {
                const char c = "ab"[rnd(0, 1)];
                if (chance(50)) { deque.push_back(static_cast<unsigned char>(c)); s.push_back(c); }
                else { deque.push_front(static_cast<unsigned char>(c)); s.insert(s.begin(), c); }
            }
            std::set<string> set;
            std::uint64_t total = 0;
            int prefix = 0, suffix = 0;
            for (std::size_t i = 0; i < s.size(); ++i)
                for (std::size_t j = i + 1; j <= s.size(); ++j)
                    if (palindrome(s.substr(i, j - i))) { set.insert(s.substr(i, j - i)); ++total; if (!i) prefix = std::max(prefix, int(j)); if (j == s.size()) suffix = std::max(suffix, int(j - i)); }
            check(deque.text() == s && deque.distinct_count() == int(set.size()) && deque.total_occurrences() == total && deque.longest_prefix() == prefix && deque.longest_suffix() == suffix,
                  "double-ended eertree");
        }
        if (s.empty()) check(thrown([&] { deque.pop_front(); }) == "out_of_range", "deque pop from empty");
    }
}

// ---- 接尾辞配列を土台にする索引 ------------------------------------------------------------------------------
void indexes(int trials) {
    for (int trial = 0; trial < trials; ++trial) {
        const string alpha = ALPHABETS[rnd(0, int(ALPHABETS.size()) - 1)], t = word(0, 12, alpha), p = chance(60) ? piece(t) : word(0, 4, alpha);
        const auto occ = occurrences(t, p);
        cp::SuffixTree tree(t);
        check(tree.contains(p) == (!occ.empty() || p.empty()), "suffix tree contains");
        vector<int> want = occ;
        // 根は空の接尾辞（開始 n）も持つので、空の pattern は 0〜n
        if (p.empty()) { want.clear(); for (int i = 0; i <= int(t.size()); ++i) want.push_back(i); }
        check(tree.occurrences(p) == want, "suffix tree occurrences");
        // BWT：終端 0 を足した回転の整列
        vector<int> s;
        for (unsigned char c : t) s.push_back(c + 1);
        s.push_back(0);
        vector<int> rotations(s.size());
        for (std::size_t i = 0; i < s.size(); ++i) rotations[i] = int(i);
        std::sort(rotations.begin(), rotations.end(), [&](int a, int b) {
            for (std::size_t k = 0; k < s.size(); ++k) { const int x = s[(a + k) % s.size()], y = s[(b + k) % s.size()]; if (x != y) return x < y; }
            return false;
        });
        const auto b = cp::burrows_wheeler_transform(t);
        bool same = b.last.size() == s.size();
        for (std::size_t i = 0; same && i < s.size(); ++i) same = b.last[i] == s[(rotations[i] + s.size() - 1) % s.size()];
        check(same && b.primary == int(std::find(rotations.begin(), rotations.end(), 0) - rotations.begin()), "BWT");
        check(cp::inverse_burrows_wheeler(b) == t, "inverse BWT");
        auto broken = b;
        broken.primary = (b.primary + 1) % int(b.last.size());
        if (b.last.size() > 1) check(thrown([&] { (void)cp::inverse_burrows_wheeler(broken); }) == "invalid_argument", "inverse BWT rejects a wrong primary");
        // FM-index
        for (int rate : {1, 2, 3, 32}) {
            cp::FMIndex fm(t, rate);
            vector<int> locate = occ;
            if (p.empty()) { locate.clear(); for (int i = 0; i <= int(t.size()); ++i) locate.push_back(i); }
            check(fm.count(p) == int(locate.size()) && fm.locate(p) == locate, "FM-index count/locate");
        }
        // LZ77：長さは最長の前方一致、参照元はその一致の 1 つ、復元で元に戻る
        const auto factors = cp::lempel_ziv_factorization(t);
        int position = 0;
        for (const auto& f : factors) {
            int best = 0;
            for (int q = 0; q < position; ++q) { int k = 0; while (position + k < int(t.size()) && t[q + k] == t[position + k]) ++k; best = std::max(best, k); }
            if (f.source < 0) check(best == 0 && f.length == 1 && f.literal == static_cast<unsigned char>(t[position]), "LZ77 literal");
            else check(f.length == best && f.source < position && t.compare(f.source, f.length, t, position, f.length) == 0, "LZ77 longest previous factor");
            position += f.length;
        }
        check(position == int(t.size()) && cp::restore_lz77(factors) == t, "LZ77 restore");
        // Lyndon 分解・最小巡回シフト
        int end = 0;
        string previous;
        for (auto [l, r] : cp::lyndon_factorization(t)) {
            const string w = t.substr(l, r - l);
            bool lyndon = true;
            for (std::size_t k = 1; k < w.size(); ++k) lyndon = lyndon && less_bytes(w, w.substr(k));
            check(l == end && lyndon && (previous.empty() || !less_bytes(previous, w)), "Lyndon factorization");
            previous = w;
            end = r;
        }
        check(end == int(t.size()), "Lyndon covers");
        int best = 0;
        for (std::size_t i = 1; i < t.size(); ++i) if (less_bytes(t.substr(i) + t.substr(0, i), t.substr(best) + t.substr(0, best))) best = int(i);
        check(cp::minimum_rotation(t) == best, "minimum rotation");
        // Runs：周期 p ごとに s[i] = s[i + p] が続く区間を延ばし、最小周期が p のものだけ
        vector<cp::StringRun> runs;
        for (std::size_t q = 1; 2 * q <= t.size(); ++q)
            for (std::size_t i = 0; i + q < t.size();) {
                if (t[i] != t[i + q]) { ++i; continue; }
                std::size_t j = i;
                while (j + q < t.size() && t[j] == t[j + q]) ++j;
                const string w = t.substr(i, j + q - i);
                std::size_t minimum = 1;
                while (!is_period(w, minimum)) ++minimum;
                if (j - i >= q && minimum == q) runs.push_back({int(q), int(i), int(j + q)});
                i = j;
            }
        check(cp::runs_enumeration(t) == runs, "runs enumeration");
        // 区間の周期
        if (!t.empty()) {
            cp::SubstringPeriodIndex periods(t);
            const int l = rnd(0, int(t.size()) - 1), r = rnd(l + 1, int(t.size())), q = rnd(1, r - l);
            const string w = t.substr(l, r - l);
            std::size_t repetition = 1;
            while (w.size() % repetition || !is_period(w, repetition)) ++repetition;
            check(periods.is_period(l, r, q) == is_period(w, q) && periods.minimum_repetition_period(l, r) == int(repetition) &&
                  periods.repetition_count(l, r) == int(w.size() / repetition), "substring period");
            check(thrown([&] { (void)periods.is_period(l, r, r - l + 1); }) == "invalid_argument", "period too long");
        }
        // 複数文字列の比較
        vector<string> strings;
        for (int k = rnd(1, 3); k-- > 0;) strings.push_back(word(0, 6, alpha));
        cp::MultiStringCompare compare(strings);
        for (int k = 0; k < 4; ++k) {
            const int a = rnd(0, int(strings.size()) - 1), bb = rnd(0, int(strings.size()) - 1), l = rnd(0, int(strings[a].size())), r = rnd(l, int(strings[a].size()));
            const int x = rnd(0, int(strings[bb].size())), y = rnd(x, int(strings[bb].size()));
            const string u = strings[a].substr(l, r - l), v = strings[bb].substr(x, y - x);
            std::size_t common = 0;
            while (common < u.size() && common < v.size() && u[common] == v[common]) ++common;
            check(compare.lcp(a, l, r, bb, x, y) == int(common) && compare.compare(a, l, r, bb, x, y) == (u < v ? -1 : u > v ? 1 : 0), "multi string compare");
        }
        check(thrown([&] { (void)compare.lcp(int(strings.size()), 0, 0, 0, 0, 0); }) == "out_of_range", "string ID out of range");
    }
}

// ---- 照合・ハッシュ・border・Semi-local LCS -------------------------------------------------------------------
void matching(int trials) {
    for (int trial = 0; trial < trials; ++trial) {
        // ワイルドカード照合（両方の ? が任意の 1 byte に一致）
        const string wt = word(0, 14, "ab?"), wp = word(0, 5, "a?");
        vector<int> want;
        for (int i = 0; i + int(wp.size()) <= int(wt.size()); ++i) {
            bool ok = true;
            for (std::size_t k = 0; k < wp.size() && ok; ++k) ok = wp[k] == '?' || wt[i + k] == '?' || wp[k] == wt[i + k];
            if (ok) want.push_back(i);
        }
        check(cp::wildcard_pattern_matching(wt, wp) == want, "wildcard matching");
        // Border Tree・周期・Online Z
        const string bt = word(0, 12, vector<string>{"ab", "a", "aab"}[rnd(0, 2)]);
        cp::BorderTree tree(bt);
        for (int k = 0; k <= int(bt.size()); ++k) {
            int border = 0;
            for (int len = k - 1; len > 0 && !border; --len) if (bt.compare(0, len, bt, k - len, len) == 0) border = len;
            check(tree.parent(k) == border, "border tree parent");
        }
        const int prefix = rnd(0, int(bt.size()));
        vector<int> borders, periods;
        for (int len = 1; len < prefix; ++len) if (bt.compare(0, len, bt, prefix - len, len) == 0) borders.push_back(len);
        for (auto it = borders.rbegin(); it != borders.rend(); ++it) periods.push_back(prefix - *it);
        if (prefix) periods.push_back(prefix);
        check(tree.borders(prefix) == borders && tree.periods(prefix) == periods, "border tree borders/periods");
        for (int len = 0; len <= prefix; ++len)
            check(tree.is_border(len, prefix) == (len == 0 || len == prefix || std::count(borders.begin(), borders.end(), len)), "border tree is_border");
        const auto counts = tree.prefix_occurrences();
        for (int k = 1; k <= int(bt.size()); ++k) check(counts[k] == occurrences(bt, bt.substr(0, k)).size(), "border tree prefix_occurrences");
        check(cp::string_periods(bt) == tree.periods(int(bt.size())), "string_periods");
        cp::OnlineZ z(bt);
        string current = bt;
        for (int k = rnd(0, 4); k-- > 0;) {
            const char c = "ab"[rnd(0, 1)];
            z.append(static_cast<unsigned char>(c));
            current.push_back(c);
            const auto naive = z_naive(current);
            for (int i = 0; i <= int(current.size()); ++i) check(z.query(i) == (i < int(current.size()) ? naive[i] : 0), "online Z query");
            check(z.values() == naive, "online Z values");
        }
        // Semi-local LCS：すべての区間を LCS の DP と比べる
        const string a = word(0, 6, "abc"), b = word(0, 6, "abc");
        cp::SemiLocalLCS semi(a, b);
        cp::PrefixSubstringLCS prefixes(a, b);
        for (int l = 0; l <= int(b.size()); ++l)
            for (int r = l; r <= int(b.size()); ++r) {
                check(semi.string_substring(l, r) == lcs(a, b.substr(l, r - l)), "string_substring");
                for (int i = 0; i <= int(a.size()); ++i) check(prefixes.query(i, l, r) == lcs(a.substr(0, i), b.substr(l, r - l)), "prefix substring LCS");
            }
        for (int l = 0; l <= int(a.size()); ++l)
            for (int r = l; r <= int(a.size()); ++r) check(semi.substring_string(l, r) == lcs(a.substr(l, r - l), b), "substring_string");
        for (int i = 0; i <= int(a.size()); ++i)
            for (int j = 0; j <= int(b.size()); ++j) {
                check(semi.prefix_suffix(i, j) == lcs(a.substr(0, i), b.substr(j)), "prefix_suffix");
                check(semi.suffix_prefix(i, j) == lcs(a.substr(i), b.substr(0, j)), "suffix_prefix");
            }
        // 二次元ハッシュ：定義どおりの多項式（行の中は column_base、行どうしは row_base）
        const std::uint32_t rb = std::uint32_t(rnd(257, 100000)), cb = std::uint32_t(rnd(257, 100000));
        const int columns = rnd(0, 3);
        vector<string> grid;
        for (int k = rnd(0, 3); k-- > 0;) grid.push_back(word(columns, columns, "ab"));
        cp::RollingHash2D h(grid, rb, cb);
        const int height = h.height(), width = h.width(); // 行が 0 個なら幅も 0
        const int top = rnd(0, height), bottom = rnd(top, height), left = rnd(0, width), right = rnd(left, width);
        cp::RollingHash2D::Hash direct{0, 0};
        if (top < bottom && left < right)
            for (int m = 0; m < 2; ++m) {
                std::uint64_t value = 0;
                for (int i = top; i < bottom; ++i) {
                    std::uint64_t row = 0;
                    for (int j = left; j < right; ++j) row = (row * cb + static_cast<unsigned char>(grid[i][j]) + 1) % cp::RollingHash2D::moduli[m];
                    value = (value * rb + row) % cp::RollingHash2D::moduli[m];
                }
                direct[m] = std::uint32_t(value);
            }
        check(h.get(top, bottom, left, right) == direct, "2D hash");
        check(thrown([&] { (void)h.get(top, height + 1, left, right); }) == "out_of_range", "2D hash range");
        // 動的ハッシュ：std::string の操作と RollingHash
        const std::uint32_t base = std::uint32_t(rnd(257, 100000));
        string seq = word(0, 6, "ab");
        cp::DynamicRollingHash dyn(seq, base);
        for (int k = rnd(0, 8); k-- > 0;) {
            const int kind = rnd(0, 3);
            if (kind == 0) { const int p = rnd(0, int(seq.size())); const char c = "ab"[rnd(0, 1)]; dyn.insert(p, static_cast<unsigned char>(c)); seq.insert(seq.begin() + p, c); }
            else if (kind == 1 && !seq.empty()) { const int p = rnd(0, int(seq.size()) - 1); dyn.erase(p); seq.erase(seq.begin() + p); }
            else if (kind == 2) { const int l = rnd(0, int(seq.size())), r = rnd(l, int(seq.size())); dyn.reverse(l, r); std::reverse(seq.begin() + l, seq.begin() + r); }
            else if (!seq.empty()) { const int p = rnd(0, int(seq.size()) - 1); const char c = "ab"[rnd(0, 1)]; dyn.set(p, static_cast<unsigned char>(c)); seq[p] = c; }
            const int l = rnd(0, int(seq.size())), r = rnd(l, int(seq.size()));
            check(dyn.str() == seq && dyn.get(l, r) == cp::RollingHash(seq, base).get(l, r), "dynamic rolling hash");
            const int x = rnd(0, int(seq.size())), y = rnd(x, int(seq.size()));
            std::size_t common = 0;
            while (common < std::size_t(r - l) && common < std::size_t(y - x) && seq[l + common] == seq[x + common]) ++common;
            check(dyn.lcp(dyn, l, r, x, y) == int(common), "dynamic hash lcp");
        }
        check(thrown([&] { dyn.erase(dyn.size()); }) == "out_of_range", "dynamic hash erase range");
    }
}

void exceptions() {
    const auto expect = [](const string& kind, const string& what, auto&& f) { check(thrown(f) == kind, what + ": " + kind); };
    expect("invalid_argument", "subsequence modulus 0", [] { (void)cp::distinct_subsequences("ab", 0); });
    expect("out_of_range", "subsequence start", [] { (void)cp::SubsequenceAutomaton("ab").match("a", 3); });
    expect("invalid_argument", "FM sample rate", [] { cp::FMIndex fm("ab", 0); });
    expect("invalid_argument", "restore LZ77 source", [] { (void)cp::restore_lz77({{0, 1, 0}}); });
    expect("length_error", "restore LZ77 budget", [] { (void)cp::restore_lz77({{-1, 1, 'a'}, {0, 5, 0}}, 3); });
    expect("invalid_argument", "inverse BWT terminator", [] { (void)cp::inverse_burrows_wheeler({{1, 2}, 0}); });
    expect("invalid_argument", "2D hash rows", [] { cp::RollingHash2D h({"ab", "c"}); });
    expect("invalid_argument", "2D hash base", [] { cp::RollingHash2D h({"ab"}, 256); });
    expect("invalid_argument", "dynamic hash base", [] { cp::DynamicRollingHash d("ab", 100); });
    expect("out_of_range", "border tree prefix", [] { (void)cp::BorderTree("ab").parent(3); });
    expect("out_of_range", "online Z position", [] { (void)cp::OnlineZ("ab").query(3); });
    expect("out_of_range", "semi-local interval", [] { (void)cp::SemiLocalLCS("ab", "ba").string_substring(0, 3); });
    expect("length_error", "prefix-substring LCS budget", [] { cp::PrefixSubstringLCS p("abc", "abc", 5); });
    expect("out_of_range", "substring period interval", [] { (void)cp::SubstringPeriodIndex("ab").minimum_repetition_period(1, 3); });
    expect("out_of_range", "multi string interval", [] { (void)cp::MultiStringCompare({"ab"}).lcp(0, 0, 3, 0, 0, 1); });
    expect("out_of_range", "deque pop_back on empty", [] { cp::DoubleEndedEertree e; (void)e.pop_back(); });
}
} // namespace

int main() {
    automata(2800);
    palindromes(2000);
    indexes(2400);
    matching(1000);
    exceptions();
    std::cout << "string_algorithm random test: " << checks << " checks passed\n";
}
