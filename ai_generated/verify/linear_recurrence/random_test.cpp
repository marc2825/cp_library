// linear_recurrence/ の拡張 10 件（3.18 の基本 4 件以外）を、素朴な別実装と乱択で比べる。
// NTT を使う関数は法 17・97・998244353（fps_max_size は 8・16・2^22）で、容量の境目と例外の種類も確かめる。
// 体の演算だけの関数（P-recursive・Holonomic の推定・BM）は法 2・3・5・7 でも比べる。Reeds–Sloane は合成数の法で、
// 全探索の最短長と比べる。verify/run_linear_recurrence.py が debug/release（と --sanitize）で実行する。
#include <algorithm>
#include <climits>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>
#include "linear_recurrence/all.hpp"

namespace {
using ll = long long;
using u64 = std::uint64_t;
using V = std::vector<int>;
using VV = std::vector<V>;
std::mt19937_64 rng(318);
std::size_t checks = 0;

void check(bool ok, const std::string& what) {
    ++checks;
    if (!ok) {
        std::cerr << "FAILED: " << what << "\n";
        std::exit(1);
    }
}
// 例外の種類を文字で返す（"" は例外なし）
template <class F> std::string thrown(F&& f) {
    try {
        f();
    } catch (const std::invalid_argument&) {
        return "invalid_argument";
    } catch (const std::domain_error&) {
        return "domain_error";
    } catch (const std::length_error&) {
        return "length_error";
    } catch (const std::exception& e) {
        return std::string("other: ") + e.what();
    }
    return "";
}
ll uniform(ll lo, ll hi) { return std::uniform_int_distribution<ll>(lo, hi)(rng); }
std::size_t size_up_to(std::size_t n) { return std::size_t(uniform(0, ll(n))); }
int any_int() {
    static const int edge[] = {INT_MIN, INT_MAX, -1, 0, 1, 998244353, -998244353};
    return uniform(0, 4) ? int(uniform(INT_MIN, INT_MAX)) : edge[uniform(0, 6)];
}
std::string show(const V& a) {
    std::string s = "[";
    for (std::size_t i = 0; i < a.size(); ++i) s += (i ? " " : "") + std::to_string(a[i]);
    return s + "]";
}

// ---- 素朴な F_p の演算 --------------------------------------------------------------------------------
template <int P> struct Naive {
    static int norm(ll x) { x %= P; return int(x < 0 ? x + P : x); }
    static int mul(int a, int b) { return int(ll(a) * b % P); }
    static int power(int a, u64 e) {
        int r = 1 % P;
        for (a = norm(a); e; e >>= 1, a = mul(a, a))
            if (e & 1) r = mul(r, a);
        return r;
    }
    static int inv(int a) { return power(a, P - 2); }
    static int element() { return int(uniform(0, P - 1)); }
    // 小さい値・0・法の境目を多めに混ぜる
    static int small() { return uniform(0, 3) ? int(uniform(-3, 3)) : any_int(); }
    static V smalls(std::size_t n) {
        V a(n);
        for (auto& x : a) x = small();
        return a;
    }
    static V prefix(const V& a, std::size_t n) {
        V b(n);
        for (std::size_t i = 0; i < std::min(n, a.size()); ++i) b[i] = norm(a[i]);
        return b;
    }
    static V trim(V a) {
        for (auto& x : a) x = norm(x);
        while (!a.empty() && !a.back()) a.pop_back();
        return a;
    }
    static V add(const V& a, const V& b) {
        V c(std::max(a.size(), b.size()));
        for (std::size_t i = 0; i < c.size(); ++i) c[i] = norm(ll(i < a.size() ? norm(a[i]) : 0) + (i < b.size() ? norm(b[i]) : 0));
        return c;
    }
    static V neg(const V& a) {
        V b(a.size());
        for (std::size_t i = 0; i < a.size(); ++i) b[i] = norm(-ll(norm(a[i])));
        return b;
    }
    static V multiply(const V& a, const V& b) {
        if (a.empty() || b.empty()) return {};
        V c(a.size() + b.size() - 1);
        for (std::size_t i = 0; i < a.size(); ++i)
            for (std::size_t j = 0; j < b.size(); ++j) c[i + j] = norm(c[i + j] + ll(norm(a[i])) * norm(b[j]));
        return c;
    }
    static V multiply(const V& a, const V& b, std::size_t n) { return prefix(multiply(a, b), n); }
    static int evaluate(const V& a, ll x) {
        int r = 0;
        for (std::size_t i = a.size(); i-- > 0;) r = norm(ll(mul(r, norm(x))) + norm(a[i]));
        return r;
    }
    static std::pair<V, V> divmod(V a, V b) {
        a = trim(a), b = trim(b);
        if (a.size() < b.size()) return {{}, a};
        V q(a.size() - b.size() + 1);
        const int c = inv(b.back());
        for (std::size_t i = q.size(); i-- > 0;) {
            q[i] = mul(a[i + b.size() - 1], c);
            for (std::size_t j = 0; j < b.size(); ++j) a[i + j] = norm(a[i + j] - ll(mul(q[i], b[j])));
        }
        return {trim(q), trim(a)};
    }
    static V gcd(V a, V b) {
        a = trim(a), b = trim(b);
        while (!b.empty()) {
            auto r = divmod(a, b).second;
            a = b, b = r;
        }
        return a.empty() ? a : multiply(a, {inv(a.back())});
    }
    // 形式的冪級数（mod x^n）。定義どおりの係数の漸化式
    static V series_inv(const V& a, std::size_t n) {
        V b(n);
        if (!n) return b;
        const int c = inv(norm(a[0]));
        for (std::size_t i = 0; i < n; ++i) {
            ll s = i ? 0 : 1;
            for (std::size_t j = 1; j <= i && j < a.size(); ++j) s -= ll(norm(a[j])) * b[i - j] % P;
            b[i] = mul(norm(s), c);
        }
        return b;
    }
    static V series_exp(const V& a, std::size_t n) {  // a[0] = 0, n - 1 < P
        V b(n);
        if (!n) return b;
        b[0] = 1;
        for (std::size_t i = 1; i < n; ++i) {
            ll s = 0;
            for (std::size_t j = 1; j <= i && j < a.size(); ++j) s += ll(mul(norm(ll(j)), norm(a[j]))) * b[i - j] % P;
            b[i] = mul(norm(s), inv(norm(ll(i))));
        }
        return b;
    }
    static V series_log(const V& a, std::size_t n) {  // a[0] = 1, n - 1 < P
        if (!n) return {};
        V d(n);
        for (std::size_t i = 1; i < std::min(a.size(), n + 1); ++i) d[i - 1] = mul(norm(ll(i)), norm(a[i]));
        auto q = multiply(d, series_inv(a, n), n);
        V b(n);
        for (std::size_t i = 1; i < n; ++i) b[i] = mul(q[i - 1], inv(norm(ll(i))));
        return b;
    }
    // 掃き出しによる階数
    static std::size_t rank(VV m) {
        std::size_t r = 0;
        const std::size_t cols = m.empty() ? 0 : m[0].size();
        for (std::size_t c = 0; c < cols && r < m.size(); ++c) {
            std::size_t pivot = r;
            while (pivot < m.size() && !norm(m[pivot][c])) ++pivot;
            if (pivot == m.size()) continue;
            std::swap(m[r], m[pivot]);
            const int s = inv(norm(m[r][c]));
            for (auto& x : m[r]) x = mul(norm(x), s);
            for (std::size_t i = 0; i < m.size(); ++i)
                if (i != r && norm(m[i][c])) {
                    const int f = norm(m[i][c]);
                    for (std::size_t j = 0; j < cols; ++j) m[i][j] = norm(norm(m[i][j]) - ll(mul(f, norm(m[r][j]))));
                }
            ++r;
        }
        return r;
    }
    // s[t] = Σ_{j<m} c[j]·s[t−1−j]（t = m..N−1）を満たす c があるか（拡大係数行列の階数で判定）
    static bool fits_length(const V& s, std::size_t m) {
        if (s.size() <= m) return true;
        VV a, b;
        for (std::size_t t = m; t < s.size(); ++t) {
            V row(m);
            for (std::size_t j = 0; j < m; ++j) row[j] = norm(s[t - 1 - j]);
            auto aug = row;
            aug.push_back(norm(s[t]));
            a.push_back(row), b.push_back(aug);
        }
        return m == 0 ? std::all_of(s.begin(), s.end(), [](int x) { return !norm(x); }) : rank(a) == rank(b);
    }
    // P-recursive 数列を 1 項ずつ。p.back() が t で 0 になれば -1 を返す（a は途中まで）
    static ll recurrence(const V& initial, const VV& p, std::size_t count, V& a) {
        const auto r = initial.size();
        a.assign(count, 0);
        for (std::size_t i = 0; i < std::min(count, r); ++i) a[i] = norm(initial[i]);
        for (std::size_t i = r; i < count; ++i) {
            const auto t = i - r;
            ll s = 0;
            for (std::size_t j = 0; j < r; ++j) s += ll(evaluate(p[j], ll(t))) * a[t + j] % P;
            const int lead = evaluate(p.back(), ll(t));
            if (!lead) return ll(t);
            a[i] = mul(norm(-s), inv(lead));
        }
        return -1;
    }
};

// ---- 体の演算だけの関数（法 2・3・5・7・17・97・998244353）--------------------------------------------
template <int P> struct FieldTests {
    using N = Naive<P>;

    static void p_recursive() {
        for (int trial = 0; trial < 300; ++trial) {
            const std::size_t r = std::size_t(uniform(0, 3)), count = size_up_to(30);
            VV p(r + 1);
            for (auto& x : p) x = N::smalls(size_up_to(3));
            if (uniform(0, 2)) p.back() = {int(uniform(1, 5)), int(uniform(0, 2))};
            V initial = N::smalls(uniform(0, 9) ? r : size_up_to(4));
            const auto what = "p_recursive_prefix mod " + std::to_string(P) + " r=" + std::to_string(r) + " count=" + std::to_string(count);
            V got;
            const auto kind = thrown([&] { got = cp::p_recursive_prefix<P>(initial, p, count); });
            if (p.size() < 2 || initial.size() != p.size() - 1) {
                check(kind == "invalid_argument", what + " shape " + kind);
                continue;
            }
            V want;
            const ll bad = N::recurrence(initial, p, count, want);
            if (bad >= 0) {
                check(kind == "domain_error", what + " leading vanishes " + kind);
                continue;
            }
            check(kind.empty() && got == want, what + " " + kind + " " + show(got) + " vs " + show(want));
            // 関係式そのもの：Σ p[j](t)·a[t+j] = 0
            for (std::size_t t = 0; t + r < count; ++t) {
                ll s = 0;
                for (std::size_t j = 0; j <= r; ++j) s += ll(N::evaluate(p[j], ll(t))) * got[t + j] % P;
                check(N::norm(s) == 0, what + " relation at t=" + std::to_string(t));
            }
        }
        if (P == 998244353) {  // 階乗：a[t+1] = (t+1)·a[t]
            const auto f = cp::p_recursive_prefix<P>({1}, {{-1, -1}, {1}}, 13);
            ll x = 1;
            for (int i = 0; i < 13; ++i) check(f[i] == int(x % P), "factorial " + std::to_string(i)), x *= i + 1;
        }
    }

    static void infer() {
        for (int trial = 0; trial < 250; ++trial) {
            const std::size_t order = std::size_t(uniform(0, 2)), degree = std::size_t(uniform(0, 2));
            const std::size_t columns = (order + 1) * (degree + 1);
            std::size_t length = uniform(0, 5) ? order + columns - 1 + size_up_to(4) : size_up_to(order + columns);
            V samples;
            if (uniform(0, 1) && order) {  // 本当に P-recursive な列（推定できるはず）
                VV p(order + 1);
                for (auto& x : p) x = N::smalls(degree + 1);
                p.back() = {1};
                if (degree) p.back().push_back(int(uniform(0, 2)));
                V a;
                if (N::recurrence(N::smalls(order), p, length, a) >= 0) continue;
                samples = a;
            } else {
                samples = N::smalls(length);
            }
            const auto what = "infer_holonomic mod " + std::to_string(P) + " order=" + std::to_string(order) + " degree=" + std::to_string(degree) + " " + show(samples);
            std::optional<VV> got;
            const auto kind = thrown([&] { got = cp::infer_holonomic<P>(samples, order, degree); });
            if (!order || samples.size() < order || samples.size() - order < columns - 1) {
                check(kind == "invalid_argument", what + " " + kind);
                continue;
            }
            check(kind.empty(), what + " " + kind);
            const std::size_t rows = samples.size() - order;
            VV m(rows, V(columns)), head(rows, V(columns - (degree + 1)));
            for (std::size_t t = 0; t < rows; ++t)
                for (std::size_t j = 0; j <= order; ++j)
                    for (std::size_t k = 0; k <= degree; ++k) {
                        const int v = N::mul(N::norm(samples[t + j]), N::power(N::norm(ll(t)), k));
                        m[t][j * (degree + 1) + k] = v;
                        if (j < order) head[t][j * (degree + 1) + k] = v;
                    }
            if (!got) {
                // 解がない ⇔ 最後のブロックの列が残りの列と独立
                check(N::rank(m) == N::rank(head) + degree + 1, what + " nullopt but a relation exists");
                continue;
            }
            const auto& p = *got;
            check(p.size() == order + 1 && !p.back().empty(), what + " shape");
            for (const auto& x : p) check(x.size() <= degree + 1 && (x.empty() || x.back()), what + " trimmed degree");
            for (std::size_t t = 0; t < rows; ++t) {
                ll s = 0;
                for (std::size_t j = 0; j <= order; ++j) s += ll(N::evaluate(p[j], ll(t))) * N::norm(samples[t + j]) % P;
                check(N::norm(s) == 0, what + " relation at t=" + std::to_string(t));
            }
        }
    }

    static void berlekamp() {
        for (int trial = 0; trial < 300; ++trial) {
            V s = N::smalls(size_up_to(14));
            if (uniform(0, 2) == 0) {  // 短い漸化式の列
                const std::size_t d = size_up_to(4);
                V c = N::smalls(d), a = N::smalls(d);
                for (std::size_t i = d; i < s.size() + d; ++i) {
                    ll x = 0;
                    for (std::size_t j = 0; j < d; ++j) x += ll(N::norm(c[j])) * N::norm(a[i - 1 - j]) % P;
                    a.push_back(N::norm(x));
                }
                s.assign(a.begin(), a.begin() + std::min(a.size(), s.size()));
            }
            const auto c = cp::berlekamp_massey<P>(s);
            const auto what = "berlekamp_massey mod " + std::to_string(P) + " " + show(s);
            for (std::size_t t = c.size(); t < s.size(); ++t) {
                ll x = 0;
                for (std::size_t j = 0; j < c.size(); ++j) x += ll(c[j]) * N::norm(s[t - 1 - j]) % P;
                check(N::norm(x) == N::norm(s[t]), what + " fits at " + std::to_string(t));
            }
            check(c.empty() || !N::fits_length(s, c.size() - 1), what + " not minimal: " + show(c));
            // 延長：観測の範囲は観測そのもの、その先は BM の式で 1 項ずつ
            V ext(s.begin(), s.end());
            for (auto& x : ext) x = N::norm(x);
            while (ext.size() < s.size() + 20) {
                ll x = 0;
                for (std::size_t j = 0; j < c.size(); ++j) x += ll(c[j]) * ext[ext.size() - 1 - j] % P;
                ext.push_back(c.empty() ? 0 : N::norm(x));
            }
            for (std::size_t n = 0; n < ext.size(); ++n) check(cp::linear_recurrence_from_prefix<P>(s, n) == ext[n], what + " from_prefix " + std::to_string(n));
        }
    }

    static void run() {
        p_recursive();
        infer();
        berlekamp();
    }
};

// ---- NTT を使う関数（法 17・97・998244353）-------------------------------------------------------------
template <int P, int R> struct NttTests {
    using N = Naive<P>;
    static constexpr std::size_t L = cp::fps_max_size<P, R>();
    // 法 998244353 では L = 2^22 なので、容量の境目は L を超える長さだけ試す（素朴な計算が重いため）
    static constexpr bool small_capacity = L <= 64;

    static std::size_t precision() { return uniform(0, 5) ? size_up_to(std::min<std::size_t>(L, 14)) : small_capacity ? L + size_up_to(2) : L + 1; }
    static V factorials(std::size_t n) {
        V f(n);
        for (std::size_t i = 0; i < n; ++i) f[i] = i ? N::mul(f[i - 1], N::norm(ll(i))) : 1;
        return f;
    }
    static V to_ordinary(const V& a) {
        const auto f = factorials(a.size());
        V b(a.size());
        for (std::size_t i = 0; i < a.size(); ++i) b[i] = N::mul(N::norm(a[i]), N::inv(f[i]));
        return b;
    }
    static V from_ordinary(const V& a) {
        const auto f = factorials(a.size());
        V b(a.size());
        for (std::size_t i = 0; i < a.size(); ++i) b[i] = N::mul(N::norm(a[i]), f[i]);
        return b;
    }

    static void egf() {
        for (int trial = 0; trial < 300; ++trial) {
            V a = N::smalls(size_up_to(10)), b = N::smalls(size_up_to(10));
            const int op = int(uniform(0, 3));
            if (op == 1 && !a.empty() && uniform(0, 1)) a[0] = 1;
            if (op == 2 && !a.empty() && uniform(0, 2)) a[0] = 1;
            if (op == 3 && !a.empty() && uniform(0, 2)) a[0] = 0;
            const std::size_t n = precision();
            const auto what = "egf op " + std::to_string(op) + " mod " + std::to_string(P) + " n=" + std::to_string(n) + " " + show(a);
            V got;
            const auto kind = thrown([&] {
                got = op == 0 ? cp::egf_multiply<P, R>(a, b, n) : op == 1 ? cp::egf_inv<P, R>(a, n) : op == 2 ? cp::egf_log<P, R>(a, n) : cp::egf_exp<P, R>(a, n);
            });
            if (n > L) {
                check(kind == "length_error", what + " capacity " + kind);
                continue;
            }
            const V oa = to_ordinary(N::prefix(a, std::min(n, a.size()))), ob = to_ordinary(N::prefix(b, std::min(n, b.size())));
            const int a0 = oa.empty() ? 0 : oa[0];
            std::string want_kind;
            if (n && op == 1 && !a0) want_kind = "domain_error";
            if (n && op == 2 && a0 != 1) want_kind = "domain_error";
            if (n && op == 3 && a0) want_kind = "domain_error";
            check(kind == want_kind, what + " kind " + kind + " vs " + want_kind);
            if (!kind.empty()) continue;
            const V o = op == 0 ? N::multiply(oa, ob, n) : op == 1 ? N::series_inv(oa, n) : op == 2 ? N::series_log(oa, n) : N::series_exp(oa, n);
            check(got == from_ordinary(o), what + " " + show(got));
        }
        // 変換だけの関数：k! が逆元を持たない長さ（> 法）は domain_error
        for (std::size_t n = 0; n <= 20; ++n) {
            const V a = N::smalls(n);
            const auto what = "egf conversions mod " + std::to_string(P) + " n=" + std::to_string(n);
            V to, from;
            const auto k1 = thrown([&] { to = cp::egf_to_ordinary<P>(a); }), k2 = thrown([&] { from = cp::egf_from_ordinary<P>(a); });
            if (n > std::size_t(P)) {
                check(k1 == "domain_error" && k2 == "domain_error", what + " " + k1 + " " + k2);
                continue;
            }
            check(k1.empty() && k2.empty() && to == to_ordinary(a) && from == from_ordinary(a), what);
            check(cp::egf_from_ordinary<P>(to) == N::prefix(a, n), what + " round trip");
        }
    }

    static void coefficients() {
        for (int trial = 0; trial < 300; ++trial) {
            V p = N::smalls(size_up_to(6)), q = N::smalls(size_up_to(6));
            if (!q.empty() && uniform(0, 3)) q[0] = int(uniform(1, 4));
            const std::size_t n = precision();
            const auto what = "generating_function_coefficients mod " + std::to_string(P) + " n=" + std::to_string(n) + " " + show(p) + "/" + show(q);
            V got;
            const auto kind = thrown([&] { got = cp::generating_function_coefficients<P, R>(p, q, n); });
            std::string want_kind;
            if (n > L) want_kind = "length_error";
            else if (n && (q.empty() || !N::norm(q[0]))) want_kind = "domain_error";
            check(kind == want_kind, what + " kind " + kind);
            if (kind.empty()) check(got == N::multiply(p, N::series_inv(q, n), n), what + " " + show(got));
        }
        for (int trial = 0; trial < 300; ++trial) {
            VV factors(size_up_to(6));
            for (auto& f : factors) f = N::smalls(size_up_to(5));
            const std::size_t degree = uniform(0, 5) ? size_up_to(std::min<std::size_t>(L - 1, 12)) : L - 1 + size_up_to(1);
            const auto what = "product_coefficient mod " + std::to_string(P) + " degree=" + std::to_string(degree);
            int got = -1;
            const auto kind = thrown([&] { got = cp::product_coefficient<P, R>(factors, degree); });
            if (degree >= L) {
                check(kind == "length_error", what + " capacity " + kind);
                continue;
            }
            V all{1};
            for (const auto& f : factors) all = N::multiply(all, f);
            check(kind.empty() && got == (degree < all.size() ? all[degree] : 0), what + " " + kind + " " + std::to_string(got));
        }
    }

    // P/Q の級数の先頭 n 項
    static V series(const V& p, const V& q, std::size_t n) { return N::multiply(p, N::series_inv(q, n), n); }
    static void check_reduced(const cp::RationalGeneratingFunction<P, R>& f, const V& p, const V& q, const std::string& what) {
        const auto& num = f.numerator();
        const auto& den = f.denominator();
        check(num == N::trim(num) && den == N::trim(den) && !den.empty() && den[0] == 1, what + " normalized");
        check(N::gcd(num, den) == V{1}, what + " reduced: " + show(num) + "/" + show(den));
        // 同じ有理式：num·q = p·den
        check(N::trim(N::multiply(num, q)) == N::trim(N::multiply(p, den)), what + " same function");
        const auto want = series(p, q, 30);
        for (std::size_t k = 0; k < 30; ++k) check(f.coefficient(k) == want[k], what + " coefficient " + std::to_string(k));
        const std::size_t count = size_up_to(std::min<std::size_t>(L, 12));
        check(f.prefix(count) == N::prefix(want, count), what + " prefix");
        check(thrown([&] { f.prefix(L + 1); }) == "length_error", what + " prefix capacity");
    }
    static void rational() {
        auto make = [&](std::size_t n) {
            V q = N::smalls(size_up_to(n));
            if (!q.empty() && uniform(0, 4)) q[0] = int(uniform(1, 4));
            return q;
        };
        for (int trial = 0; trial < 200; ++trial) {
            V p = N::smalls(size_up_to(4)), q = make(4);
            if (uniform(0, 2) == 0 && !q.empty()) {  // 共通因子を入れて約分を起こす
                const V g{int(uniform(1, 4)), int(uniform(-3, 3))};
                p = N::multiply(N::prefix(p, std::min<std::size_t>(p.size(), 2)), g), q = N::multiply(N::prefix(q, std::min<std::size_t>(q.size(), 2)), g);
            }
            const auto what = "RationalGeneratingFunction mod " + std::to_string(P) + " " + show(p) + "/" + show(q);
            const bool bad = N::trim(q).empty() || !N::norm(q[0]);
            std::optional<cp::RationalGeneratingFunction<P, R>> f;
            const auto kind = thrown([&] { f.emplace(p, q); });
            check(kind == (bad ? "domain_error" : ""), what + " " + kind);
            if (!f) continue;
            check_reduced(*f, p, q, what);
            V p2 = N::smalls(size_up_to(4)), q2 = make(4);
            if (N::trim(q2).empty() || !N::norm(q2[0])) q2 = {1, int(uniform(-2, 2))};
            const cp::RationalGeneratingFunction<P, R> g(p2, q2);
            check_reduced(*f + g, N::add(N::multiply(p, q2), N::multiply(p2, q)), N::multiply(q, q2), what + " + " + show(p2) + "/" + show(q2));
            check_reduced(*f * g, N::multiply(p, p2), N::multiply(q, q2), what + " * " + show(p2) + "/" + show(q2));
        }
        // 約分の gcd は fps_max_size を超える長さで length_error
        check(thrown([] { cp::RationalGeneratingFunction<P, R>(V(L + 1, 1), {1}); }) == "length_error", "rational capacity");
    }

    static void geometric() {
        auto direct = [](const V& poly, int r, u64 count) {
            ll s = 0, w = 1;
            for (u64 k = 0; k < count; ++k) s = (s + ll(N::evaluate(poly, ll(k % P))) * w) % P, w = w * N::norm(r) % P;
            return int(s);
        };
        for (int trial = 0; trial < 300; ++trial) {
            V poly = N::smalls(uniform(0, 5) || !small_capacity ? size_up_to(std::min<std::size_t>(L - 2, 6)) : L - 3 + size_up_to(3));
            const int ratio = uniform(0, 3) ? int(uniform(-3, 3)) : any_int();
            const bool huge = (P == 17 || P == 97) && uniform(0, 2) == 0;
            const u64 count = huge ? (uniform(0, 1) ? ~u64(0) : u64(rng())) : u64(size_up_to(60));
            const auto what = "polynomial_geometric_sum mod " + std::to_string(P) + " " + show(poly) + " r=" + std::to_string(ratio) + " count=" + std::to_string(count);
            int got = -1;
            const auto kind = thrown([&] { got = cp::polynomial_geometric_sum<P, R>(poly, ratio, count); });
            const auto t = N::trim(poly);
            if (count && !t.empty() && t.size() >= L - 1) {
                check(kind == "length_error", what + " capacity " + kind);
                continue;
            }
            int want;
            if (!huge) want = direct(poly, ratio, count);
            else if (!N::norm(ratio)) want = N::evaluate(poly, 0);  // r^0 = 1、それ以降 0
            else {  // P(k)·r^k は周期 P(P−1)
                const u64 period = u64(P) * (P - 1);
                want = N::norm(ll(N::mul(N::norm(ll(count / period % P)), direct(poly, ratio, period))) + direct(poly, ratio, count % period));
            }
            check(kind.empty() && got == want, what + " " + kind + " " + std::to_string(got) + " vs " + std::to_string(want));
        }
        if (P == 998244353) {  // Σ_{k<count} k = count(count−1)/2 を count = 2^64 − 1 で
            const u64 c = ~u64(0);  // c は奇数なので c(c − 1)/2 = c·((c − 1)/2)
            check(cp::polynomial_geometric_sum<P, R>({0, 1}, 1, c) == N::mul(int(c % P), int((c - 1) / 2 % P)), "geometric sum of k up to 2^64 - 1");
        }
    }

    // polynomial_matrix_prefix_product が投げる条件（block 法の容量と予算）
    static bool block_fails(u64 count, std::size_t degree, std::size_t budget) {
        if (!count || !degree) return false;
        const u64 block = std::max<u64>(1, u64(std::sqrt((long double)count / degree)));
        const u64 blocks = count / block;
        return block > budget / degree || block * degree >= u64(P) || block * degree + 1 > L || blocks > budget || blocks >= L;
    }
    static void holonomic() {
        for (int trial = 0; trial < 300; ++trial) {
            const std::size_t r = std::size_t(uniform(0, 2));
            VV p(uniform(0, 9) ? r + 1 : size_up_to(3));
            for (auto& x : p) x = N::smalls(size_up_to(3));
            if (!p.empty() && uniform(0, 2)) p.back() = {int(uniform(1, 9)), int(uniform(0, 1))};
            const V initial = N::smalls(r);
            const u64 index = uniform(0, 4) ? u64(size_up_to(200)) : u64(size_up_to(3000));
            static const std::size_t budgets[] = {0, 1, 2, 4, 16, 64, 65536};
            const std::size_t budget = budgets[uniform(0, 6)];
            const auto what = "holonomic_nth mod " + std::to_string(P) + " r=" + std::to_string(r) + " index=" + std::to_string(index) + " budget=" + std::to_string(budget);
            int got = -1;
            const auto kind = thrown([&] { got = cp::holonomic_nth<P, R>(initial, p, index, budget); });
            if (initial.empty() || p.size() != r + 1) {
                check(kind == "invalid_argument", what + " shape " + kind);
                continue;
            }
            if (index < r) {
                check(kind.empty() && got == N::norm(initial[index]), what + " initial");
                continue;
            }
            std::size_t matrix_degree = 0;  // 分子の行列：下の行は −p[j]、r ≥ 2 なら上の副対角に p[r]
            for (std::size_t j = 0; j < (r >= 2 ? r + 1 : r); ++j) {
                const auto t = N::trim(p[j]);
                if (!t.empty()) matrix_degree = std::max(matrix_degree, t.size() - 1);
            }
            const auto last = N::trim(p.back());
            const u64 count = index - r + 1;
            V a;
            const ll bad = N::recurrence(initial, p, std::size_t(index) + 1, a);
            std::string want_kind;
            if (block_fails(count, matrix_degree, budget) || block_fails(count, last.empty() ? 0 : last.size() - 1, budget)) want_kind = "length_error";
            else if (bad >= 0) want_kind = "domain_error";
            check(kind == want_kind, what + " kind " + kind + " vs " + want_kind);
            if (kind.empty()) check(got == a[index], what + " " + std::to_string(got) + " vs " + std::to_string(a[index]));
        }
        if (P == 998244353) {  // 100000! を予算の既定値で
            V a;
            const VV p{{-1, -1}, {1}};
            N::recurrence({1}, p, 100001, a);
            check(cp::holonomic_nth<P, R>({1}, p, 100000) == a[100000], "holonomic_nth 100000!");
        }
    }

    static void labelled() {
        for (int trial = 0; trial < 300; ++trial) {
            V f = N::smalls(size_up_to(8));
            if (!f.empty() && uniform(0, 4)) f[0] = 0;
            const int op = int(uniform(0, 2));
            const std::size_t n = precision();
            const auto what = "labelled compose op " + std::to_string(op) + " mod " + std::to_string(P) + " n=" + std::to_string(n) + " " + show(f);
            V got;
            const auto kind = thrown([&] { got = cp::labelled_generating_function_compose<P, R>(f, n, static_cast<cp::LabelledConstruction>(op)); });
            if (!f.empty() && N::norm(f[0])) {
                check(kind == "domain_error", what + " empty component " + kind);
                continue;
            }
            if (n > L) {
                check(kind == "length_error", what + " capacity " + kind);
                continue;
            }
            const V g = N::add({1}, N::neg(N::prefix(f, n)));
            const V want = op == 0 ? N::series_exp(f, n) : op == 1 ? N::series_inv(g, n) : N::neg(N::series_log(g, n));
            check(kind.empty() && got == want, what + " " + kind + " " + show(got));
        }
        // 長すぎる n は確保の前に length_error
        for (int op = 0; op < 3; ++op)
            check(thrown([&] { cp::labelled_generating_function_compose<P, R>({0, 1}, std::numeric_limits<std::size_t>::max() / 2, static_cast<cp::LabelledConstruction>(op)); }) == "length_error",
                  "labelled huge n op " + std::to_string(op));
        check(thrown([] { cp::labelled_generating_function_compose<P, R>({0, 1}, 2, static_cast<cp::LabelledConstruction>(7)); }) == "invalid_argument", "labelled unknown construction");
    }

    static void slice() {
        for (int trial = 0; trial < 300; ++trial) {
            const std::size_t d = uniform(0, 5) || !small_capacity ? size_up_to(5) : L - 1 + size_up_to(2);
            const V initial = N::smalls(uniform(0, 9) ? d : size_up_to(4)), c = N::smalls(d);
            const bool huge = uniform(0, 3) == 0;
            const u64 start = huge ? (uniform(0, 1) ? ~u64(0) - size_up_to(20) : u64(rng())) : u64(size_up_to(200));
            const std::size_t count = uniform(0, 5) ? size_up_to(std::min<std::size_t>(L, 16)) : small_capacity ? L + size_up_to(1) : L + 1;
            const auto what = "linear_recurrence_slice mod " + std::to_string(P) + " d=" + std::to_string(d) + " start=" + std::to_string(start) + " count=" + std::to_string(count);
            V got;
            const auto kind = thrown([&] { got = cp::linear_recurrence_slice<P, R>(initial, c, start, count); });
            if (initial.empty() || initial.size() != c.size()) {
                check(kind == "invalid_argument", what + " shape " + kind);
                continue;
            }
            if (!count) {
                check(kind.empty() && got.empty(), what + " empty " + kind);
                continue;
            }
            if (count - 1 > ~u64(0) - start || std::max(count, d + 1) > L) {
                check(kind == "length_error", what + " capacity " + kind);
                continue;
            }
            V want(count);
            if (!huge) {  // 1 項ずつ延長
                V a(initial.begin(), initial.end());
                for (auto& x : a) x = N::norm(x);
                while (a.size() < start + count) {
                    ll x = 0;
                    for (std::size_t j = 0; j < d; ++j) x += ll(N::norm(c[j])) * a[a.size() - 1 - j] % P;
                    a.push_back(N::norm(x));
                }
                std::copy(a.begin() + std::ptrdiff_t(start), a.begin() + std::ptrdiff_t(start + count), want.begin());
            } else {  // 遠い項は Kitamasa（3.18 の基本 API）で 1 つずつ
                for (std::size_t i = 0; i < count; ++i) want[i] = cp::kitamasa<P>(initial, c, start + i);
            }
            check(kind.empty() && got == want, what + " " + kind + " " + show(got) + " vs " + show(want));
        }
    }

    static void run() {
        egf();
        coefficients();
        rational();
        geometric();
        holonomic();
        labelled();
        slice();
    }
};

// ---- Reeds–Sloane（合成数の法）----------------------------------------------------------------------
// s[t] = Σ c[j]·s[t−1−j] (mod m) を満たすか
bool fits_mod(const V& s, const V& c, ll m) {
    for (std::size_t t = c.size(); t < s.size(); ++t) {
        ll x = 0;
        for (std::size_t j = 0; j < c.size(); ++j) x = (x + ll(c[j]) * (((s[t - 1 - j] % m) + m) % m)) % m;
        if (x != ((s[t] % m) + m) % m) return false;
    }
    return true;
}
// 長さ len の漸化式があるか（係数を全探索）
bool exists_length(const V& s, std::size_t len, int m) {
    V c(len);
    while (true) {
        if (fits_mod(s, c, m)) return true;
        std::size_t i = 0;
        while (i < len && ++c[i] == m) c[i++] = 0;
        if (i == len) return false;
    }
}
void reeds_sloane() {
    for (int trial = 0; trial < 1500; ++trial) {
        // 素冪の指数が大きい法（16・27・32・64・81・125）は、付値の差 p^difference を掛ける場合を通る
        static const int small[] = {4, 6, 8, 9, 10, 12, 16, 27, 32, 64, 81, 125};
        const int m = small[uniform(0, 11)];
        const std::size_t length = size_up_to(m <= 12 ? 6 : 10);
        V s(length);
        for (auto& x : s) x = uniform(0, 2) ? int(uniform(0, m - 1)) : any_int();
        const auto c = cp::reeds_sloane(s, m);
        const auto what = "reeds_sloane mod " + std::to_string(m) + " " + show(s) + " -> " + show(c);
        check(std::all_of(c.begin(), c.end(), [&](int x) { return 0 <= x && x < m; }) && fits_mod(s, c, m), what + " fits");
        // 最短：長さ L − 1 の式はない（係数の全探索なので、法 12 以下で L ≤ 4 のときだけ）
        if (!c.empty() && c.size() <= 4 && m <= 12) check(!exists_length(s, c.size() - 1, m), what + " not minimal");
    }
    // 素数の法では BM と同じ長さ、合成数の大きな法でも式を満たす
    for (int trial = 0; trial < 200; ++trial) {
        V s(size_up_to(12));
        for (auto& x : s) x = any_int();
        const auto c = cp::reeds_sloane(s, 998244353);
        check(fits_mod(s, c, 998244353) && c.size() == cp::berlekamp_massey<998244353>(s).size(), "reeds_sloane prime length " + show(s));
        static const int big[] = {1000000000, 2000000000, 999999937 * 2, 1 << 30, 3 * 5 * 7 * 11 * 13 * 17 * 19 * 23};
        const int m = big[uniform(0, 4)];
        check(fits_mod(s, cp::reeds_sloane(s, m), m), "reeds_sloane composite " + std::to_string(m) + " " + show(s));
    }
    check(cp::reeds_sloane({1, 2, 3}, 1).empty() && cp::reeds_sloane({}, 12).empty(), "reeds_sloane trivial");
    for (int m : {0, -1, INT_MIN, 2000000001, INT_MAX}) check(thrown([&] { cp::reeds_sloane({1}, m); }) == "invalid_argument", "reeds_sloane modulus " + std::to_string(m));
}
}  // namespace

int main() {
    FieldTests<2>::run();
    FieldTests<3>::run();
    FieldTests<5>::run();
    FieldTests<7>::run();
    FieldTests<17>::run();
    FieldTests<97>::run();
    FieldTests<998244353>::run();
    NttTests<17, 3>::run();
    NttTests<97, 5>::run();
    NttTests<998244353, 3>::run();
    reeds_sloane();
    std::cout << "linear_recurrence extensions: " << checks << " checks against naive oracles passed (mod 17/97/998244353 with capacity edges, "
              << "field-only APIs also mod 2/3/5/7, Reeds-Sloane by exhaustive search)\n";
}
