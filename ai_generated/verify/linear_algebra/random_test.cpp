// linear_algebra/ の A・B・L の 21 公開 API（逆行列・GF(2) の連立方程式・部分空間の交差・特性多項式 2 種・最小多項式・
// Frobenius 標準形・疎行列・ブラックボックス・Wiedemann・低ランク更新・有限体の拡大・任意の法と整数の行列式・半環の行列・
// Pfaffian・パーマネント・ハフニアン・Smith 標準形（整数と合同式の連立方程式）・Hermite 標準形・GF(2) の多項式）を、
// 素朴な別実装・満たすべき式と乱択で比べる。基本の 5 件（Matrix・積・累乗・Gauss–Jordan・XOR 基底）は unit_test.cpp と
// query_driver.cpp（Python の任意精度との比較）が確かめる。
// ・素数の法が要る API は法 2・3・5・7・97・998244353 で比べる（小さい法は特異な行列・零因子・可約な多項式を多く作る）。
//   疎行列とブラックボックスの累乗・Krylov 列は、合成数の法 12 と法 1 でも比べる。
// ・行列式・パーマネントは順列の展開、Pfaffian・ハフニアンは完全マッチングの列挙、特性多項式は多項式の成分の行列式の展開、
//   GF(2) の連立方程式と合同式の連立方程式は全探索の解の集合、GF(2) の多項式は 64 ビット整数のビット演算と比べる。
// ・例外の種類（invalid_argument・domain_error・overflow_error・out_of_range）と、例外のときの条件も確かめる。
// verify/run_linear_algebra.py が debug/release（と --sanitize）で実行する。
#include <algorithm>
#include <bitset>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include "linear_algebra/all.hpp"

namespace {
using ll = long long;
using ull = unsigned long long;
using Row = std::vector<ll>;
using Mat = std::vector<Row>;
using Poly = std::vector<ll>; // 昇冪
std::mt19937_64 rng(320);
std::size_t checks = 0;

void check(bool ok, const std::string& what) {
    ++checks;
    if (!ok) {
        std::cerr << "FAILED: " << what << "\n";
        std::exit(1);
    }
}
template <class F> std::string thrown(F&& f) {
    try {
        f();
    } catch (const std::invalid_argument&) {
        return "invalid_argument";
    } catch (const std::domain_error&) {
        return "domain_error";
    } catch (const std::out_of_range&) {
        return "out_of_range";
    } catch (const std::length_error&) {
        return "length_error";
    } catch (const std::overflow_error&) {
        return "overflow_error";
    }
    return "";
}
ll rnd(ll lo, ll hi) { return std::uniform_int_distribution<ll>(lo, hi)(rng); }
bool chance(int percent) { return rnd(0, 99) < percent; }
ll md(ll x, ll m) {
    x %= m;
    return x < 0 ? x + m : x;
}
ll power_mod(ll b, ll e, ll m) {
    ll r = 1 % m;
    b = md(b, m);
    for (; e > 0; e >>= 1, b = b * b % m)
        if (e & 1) r = r * b % m;
    return r;
}
std::string text(const cp::BigInt& x) {
    std::ostringstream out;
    out << x;
    return out.str();
}
ll small(const cp::BigInt& x) { return std::stoll(text(x)); }
Mat random_matrix(std::size_t r, std::size_t c, ll lo, ll hi) {
    Mat a(r, Row(c));
    for (auto& row : a)
        for (auto& x : row) x = rnd(lo, hi);
    return a;
}
// 重なる固有値・Jordan 塊・スカラー行列（最小多項式・Frobenius 標準形が特性多項式と違う行列）
Mat structured(std::size_t n) {
    Mat a(n, Row(n, 0));
    const ll first = rnd(-2, 2), second = rnd(-2, 2), kind = rnd(0, 3);
    for (std::size_t i = 0; i < n; ++i) {
        a[i][i] = kind == 0 || chance(50) ? first : second;
        if (kind >= 2 && i + 1 < n && chance(60)) a[i][i + 1] = 1;
    }
    if (kind == 3)
        for (auto& row : a)
            for (auto& x : row)
                if (chance(15)) x = rnd(-3, 3);
    return a;
}
template <class T> cp::Matrix<T> matrix(const Mat& a, std::size_t cols) {
    cp::Matrix<T> m(a.size(), cols);
    for (std::size_t i = 0; i < a.size(); ++i)
        for (std::size_t j = 0; j < cols; ++j) m(i, j) = T(a[i][j]);
    return m;
}
template <class T> Mat plain(const cp::Matrix<T>& m) {
    Mat a(m.rows(), Row(m.cols()));
    for (std::size_t i = 0; i < m.rows(); ++i)
        for (std::size_t j = 0; j < m.cols(); ++j) {
            if constexpr (std::is_same_v<T, cp::BigInt>) a[i][j] = small(m(i, j));
            else a[i][j] = ll(m(i, j));
        }
    return a;
}
Mat identity(std::size_t n) {
    Mat a(n, Row(n, 0));
    for (std::size_t i = 0; i < n; ++i) a[i][i] = 1;
    return a;
}
Mat multiply(const Mat& a, const Mat& b, ll m = 0) { // a: n×k、b: k×c（k = 0 なら c は使わない）
    const std::size_t cols = b.empty() ? 0 : b[0].size();
    Mat c(a.size(), Row(cols, 0));
    for (std::size_t i = 0; i < a.size(); ++i)
        for (std::size_t k = 0; k < b.size(); ++k)
            for (std::size_t j = 0; j < cols; ++j) c[i][j] = m ? md(c[i][j] + md(a[i][k], m) * md(b[k][j], m), m) : c[i][j] + a[i][k] * b[k][j];
    return c;
}
Row mat_vec(const Mat& a, const Row& x, ll m = 0) {
    Row y(a.size(), 0);
    for (std::size_t i = 0; i < a.size(); ++i)
        for (std::size_t j = 0; j < x.size(); ++j) y[i] = m ? md(y[i] + md(a[i][j], m) * md(x[j], m), m) : y[i] + a[i][j] * x[j];
    return y;
}
Mat reduce(Mat a, ll m) {
    for (auto& row : a)
        for (auto& x : row) x = md(x, m);
    return a;
}
Mat transpose(const Mat& a, std::size_t cols) {
    Mat t(cols, Row(a.size()));
    for (std::size_t i = 0; i < a.size(); ++i)
        for (std::size_t j = 0; j < cols; ++j) t[j][i] = a[i][j];
    return t;
}
// Σ_σ sign(σ)·Π a[i][σ(i)]（signed_sum = false でパーマネント）。σ(i) = j のとき、使った列のうち j より大きいものの数が転倒数。
// m ≠ 0 なら各積を m で割った余りにする
ll expand(const Mat& a, bool signed_sum, ll m = 0) {
    const std::size_t n = a.size();
    std::vector<int> used(n, 0);
    ll total = 0;
    auto go = [&](auto&& self, std::size_t i, ll product, int sign) -> void {
        if (i == n) {
            const ll term = signed_sum && sign < 0 ? -product : product;
            total = m ? md(total + term, m) : total + term;
            return;
        }
        for (std::size_t j = 0; j < n; ++j) {
            if (used[j]) continue;
            int inversions = 0;
            for (std::size_t k = j + 1; k < n; ++k) inversions += used[k];
            used[j] = 1;
            self(self, i + 1, m ? md(product * md(a[i][j], m), m) : product * a[i][j], inversions % 2 ? -sign : sign);
            used[j] = 0;
        }
    };
    go(go, 0, m ? 1 % m : 1, 1);
    return total;
}
// 完全マッチングの列挙：残りの最小の頂点 i の相手 j を決める（Pfaffian は j が残りの何番目かで符号が変わる）
ll matchings(const Mat& a, const std::vector<std::size_t>& rest, bool signed_sum, ll m) {
    if (rest.empty()) return m ? 1 % m : 1;
    ll total = 0;
    for (std::size_t idx = 1; idx < rest.size(); ++idx) {
        std::vector<std::size_t> next;
        for (std::size_t k = 1; k < rest.size(); ++k)
            if (k != idx) next.push_back(rest[k]);
        const ll sub = matchings(a, next, signed_sum, m);
        ll term = m ? md(md(a[rest[0]][rest[idx]], m) * sub, m) : a[rest[0]][rest[idx]] * sub;
        if (signed_sum && idx % 2 == 0) term = -term;
        total = m ? md(total + term, m) : total + term;
    }
    return total;
}
ll matching_sum(const Mat& a, bool signed_sum, ll m = 0) {
    if (a.size() % 2) return 0;
    std::vector<std::size_t> all(a.size());
    for (std::size_t i = 0; i < a.size(); ++i) all[i] = i;
    return matchings(a, all, signed_sum, m);
}
std::size_t rank_mod(Mat a, ll p) {
    a = reduce(std::move(a), p);
    const std::size_t cols = a.empty() ? 0 : a[0].size();
    std::size_t rank = 0;
    for (std::size_t c = 0; c < cols && rank < a.size(); ++c) {
        std::size_t pivot = rank;
        while (pivot < a.size() && a[pivot][c] == 0) ++pivot;
        if (pivot == a.size()) continue;
        std::swap(a[rank], a[pivot]);
        const ll inverse = power_mod(a[rank][c], p - 2, p);
        for (std::size_t i = 0; i < a.size(); ++i) {
            if (i == rank || !a[i][c]) continue;
            const ll f = a[i][c] * inverse % p;
            for (std::size_t k = 0; k < cols; ++k) a[i][k] = md(a[i][k] - f * a[rank][k], p);
        }
        ++rank;
    }
    return rank;
}
Poly trim(Poly a) {
    while (!a.empty() && a.back() == 0) a.pop_back();
    return a;
}
Poly poly_multiply(const Poly& a, const Poly& b, ll m = 0) {
    if (a.empty() || b.empty()) return {};
    Poly r(a.size() + b.size() - 1, 0);
    for (std::size_t i = 0; i < a.size(); ++i)
        for (std::size_t j = 0; j < b.size(); ++j) r[i + j] = m ? md(r[i + j] + a[i] * b[j], m) : r[i + j] + a[i] * b[j];
    return m ? trim(r) : r;
}
Poly poly_mod(Poly a, const Poly& f, ll p) { // f の最高次は p で割り切れない
    for (auto& x : a) x = md(x, p);
    a = trim(a);
    const Poly g = trim(reduce({f}, p)[0]);
    const ll inverse = power_mod(g.back(), p - 2, p);
    while (a.size() >= g.size()) {
        const ll c = a.back() * inverse % p;
        const std::size_t shift = a.size() - g.size();
        for (std::size_t i = 0; i < g.size(); ++i) a[shift + i] = md(a[shift + i] - c * g[i], p);
        a = trim(a);
    }
    return a;
}
ll evaluate(const Poly& a, ll t, ll p) {
    ll r = 0;
    for (std::size_t i = a.size(); i-- > 0;) r = md(r * t + a[i], p);
    return r;
}
// det(xI − A) を、成分が 1 次式の行列の順列展開で整数のまま求める
Poly characteristic_exact(const Mat& a) {
    const std::size_t n = a.size();
    Poly total(n + 1, 0);
    std::vector<int> used(n, 0);
    auto go = [&](auto&& self, std::size_t i, Poly product, int sign) -> void {
        if (i == n) {
            for (std::size_t k = 0; k < product.size(); ++k) total[k] += sign * product[k];
            return;
        }
        for (std::size_t j = 0; j < n; ++j) {
            if (used[j]) continue;
            int inversions = 0;
            for (std::size_t k = j + 1; k < n; ++k) inversions += used[k];
            used[j] = 1;
            Poly entry = i == j ? Poly{-a[i][j], 1} : Poly{-a[i][j]};
            self(self, i + 1, poly_multiply(product, entry), inversions % 2 ? -sign : sign);
            used[j] = 0;
        }
    };
    go(go, 0, Poly{1}, 1);
    return total;
}
Mat matrix_polynomial(const Poly& c, const Mat& a, ll p) { // Σ c_i A^i
    const std::size_t n = a.size();
    Mat total(n, Row(n, 0)), power = identity(n);
    for (ll ci : c) {
        for (std::size_t i = 0; i < n; ++i)
            for (std::size_t j = 0; j < n; ++j) total[i][j] = md(total[i][j] + ci * power[i][j], p);
        power = multiply(power, a, p);
    }
    return total;
}
bool all_zero(const Mat& a) {
    for (const auto& row : a)
        for (ll x : row)
            if (x) return false;
    return true;
}
bool zero_row(const Row& v) { return std::all_of(v.begin(), v.end(), [](ll x) { return x == 0; }); }
template <class V> Poly widen(const V& v) { return Poly(v.begin(), v.end()); }
template <int Mod> auto black_box(const Mat& a) {
    return [a](const std::vector<int>& x) {
        std::vector<int> y(a.size());
        for (std::size_t i = 0; i < a.size(); ++i) {
            ll s = 0;
            for (std::size_t j = 0; j < x.size(); ++j) s = md(s + md(a[i][j], Mod) * x[j], Mod);
            y[i] = int(s);
        }
        return y;
    };
}
std::vector<int> narrow(const Row& v) { return std::vector<int>(v.begin(), v.end()); }

// ---- 素数の法が要る API ------------------------------------------------------------------------------------------
template <int Mod> void prime_apis(int trials) {
    const ll p = Mod;
    const std::string where = " (Mod " + std::to_string(Mod) + ")";
    for (int trial = 0; trial < trials; ++trial) {
        // 逆行列：nullopt ⇔ det ≡ 0、それ以外は A·A⁻¹ = I
        {
            const std::size_t n = std::size_t(rnd(0, 4));
            Mat a = random_matrix(n, n, -5, 5);
            if (n >= 2 && chance(30)) a[1] = a[0];
            const auto inverse = cp::matrix_inverse_mod<Mod>(matrix<int>(a, n));
            check(inverse.has_value() == (expand(a, true, p) != 0), "inverse singularity" + where);
            if (inverse) check(multiply(a, plain(*inverse), p) == identity(n), "inverse A*X = I" + where);
        }
        // 部分空間の交差：次元の式、結果の各行は両方の空間に入り、互いに独立
        {
            const std::size_t d = std::size_t(rnd(1, 4));
            Mat a = random_matrix(std::size_t(rnd(0, 3)), d, -3, 3), b = random_matrix(std::size_t(rnd(0, 3)), d, -3, 3);
            if (!a.empty() && !b.empty() && chance(40)) b[0] = a[0];
            const Mat r = plain(cp::linear_space_intersection_mod<Mod>(matrix<int>(a, d), matrix<int>(b, d)));
            Mat both = a;
            both.insert(both.end(), b.begin(), b.end());
            const std::size_t ra = rank_mod(a, p), rb = rank_mod(b, p);
            check(r.size() == ra + rb - rank_mod(both, p), "intersection dimension" + where);
            check(rank_mod(r, p) == r.size(), "intersection basis independent" + where);
            for (const auto& v : r) {
                Mat with_a = a, with_b = b;
                with_a.push_back(v), with_b.push_back(v);
                check(v.size() == d && rank_mod(with_a, p) == ra && rank_mod(with_b, p) == rb, "intersection membership" + where);
            }
        }
        // 特性多項式（Hessenberg 法・Krylov 法）：整数の det(xI − A) を p で割った余り
        {
            const std::size_t n = std::size_t(rnd(0, 5));
            const Mat a = chance(40) ? structured(n) : random_matrix(n, n, -4, 4);
            const Poly want = reduce({characteristic_exact(a)}, p)[0];
            const auto c = cp::characteristic_polynomial_mod<Mod>(matrix<int>(a, n));
            check(widen(c) == want, "characteristic polynomial" + where);
            cp::FastCharacteristicPolynomialOptions options;
            options.attempts = std::size_t(rnd(0, 3));
            options.seed = rng();
            options.strassen_cutoff = std::size_t(std::vector<int>{1, 2, 32}[std::size_t(rnd(0, 2))]);
            const auto fast = cp::characteristic_polynomial_fast<Mod>(matrix<int>(a, n), options);
            check(fast.coefficients == c && fast.attempts <= options.attempts, "fast characteristic polynomial" + where);
            // 最小多項式：monic、m(A) = 0、I, A, …, A^(d−1) は独立（だから最小）、特性多項式を割り切る
            const Poly m = widen(cp::matrix_minimal_polynomial_mod<Mod>(matrix<int>(a, n)));
            const std::size_t degree = m.size() - 1;
            check(!m.empty() && m.back() == 1 && degree <= n, "minimal polynomial monic" + where);
            check(all_zero(matrix_polynomial(m, reduce(a, p), p)), "minimal polynomial annihilates" + where);
            Mat powers;
            Mat power = identity(n);
            for (std::size_t i = 0; i < degree; ++i) {
                Row flat;
                for (const auto& row : power) flat.insert(flat.end(), row.begin(), row.end());
                powers.push_back(flat);
                power = multiply(power, a, p);
            }
            check(n == 0 || rank_mod(powers, p) == degree, "minimal polynomial is minimal" + where);
            check(poly_mod(want, m, p).empty(), "minimal polynomial divides characteristic" + where);
        }
        // Frobenius 標準形：basis·inverse = I、A·basis = basis·form、form は不変因子の同伴行列を並べたもの、
        // 不変因子は前が後を割り切り、積は特性多項式
        {
            const std::size_t n = std::size_t(rnd(0, 4));
            const Mat a = chance(60) ? structured(n) : random_matrix(n, n, -3, 3);
            const auto f = cp::frobenius_normal_form<Mod>(matrix<int>(a, n));
            const Mat form = plain(f.form), basis = plain(f.basis), inverse = plain(f.inverse_basis);
            check(multiply(basis, inverse, p) == identity(n), "frobenius basis inverse" + where);
            check(multiply(reduce(a, p), basis, p) == multiply(basis, form, p), "frobenius similarity" + where);
            Mat companion(n, Row(n, 0));
            std::size_t offset = 0;
            Poly product{1};
            for (std::size_t k = 0; k < f.invariant_factors.size(); ++k) {
                const Poly factor = widen(f.invariant_factors[k]);
                const std::size_t d = factor.size() - 1;
                check(d >= 1 && factor.back() == 1 && offset + d <= n, "frobenius factor monic" + where);
                for (std::size_t j = 0; j < d; ++j) {
                    if (j + 1 < d) companion[offset + j + 1][offset + j] = 1;
                    companion[offset + j][offset + d - 1] = md(-factor[j], p);
                }
                if (k + 1 < f.invariant_factors.size()) check(poly_mod(widen(f.invariant_factors[k + 1]), factor, p).empty(), "frobenius divisibility" + where);
                offset += d;
                product = poly_multiply(product, factor, p);
            }
            check(offset == n && form == companion, "frobenius companion blocks" + where);
            check(product == trim(reduce({characteristic_exact(a)}, p)[0]), "frobenius factors multiply to characteristic" + where);
        }
        // ブラックボックス：annihilator に特性多項式を渡すと、solve の答えは A x = b（det ≢ 0 なら必ず答えがある）。
        // Wiedemann の solve の答えは A x = b、polynomial は列 uᵀ A^i v（i < 2n）を消す monic な多項式
        {
            const std::size_t n = std::size_t(rnd(1, 4));
            const Mat a = random_matrix(n, n, -4, 4);
            const Row b = random_matrix(1, n, -9, 9)[0], left = random_matrix(1, n, -9, 9)[0], right = random_matrix(1, n, -9, 9)[0];
            const std::vector<int> annihilator = narrow(reduce({characteristic_exact(a)}, p)[0]);
            const auto x = cp::black_box_solve<Mod>(n, black_box<Mod>(a), narrow(reduce({b}, p)[0]), annihilator);
            if (x) check(mat_vec(a, widen(*x), p) == reduce({b}, p)[0], "black box solve" + where);
            else check(expand(a, true, p) == 0, "black box solve exists when det != 0" + where);
            const auto w = cp::wiedemann_solve<Mod>(n, black_box<Mod>(a), narrow(reduce({b}, p)[0]), std::size_t(rnd(1, 4)), rng());
            if (w) check(mat_vec(a, widen(*w), p) == reduce({b}, p)[0], "wiedemann solve" + where);
            Row sequence;
            Row v = reduce({right}, p)[0];
            for (std::size_t i = 0; i < 2 * n; ++i, v = mat_vec(a, v, p)) {
                ll s = 0;
                for (std::size_t j = 0; j < n; ++j) s = md(s + md(left[j], p) * v[j], p);
                sequence.push_back(s);
            }
            const Poly poly = widen(cp::wiedemann_polynomial<Mod>(n, black_box<Mod>(a), narrow(reduce({left}, p)[0]), narrow(reduce({right}, p)[0])));
            const std::size_t degree = poly.size() - 1;
            check(!poly.empty() && poly.back() == 1 && degree <= n, "wiedemann polynomial monic" + where);
            for (std::size_t i = 0; i + degree < 2 * n; ++i) {
                ll s = 0;
                for (std::size_t j = 0; j <= degree; ++j) s = md(s + poly[j] * sequence[i + j], p);
                check(s == 0, "wiedemann polynomial annihilates the sequence" + where);
            }
        }
        // 低ランク更新：入力は A⁻¹。比 = det(I + Vᵀ A⁻¹ U)（行列式の補題）、nullopt ⇔ 比 ≡ 0、
        // 答え X は X·(A + UVᵀ) = I、右から A⁻¹ を掛けて X·(I + UVᵀA⁻¹) = A⁻¹
        {
            const std::size_t n = std::size_t(rnd(1, 3)), k = std::size_t(rnd(1, 2));
            const Mat inverse = random_matrix(n, n, -4, 4), u = random_matrix(n, k, -3, 3), v = random_matrix(n, k, -3, 3);
            const auto updated = cp::low_rank_inverse_update_mod<Mod>(matrix<int>(inverse, n), matrix<int>(u, k), matrix<int>(v, k));
            const ll ratio = cp::low_rank_determinant_ratio_mod<Mod>(matrix<int>(inverse, n), matrix<int>(u, k), matrix<int>(v, k));
            Mat kernel = multiply(multiply(transpose(v, k), inverse), u);
            for (std::size_t i = 0; i < k; ++i) kernel[i][i] += 1;
            check(ratio == expand(kernel, true, p), "low rank determinant ratio" + where);
            check(updated.has_value() == (ratio != 0), "low rank singularity" + where);
            if (updated) {
                Mat right = multiply(multiply(u, transpose(v, k)), inverse);
                for (std::size_t i = 0; i < n; ++i) right[i][i] += 1;
                check(multiply(plain(*updated), right, p) == reduce(inverse, p), "low rank update inverse" + where);
            }
        }
        // Pfaffian：完全マッチングの符号つきの和、Pf² = det
        {
            const std::size_t n = std::size_t(rnd(0, 6));
            Mat a(n, Row(n, 0));
            for (std::size_t i = 0; i < n; ++i)
                for (std::size_t j = i + 1; j < n; ++j) a[i][j] = rnd(-5, 5), a[j][i] = -a[i][j];
            const ll pf = cp::pfaffian_mod<Mod>(matrix<int>(a, n));
            check(pf == matching_sum(a, true, p), "pfaffian matchings" + where);
            check(pf * pf % p == expand(a, true, p), "pfaffian squared is determinant" + where);
        }
    }
}

// ---- 加算と乗算だけの API（合成数の法・法 1 でも使える）---------------------------------------------------------
template <int Mod> void any_mod_apis(int trials) {
    const ll m = Mod;
    const std::string where = " (Mod " + std::to_string(Mod) + ")";
    for (int trial = 0; trial < trials; ++trial) {
        // 疎行列：y = A x を密な行列で計算した値と比べる。offsets は単調で、最後が格納項数
        {
            const std::size_t r = std::size_t(rnd(0, 4)), c = std::size_t(rnd(0, 4)), k = r && c ? std::size_t(rnd(0, 7)) : 0;
            std::vector<cp::SparseMatrix<int>::Entry> entries(k);
            Mat dense(r, Row(c, 0));
            for (auto& e : entries) {
                e.row = std::size_t(rnd(0, ll(r) - 1)), e.column = std::size_t(rnd(0, ll(c) - 1)), e.value = int(rnd(-9, 9));
                dense[e.row][e.column] += e.value;
            }
            const Row x = random_matrix(1, c, -9, 9)[0];
            const cp::SparseMatrix<int> a(r, c, entries);
            check(widen(cp::sparse_matrix_vector_multiply_mod<Mod>(a, narrow(x))) == mat_vec(dense, x, m), "sparse multiply" + where);
            const auto offsets = a.row_offsets();
            check(offsets.size() == r + 1 && std::is_sorted(offsets.begin(), offsets.end()) && offsets.back() == a.nonzeros() && a.nonzeros() == k, "sparse offsets" + where);
        }
        // ブラックボックスの累乗：annihilator に整数の特性多項式（Cayley–Hamilton は可換環で成り立つ）を渡すと A^e v。Krylov 列は uᵀ A^i v
        {
            const std::size_t n = std::size_t(rnd(1, 4));
            const Mat a = random_matrix(n, n, -4, 4);
            const Row v = random_matrix(1, n, -9, 9)[0], left = random_matrix(1, n, -9, 9)[0];
            const ll e = chance(80) ? rnd(0, 12) : rnd(13, 1000);
            Row want = reduce({v}, m)[0];
            for (ll i = 0; i < e; ++i) want = mat_vec(a, want, m);
            const auto got = cp::black_box_power_apply<Mod>(n, black_box<Mod>(a), narrow(reduce({v}, m)[0]), std::uint64_t(e), narrow(reduce({characteristic_exact(a)}, m)[0]));
            check(widen(got) == want, "black box power" + where);
            const std::size_t count = std::size_t(rnd(0, 6));
            Row sequence, w = reduce({v}, m)[0];
            for (std::size_t i = 0; i < count; ++i, w = mat_vec(a, w, m)) {
                ll s = 0;
                for (std::size_t j = 0; j < n; ++j) s = md(s + md(left[j], m) * w[j], m);
                sequence.push_back(s);
            }
            check(widen(cp::black_box_krylov_sequence<Mod>(n, black_box<Mod>(a), narrow(reduce({left}, m)[0]), narrow(reduce({v}, m)[0]), count)) == sequence, "krylov sequence" + where);
        }
    }
}

// ---- 有限体の拡大：法 f を monic にし、演算は f で割った余りの多項式の計算と比べる -----------------------------------------
template <int Mod> void extension_field(int trials) {
    const ll p = Mod;
    const std::string where = " (Mod " + std::to_string(Mod) + ")";
    for (int trial = 0; trial < trials; ++trial) {
        const std::size_t degree = std::size_t(rnd(1, 3));
        Poly f(degree + 1);
        for (auto& x : f) x = rnd(0, p - 1);
        f[degree] = rnd(1, p - 1);
        // 次数 3 以下なら、可約 ⇔ 根がある
        bool reducible = false;
        for (ll t = 0; t < p && degree >= 2; ++t) reducible = reducible || evaluate(f, t, p) == 0;
        check(cp::finite_field_polynomial_is_irreducible<Mod>(narrow(f)) == !reducible, "irreducible test" + where);
        if (reducible) {
            check(thrown([&] { cp::FiniteExtensionField<Mod> field(narrow(f)); }) == "invalid_argument", "reducible modulus rejected" + where);
            continue;
        }
        const cp::FiniteExtensionField<Mod> field(narrow(f));
        const Poly monic = widen(field.modulus());
        check(poly_multiply(monic, {f[degree]}, p) == trim(f), "monic modulus" + where);
        Poly a(degree), b(degree);
        for (auto& x : a) x = rnd(0, p - 1);
        for (auto& x : b) x = rnd(0, p - 1);
        const auto element = [&](const Poly& x) {
            const Poly r = poly_mod(x, f, p);
            Poly out(degree, 0);
            std::copy(r.begin(), r.end(), out.begin());
            return out;
        };
        Poly sum(degree), difference(degree);
        for (std::size_t i = 0; i < degree; ++i) sum[i] = md(a[i] + b[i], p), difference[i] = md(a[i] - b[i], p);
        check(widen(field.add(narrow(a), narrow(b))) == sum, "extension add" + where);
        check(widen(field.subtract(narrow(a), narrow(b))) == difference, "extension subtract" + where);
        check(widen(field.multiply(narrow(a), narrow(b))) == element(poly_multiply(a, b, p)), "extension multiply" + where);
        const ll e = rnd(0, 12);
        Poly power = element({1});
        for (ll i = 0; i < e; ++i) power = element(poly_multiply(power, a, p));
        check(widen(field.power(narrow(a), std::uint64_t(e))) == power, "extension power" + where);
        if (trim(a).empty()) check(thrown([&] { (void)field.inverse(narrow(a)); }) == "domain_error", "extension inverse of zero" + where);
        else check(element(poly_multiply(a, widen(field.inverse(narrow(a))), p)) == element({1}), "extension inverse" + where);
        if (trim(b).empty()) check(thrown([&] { (void)field.divide(narrow(a), narrow(b)); }) == "domain_error", "extension divide by zero" + where);
        else check(element(poly_multiply(widen(field.divide(narrow(a), narrow(b))), b, p)) == element(a), "extension divide" + where);
    }
}

// ---- 整数・半環・組合せの API ----------------------------------------------------------------------------------
using Semi = std::optional<ll>;
template <bool Maximum> Semi semi_add(const Semi& x, const Semi& y) {
    if (!x) return y;
    if (!y) return x;
    return Maximum ? std::max(*x, *y) : std::min(*x, *y);
}
template <bool Maximum, class S> void tropical(int trials, const S& semiring, const std::string& name) {
    for (int trial = 0; trial < trials; ++trial) {
        const std::size_t n = std::size_t(rnd(1, 4)), c = std::size_t(rnd(1, 4));
        const auto value = [] { return chance(25) ? Semi{} : Semi{rnd(-6, 6)}; };
        std::vector<std::vector<Semi>> a(n, std::vector<Semi>(n)), b(n, std::vector<Semi>(c));
        cp::Matrix<Semi> ma(n, n), mb(n, c);
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = 0; j < n; ++j) ma(i, j) = a[i][j] = value();
            for (std::size_t j = 0; j < c; ++j) mb(i, j) = b[i][j] = value();
        }
        const auto product = [](const auto& x, const auto& y) {
            const std::size_t cols = y[0].size();
            std::vector<std::vector<Semi>> z(x.size(), std::vector<Semi>(cols));
            for (std::size_t i = 0; i < x.size(); ++i)
                for (std::size_t j = 0; j < cols; ++j)
                    for (std::size_t k = 0; k < y.size(); ++k)
                        if (x[i][k] && y[k][j]) z[i][j] = semi_add<Maximum>(z[i][j], Semi{*x[i][k] + *y[k][j]});
            return z;
        };
        const auto same = [](const cp::Matrix<Semi>& got, const std::vector<std::vector<Semi>>& want) {
            for (std::size_t i = 0; i < want.size(); ++i)
                for (std::size_t j = 0; j < want[i].size(); ++j)
                    if (got(i, j) != want[i][j]) return false;
            return got.rows() == want.size();
        };
        check(same(cp::semiring_matrix_product(ma, mb, semiring), product(a, b)), name + " product");
        const ll e = rnd(0, 6);
        std::vector<std::vector<Semi>> power(n, std::vector<Semi>(n));
        for (std::size_t i = 0; i < n; ++i) power[i][i] = 0;
        for (ll i = 0; i < e; ++i) power = product(power, a);
        check(same(cp::semiring_matrix_power(ma, std::uint64_t(e), semiring), power), name + " power");
    }
}

void boolean_semiring(int trials) {
    using B = std::uint8_t;
    for (int trial = 0; trial < trials; ++trial) {
        const std::size_t n = std::size_t(rnd(1, 4)), c = std::size_t(rnd(1, 4));
        Mat a = random_matrix(n, n, 0, 1), b = random_matrix(n, c, 0, 1);
        const auto product = [](const Mat& x, const Mat& y) {
            Mat z(x.size(), Row(y[0].size(), 0));
            for (std::size_t i = 0; i < x.size(); ++i)
                for (std::size_t j = 0; j < y[0].size(); ++j)
                    for (std::size_t k = 0; k < y.size(); ++k) z[i][j] |= x[i][k] & y[k][j];
            return z;
        };
        check(plain(cp::semiring_matrix_product(matrix<B>(a, n), matrix<B>(b, c), cp::BooleanSemiring{})) == product(a, b), "boolean product");
        const ll e = rnd(0, 6);
        Mat power = identity(n);
        for (ll i = 0; i < e; ++i) power = product(power, a);
        check(plain(cp::semiring_matrix_power(matrix<B>(a, n), std::uint64_t(e), cp::BooleanSemiring{})) == power, "boolean power");
    }
}

void integer_apis(int trials) {
    for (int trial = 0; trial < trials; ++trial) {
        // 行列式（任意の法・整数）、パーマネント（順列の展開）、ハフニアン（完全マッチング）
        {
            const std::size_t n = std::size_t(rnd(0, 5));
            const Mat a = random_matrix(n, n, -9, 9);
            const ll det = expand(a, true);
            const ull modulus = std::vector<ull>{1, 2, 12, 97, 360, ull(rnd(2, 1000000)), 998244353ULL * 1000000007ULL, ~0ULL}[std::size_t(rnd(0, 7))];
            const ull want = det >= 0 ? ull(det) % modulus : (modulus - ull(-det) % modulus) % modulus;
            check(cp::determinant_any_mod(matrix<ll>(a, n), modulus) == want, "determinant any mod");
            check(text(cp::determinant_integer(matrix<ll>(a, n))) == std::to_string(det), "determinant integer");
            const Mat s = random_matrix(n, n, -4, 4);
            check(cp::permanent(matrix<ll>(s, n)) == expand(s, false), "permanent");
            check(text(cp::permanent(matrix<cp::BigInt>(s, n))) == std::to_string(expand(s, false)), "permanent BigInt");
            const std::size_t k = std::size_t(rnd(0, 6));
            Mat sym(k, Row(k, 0));
            for (std::size_t i = 0; i < k; ++i)
                for (std::size_t j = i; j < k; ++j) sym[i][j] = sym[j][i] = rnd(-4, 4);
            check(cp::hafnian(matrix<ll>(sym, k)) == matching_sum(sym, false), "hafnian");
            check(text(cp::hafnian(matrix<cp::BigInt>(sym, k))) == std::to_string(matching_sum(sym, false)), "hafnian BigInt");
        }
        // Smith 標準形：L·A·R = D、|det L| = |det R| = 1、D は対角で正の d_i が前から割り切る。
        // 合同式は Z_m^列 の全探索で解の個数を数えて Π orders と比べ、整数の系は A x = b と零空間を確かめる
        {
            const std::size_t r = std::size_t(rnd(1, 3)), c = std::size_t(rnd(1, 3));
            Mat a = random_matrix(r, c, -6, 6);
            if (r >= 2 && chance(30)) a[1] = a[0];
            const auto s = cp::smith_normal_form(matrix<ll>(a, c));
            const Mat d = plain(s.diagonal), left = plain(s.left), right = plain(s.right);
            check(multiply(multiply(left, a), right) == d, "smith L*A*R = D");
            check(std::abs(expand(left, true)) == 1 && std::abs(expand(right, true)) == 1, "smith unimodular");
            check(s.rank == rank_mod(a, 1000000007), "smith rank");
            for (std::size_t i = 0; i < r; ++i)
                for (std::size_t j = 0; j < c; ++j)
                    if (i != j) check(d[i][j] == 0, "smith diagonal");
            for (std::size_t i = 0; i < std::min(r, c); ++i) {
                if (i < s.rank) check(d[i][i] > 0 && (i + 1 >= s.rank || d[i + 1][i + 1] % d[i][i] == 0), "smith invariant factors");
                else check(d[i][i] == 0, "smith zero tail");
            }
            const Row b = random_matrix(1, r, -9, 9)[0];
            const ll m = rnd(1, 12);
            std::size_t count = 0;
            ll codes = 1;
            for (std::size_t j = 0; j < c; ++j) codes *= m;
            for (ll code = 0; code < codes; ++code) {
                Row x(c);
                for (std::size_t j = 0, t = std::size_t(code); j < c; ++j, t /= std::size_t(m)) x[j] = ll(t % std::size_t(m));
                if (mat_vec(a, x, m) == reduce({b}, m)[0]) ++count;
            }
            const auto congruence = cp::solve_congruence_system(matrix<ll>(a, c), b, cp::BigInt(m));
            check(congruence.solvable == (count > 0), "congruence solvable");
            if (congruence.solvable) {
                Row x;
                for (const auto& v : congruence.particular) x.push_back(small(v));
                check(mat_vec(a, x, m) == reduce({b}, m)[0], "congruence particular");
                ll total = 1;
                for (const auto& o : congruence.orders) total *= small(o);
                check(total == ll(count), "congruence solution count");
                for (const auto& g : congruence.generators) {
                    Row y;
                    for (const auto& v : g) y.push_back(small(v));
                    check(zero_row(mat_vec(a, y, m)), "congruence generator");
                }
            }
            const auto integer = cp::solve_integer_system(matrix<ll>(a, c), b);
            if (integer.solvable) {
                Row x;
                for (const auto& v : integer.particular) x.push_back(small(v));
                check(mat_vec(a, x) == b, "integer particular");
                check(integer.kernel_basis.size() == c - s.rank, "integer kernel size");
                for (const auto& g : integer.kernel_basis) {
                    Row y;
                    for (const auto& v : g) y.push_back(small(v));
                    check(zero_row(mat_vec(a, y)), "integer kernel");
                }
                check(count > 0, "integer solution reduces to a congruence solution"); // 整数解を m で割った余りは合同式の解
            }
        }
        // Hermite 標準形：left·A = form、|det left| = 1、階段形で pivot は正、pivot の上は 0 以上 pivot 未満、残りの行は 0
        {
            const std::size_t r = std::size_t(rnd(1, 4)), c = std::size_t(rnd(1, 4));
            Mat a = random_matrix(r, c, -9, 9);
            if (r >= 2 && chance(30)) a[1] = a[0];
            const auto h = cp::hermite_normal_form(matrix<ll>(a, c));
            const Mat form = plain(h.form), left = plain(h.left);
            check(multiply(left, a) == form && std::abs(expand(left, true)) == 1, "hermite left*A = form");
            check(h.pivot_columns.size() == rank_mod(a, 1000000007), "hermite rank");
            for (std::size_t i = 0; i < h.pivot_columns.size(); ++i) {
                const std::size_t col = h.pivot_columns[i];
                check((i == 0 || h.pivot_columns[i - 1] < col) && form[i][col] > 0, "hermite pivots");
                for (std::size_t j = 0; j < col; ++j) check(form[i][j] == 0, "hermite echelon");
                for (std::size_t k = 0; k < i; ++k) check(form[k][col] >= 0 && form[k][col] < form[i][col], "hermite reduced above");
                for (std::size_t k = i + 1; k < r; ++k) check(form[k][col] == 0, "hermite zero below");
            }
            for (std::size_t i = h.pivot_columns.size(); i < r; ++i) check(zero_row(form[i]), "hermite zero rows");
        }
        // GF(2) の連立方程式：x0〜x(variables−1) の全探索で解の集合を作り、status・rank・particular・nullspace_basis と比べる
        {
            constexpr std::size_t Bits = 6;
            const std::size_t variables = std::size_t(rnd(0, Bits)), rows = std::size_t(rnd(0, 5));
            std::vector<std::bitset<Bits>> a(rows);
            std::vector<int> b(rows);
            for (std::size_t i = 0; i < rows; ++i) {
                for (std::size_t j = 0; j < variables; ++j) a[i][j] = chance(50);
                b[i] = int(rnd(0, 1));
            }
            if (rows >= 2 && chance(30)) a[1] = a[0];
            const auto satisfies = [&](std::size_t x, bool homogeneous) {
                for (std::size_t i = 0; i < rows; ++i)
                    if (int(std::bitset<Bits>(a[i].to_ulong() & x).count() % 2) != (homogeneous ? 0 : b[i])) return false;
                return true;
            };
            std::vector<std::size_t> solutions;
            for (std::size_t x = 0; x < (std::size_t(1) << variables); ++x)
                if (satisfies(x, false)) solutions.push_back(x);
            const auto result = cp::gf2_gauss_jordan<Bits>(a, b, variables);
            check(cp::gf2_rank<Bits>(a, variables) == result.rank, "gf2 rank");
            if (solutions.empty()) {
                check(result.status == cp::LinearSystemStatus::no_solution, "gf2 no solution");
                continue;
            }
            check(result.status == (solutions.size() == 1 ? cp::LinearSystemStatus::unique : cp::LinearSystemStatus::multiple), "gf2 status");
            check(result.nullspace_basis.size() == variables - result.rank && (std::size_t(1) << (variables - result.rank)) == solutions.size(), "gf2 nullity");
            std::set<std::size_t> span{0};
            for (const auto& v : result.nullspace_basis) {
                check(satisfies(v.to_ulong(), true), "gf2 nullspace vector");
                std::set<std::size_t> next = span;
                for (std::size_t x : span) next.insert(x ^ v.to_ulong());
                span = next;
            }
            std::vector<std::size_t> shifted;
            for (std::size_t x : span) shifted.push_back(x ^ result.particular.to_ulong());
            std::sort(shifted.begin(), shifted.end());
            check(shifted == solutions, "gf2 solution set");
        }
        // XOR 基底の交差：全要素の集合で比べる
        {
            const auto span = [](const std::vector<std::uint64_t>& xs) {
                std::set<std::uint64_t> s{0};
                for (auto v : xs) {
                    std::set<std::uint64_t> next = s;
                    for (auto x : s) next.insert(x ^ v);
                    s = next;
                }
                return s;
            };
            std::vector<std::uint64_t> xa(std::size_t(rnd(0, 4))), xb(std::size_t(rnd(0, 4)));
            for (auto& x : xa) x = std::uint64_t(rnd(0, 63));
            for (auto& x : xb) x = std::uint64_t(rnd(0, 63));
            if (!xa.empty() && !xb.empty() && chance(40)) xb[0] = xa[0];
            cp::XorBasis<> a, b;
            for (auto x : xa) a.insert(x);
            for (auto x : xb) b.insert(x);
            const auto sa = span(xa), sb = span(xb);
            std::set<std::uint64_t> both;
            for (auto x : sa)
                if (sb.count(x)) both.insert(x);
            check(span(cp::xor_space_intersection(a, b).basis()) == both, "xor space intersection");
        }
        // double の逆行列と特性多項式：整数の行列で、A·A⁻¹ ≈ I と nullopt ⇔ det = 0、係数は整数の特性多項式に近い
        {
            const std::size_t n = std::size_t(rnd(0, 4));
            Mat a = random_matrix(n, n, -5, 5);
            if (n >= 2 && chance(30)) a[1] = a[0];
            const auto inverse = cp::matrix_inverse(matrix<double>(a, n), 1e-9);
            check(inverse.has_value() == (expand(a, true) != 0), "double inverse singularity");
            if (inverse)
                for (std::size_t i = 0; i < n; ++i)
                    for (std::size_t j = 0; j < n; ++j) {
                        double s = 0;
                        for (std::size_t k = 0; k < n; ++k) s += double(a[i][k]) * (*inverse)(k, j);
                        check(std::abs(s - (i == j ? 1.0 : 0.0)) < 1e-6, "double inverse A*X = I");
                    }
            const auto c = cp::characteristic_polynomial(matrix<double>(a, n));
            const Poly want = characteristic_exact(a);
            check(c.size() == want.size(), "double characteristic size");
            for (std::size_t i = 0; i < want.size(); ++i) check(std::abs(c[i] - double(want[i])) <= 1e-6 * std::max(1.0, std::abs(double(want[i]))), "double characteristic");
        }
        // GF(2) の多項式：64 ビット整数のビット演算（繰り上がり無しの積・割り算）と比べる
        {
            const auto degree = [](std::uint64_t x) { return x ? 63 - __builtin_clzll(x) : -1; };
            const auto clmul = [](std::uint64_t x, std::uint64_t y) {
                std::uint64_t r = 0;
                for (int i = 0; i < 32; ++i)
                    if (y >> i & 1) r ^= x << i;
                return r;
            };
            const auto remainder = [&](std::uint64_t x, std::uint64_t y) {
                for (int i = degree(x); i >= degree(y); --i)
                    if (x >> i & 1) x ^= y << (i - degree(y));
                return x;
            };
            const auto poly = [](std::uint64_t x) { return cp::GF2Polynomial(cp::BigInt(ll(x))); };
            const auto value = [](const cp::GF2Polynomial& x) { return std::uint64_t(small(x.bits())); };
            const std::uint64_t a = std::uint64_t(rnd(0, 4095)), b = std::vector<std::uint64_t>{0, 1, 2, 3, std::uint64_t(rnd(0, 4095)), std::uint64_t(rnd(0, 63))}[std::size_t(rnd(0, 5))];
            check(value(poly(a) * poly(b)) == clmul(a, b), "gf2 polynomial multiply");
            if (b) {
                const auto qr = divmod(poly(a), poly(b));
                check(degree(value(qr.second)) < degree(b) && (clmul(value(qr.first), b) ^ value(qr.second)) == a, "gf2 polynomial divmod");
            } else check(thrown([&] { (void)divmod(poly(a), poly(b)); }) == "domain_error", "gf2 polynomial division by zero");
            const auto bezout = cp::gf2_polynomial_extended_gcd(poly(a), poly(b));
            const std::uint64_t g = value(bezout.gcd);
            check((clmul(value(bezout.first), a) ^ clmul(value(bezout.second), b)) == g, "gf2 polynomial bezout");
            check(g ? remainder(a, g) == 0 && remainder(b, g) == 0 : a == 0 && b == 0, "gf2 polynomial gcd divides");
            check(value(cp::gf2_polynomial_gcd(poly(a), poly(b))) == g, "gf2 polynomial gcd");
            if (degree(b) >= 1) {
                const auto inverse = cp::gf2_polynomial_inverse(poly(a), poly(b));
                check(inverse.has_value() == (g == 1), "gf2 polynomial inverse exists");
                if (inverse) check(remainder(clmul(a, value(*inverse)), b) == 1 && degree(value(*inverse)) < degree(b), "gf2 polynomial inverse");
                const ll e = rnd(0, 20);
                std::uint64_t want = remainder(1, b);
                for (ll i = 0; i < e; ++i) want = remainder(clmul(want, remainder(a, b)), b);
                check(value(cp::gf2_polynomial_power(poly(a), std::uint64_t(e), poly(b))) == want, "gf2 polynomial power");
            }
            bool irreducible = degree(a) >= 1;
            for (std::uint64_t q = 2; irreducible && degree(q) <= degree(a) / 2; ++q)
                if (remainder(a, q) == 0) irreducible = false;
            check(cp::gf2_polynomial_is_irreducible(poly(a)) == irreducible, "gf2 polynomial irreducible");
        }
    }
}

// ---- 例外の種類 ------------------------------------------------------------------------------------------------
void exceptions() {
    const cp::Matrix<int> wide{{1, 2, 3}, {4, 5, 6}}, one{{1}};
    const auto expect = [](const std::string& kind, const std::string& what, auto&& f) { check(thrown(f) == kind, what + ": " + kind); };
    expect("invalid_argument", "inverse needs a square matrix", [&] { (void)cp::matrix_inverse_mod(wide); });
    expect("invalid_argument", "characteristic polynomial needs a square matrix", [&] { (void)cp::characteristic_polynomial_mod(wide); });
    expect("invalid_argument", "minimal polynomial needs a square matrix", [&] { (void)cp::matrix_minimal_polynomial_mod(wide); });
    expect("invalid_argument", "frobenius needs a square matrix", [&] { (void)cp::frobenius_normal_form(wide); });
    expect("invalid_argument", "intersection dimensions", [&] { (void)cp::linear_space_intersection_mod(one, wide); });
    expect("invalid_argument", "pfaffian needs an alternating matrix", [&] { (void)cp::pfaffian_mod(cp::Matrix<int>{{1, 0}, {0, 0}}); });
    expect("invalid_argument", "determinant needs a square matrix", [&] { (void)cp::determinant_integer(wide); });
    expect("invalid_argument", "hafnian needs a symmetric matrix", [&] { (void)cp::hafnian(cp::Matrix<ll>{{0, 1}, {2, 0}}); });
    expect("overflow_error", "permanent long long overflow", [&] { (void)cp::permanent(cp::Matrix<ll>{{1LL << 62, 1LL << 62}, {1LL << 62, 1LL << 62}}); });
    expect("overflow_error", "sparse long long overflow", [&] { (void)cp::SparseMatrix<ll>(1, 1, {{0, 0, 1LL << 62}}).multiply({4}); });
    expect("out_of_range", "sparse entry outside", [&] { (void)cp::SparseMatrix<int>(2, 2, {{2, 0, 1}}); });
    expect("invalid_argument", "gf2 unused high bits", [&] { (void)cp::gf2_gauss_jordan<3>({std::bitset<3>("100")}, {1}, 2); });
    expect("invalid_argument", "gf2 right-hand side", [&] { (void)cp::gf2_gauss_jordan<3>({std::bitset<3>("001")}, {2}); });
    expect("invalid_argument", "congruence modulus", [&] { (void)cp::solve_congruence_system(one, std::vector<ll>{1}, cp::BigInt(0)); });
    expect("invalid_argument", "gf2 polynomial negative", [&] { (void)cp::GF2Polynomial(cp::BigInt(-1)); });
    expect("invalid_argument", "gf2 polynomial modulus degree", [&] { (void)cp::gf2_polynomial_power(cp::GF2Polynomial(cp::BigInt(3)), 2, cp::GF2Polynomial(cp::BigInt(1))); });
    expect("invalid_argument", "extension modulus reducible", [&] { cp::FiniteExtensionField<5> field({1, 0, 1}); });
    expect("domain_error", "extension inverse of zero", [&] { (void)cp::FiniteExtensionField<3>({1, 0, 1}).inverse({0, 0}); });
    expect("invalid_argument", "low rank dimensions", [&] { (void)cp::low_rank_determinant_ratio_mod(one, cp::Matrix<int>{{1, 2}}, one); });
    cp::FastCharacteristicPolynomialOptions zero_cutoff;
    zero_cutoff.strassen_cutoff = 0;
    expect("invalid_argument", "strassen cutoff", [&] { (void)cp::characteristic_polynomial_fast(one, zero_cutoff); });
}
} // namespace

int main() {
    prime_apis<2>(1200);
    prime_apis<3>(1200);
    prime_apis<5>(900);
    prime_apis<7>(900);
    prime_apis<97>(900);
    prime_apis<998244353>(1200);
    any_mod_apis<1>(600);
    any_mod_apis<12>(1200);
    any_mod_apis<97>(900);
    any_mod_apis<998244353>(900);
    extension_field<2>(900);
    extension_field<3>(900);
    extension_field<5>(900);
    extension_field<7>(900);
    extension_field<17>(600);
    tropical<false>(900, cp::MinPlusSemiring<ll>{}, "min-plus");
    tropical<true>(900, cp::MaxPlusSemiring<ll>{}, "max-plus");
    boolean_semiring(900);
    integer_apis(1800);
    exceptions();
    std::cout << "linear_algebra random test: " << checks << " checks passed\n";
}
