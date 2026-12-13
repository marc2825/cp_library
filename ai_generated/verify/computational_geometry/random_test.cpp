// 計算幾何（computational_geometry/）の API を、素朴な別実装と乱択で比べる。
// ・凸包の層・ミンコフスキー和・最遠点対・凸多角形の最遠点・動的凸包：凸包の頂点を総当たり（他の 2 点の線分か 3 点の三角形に
//   入る点は頂点でない）で求めて比べる。
// ・半平面の共通部分・凸多角形の共通部分：半整数の格子点が条件を満たす ⇔ 結果の多角形に入ることを確かめる。
// ・Pick・有理数の格子点・三角形内の点の数：箱の中の格子点を数える。長方形の和集合：単位格子を塗る。
// ・多角形の和集合の面積：頂点と辺の交点の x で縦に切った帯ごとに、帯の中央の縦線の上の長さ × 幅（帯の中では長さが x の一次式
//   なので厳密）で比べる。
// ・線分のアレンジメント：交点を有理数で直接求めて頂点と辺を比べる。平面埋め込み：オイラーの公式と半辺の構造。
// ・三角形分割・Delaunay（空円性）・ボロノイ（各領域の頂点が自分のサイトに最も近い）・三次元の凸包（閉じた外向きの面、全点が内側）。
// ・頑健な判定：BigInt と __int128 で行列式を直接求める（ほぼ退化した入力を作って比べる）。
// ・円：交点・接線は整数の入力で個数を厳密に分類し、点が円周上・直線上にあることを確かめる。最小包含円は候補の総当たり。
//   円と多角形・2 円・円の和集合の面積は、縦線の上の長さを x = m + h sin t と置いた Gauss–Legendre で積分して比べる。
// ・多角形の重心は階段状の多角形（長方形の和）の重心と比べる。三次元の浮動小数点の基本操作は性質で確かめる。
// verify/run_computational_geometry.py が debug/release（と --sanitize）で実行する。
#include <algorithm>
#include <array>
#include <cmath>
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
#include "computational_geometry/all.hpp"

namespace {
namespace G = cp::geometry;
namespace E = cp::geometry::exact;
namespace F = cp::geometry::floating;
namespace R = cp::geometry::rational;
namespace S = cp::geometry::spatial;
using cp::BigInt;
using cp::BigRational;
using G::Location;
using std::size_t;
using std::string;
using std::vector;
using Q = BigRational;
using P = E::Point;

std::mt19937_64 rng(322);
size_t checks = 0;
void check(bool ok, const string &what) {
    ++checks;
    if (!ok) {
        std::cerr << "FAILED: " << what << "\n";
        std::exit(1);
    }
}
template <class Exception, class Fn> void throws(Fn fn, const string &what) {
    bool ok = false;
    try {
        fn();
    } catch (const Exception &) {
        ok = true;
    }
    check(ok, what);
}
long long ri(long long lo, long long hi) { return lo + static_cast<long long>(rng() % static_cast<unsigned long long>(hi - lo + 1)); }
bool near(long double a, long double b, long double tol = 1e-9L) {
    return std::fabs(a - b) <= tol * std::max({1.0L, std::fabs(a), std::fabs(b)});
}
string show(const vector<P> &p) {
    string s;
    for (auto q : p)
        s += "(" + std::to_string(q.x) + "," + std::to_string(q.y) + ")";
    return s;
}

// ---- 整数の点：総当たりの凸包 ------------------------------------------------------------------------------------------
vector<P> points(size_t n, long long lo, long long hi) {
    vector<P> p(n);
    for (auto &q : p)
        q = {ri(lo, hi), ri(lo, hi)};
    return p;
}
long long cross3(P a, P b, P c) { return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x); }
long long d2(P a, P b) { return (a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y); }
bool on_segment(P a, P b, P p) {
    return !cross3(a, b, p) && std::min(a.x, b.x) <= p.x && p.x <= std::max(a.x, b.x) && std::min(a.y, b.y) <= p.y &&
           p.y <= std::max(a.y, b.y);
}
bool in_triangle(P a, P b, P c, P p) {
    const long long s[3] = {cross3(a, b, p), cross3(b, c, p), cross3(c, a, p)};
    return (s[0] >= 0 && s[1] >= 0 && s[2] >= 0) || (s[0] <= 0 && s[1] <= 0 && s[2] <= 0);
}
vector<P> unique_points(vector<P> p) {
    std::sort(p.begin(), p.end());
    p.erase(std::unique(p.begin(), p.end()), p.end());
    return p;
}
// 凸包の頂点（辺の途中の点を除く）：他の 2 点の線分の上か、他の 3 点の三角形に入る点は頂点でない
vector<P> hull_vertices(const vector<P> &input) {
    const auto p = unique_points(input);
    vector<P> out;
    for (size_t i = 0; i < p.size(); ++i) {
        bool covered = false;
        for (size_t a = 0; a < p.size() && !covered; ++a)
            for (size_t b = a + 1; b < p.size() && !covered; ++b) {
                if (a == i || b == i)
                    continue;
                if (on_segment(p[a], p[b], p[i]))
                    covered = true;
                for (size_t c = b + 1; c < p.size() && !covered; ++c)
                    if (c != i && cross3(p[a], p[b], p[c]) && in_triangle(p[a], p[b], p[c], p[i]))
                        covered = true;
            }
        if (!covered)
            out.push_back(p[i]);
    }
    return out;
}
// 頂点の集合 V の閉じた凸包：周上なら boundary、内側なら inside
Location locate(const vector<P> &v, P q) {
    if (v.empty())
        return Location::outside;
    for (size_t a = 0; a < v.size(); ++a)
        for (size_t b = 0; b < v.size(); ++b) {
            if (a == b && !(v.size() == 1 && v[a] == q))
                continue;
            if (a == b || on_segment(v[a], v[b], q)) {
                bool positive = true, negative = true; // v[a]v[b] を通る直線の片側に全頂点があれば辺
                for (auto w : v) {
                    positive = positive && cross3(v[a], v[b], w) >= 0;
                    negative = negative && cross3(v[a], v[b], w) <= 0;
                }
                if (positive || negative)
                    return Location::boundary;
            }
        }
    for (size_t a = 0; a < v.size(); ++a)
        for (size_t b = a + 1; b < v.size(); ++b)
            for (size_t c = b + 1; c < v.size(); ++c)
                if (in_triangle(v[a], v[b], v[c], q) && cross3(v[a], v[b], v[c]))
                    return Location::inside;
    return Location::outside;
}
bool strictly_convex_ccw(const vector<P> &h) {
    if (h.size() < 3)
        return true;
    for (size_t i = 0; i < h.size(); ++i)
        if (cross3(h[i], h[(i + 1) % h.size()], h[(i + 2) % h.size()]) <= 0)
            return false;
    return true;
}
std::set<std::pair<long long, long long>> as_set(const vector<P> &p) {
    std::set<std::pair<long long, long long>> s;
    for (auto q : p)
        s.insert({q.x, q.y});
    return s;
}
long long area2(const vector<P> &p) {
    long long s = 0;
    for (size_t i = 0; i < p.size(); ++i)
        s += p[i].x * p[(i + 1) % p.size()].y - p[i].y * p[(i + 1) % p.size()].x;
    return s;
}
// 原点のまわりの星形の多角形（反時計回り、重複なし）。単純でなければ空
vector<P> star_polygon(int n, int rmin, int rmax) {
    const long double pi = std::acos(-1.0L);
    vector<std::pair<long double, P>> v;
    for (int k = 0; k < n; ++k) {
        const long double t = 2 * pi * (k + (rng() % 100) / 200.0L) / n;
        const long double r = static_cast<long double>(ri(rmin, rmax));
        v.push_back({t, P{std::llround(r * std::cos(t)), std::llround(r * std::sin(t))}});
    }
    vector<P> p;
    for (auto &x : v)
        if (std::find(p.begin(), p.end(), x.second) == p.end())
            p.push_back(x.second);
    if (p.size() < 3 || area2(p) <= 0)
        return {};
    const size_t m = p.size();
    for (size_t i = 0; i < m; ++i)
        for (size_t j = i + 1; j < m; ++j) {
            const P a = p[i], b = p[(i + 1) % m], c = p[j], d = p[(j + 1) % m];
            if (j == i + 1 || (i == 0 && j == m - 1)) {
                if (on_segment(a, b, d) && d != a && d != b && j == i + 1)
                    return {};
                if (on_segment(c, d, a) && a != c && a != d)
                    return {};
                if (on_segment(a, b, c) && c != a && c != b)
                    return {};
                if (on_segment(c, d, b) && b != c && b != d)
                    return {};
                continue;
            }
            const long long s1 = cross3(a, b, c), s2 = cross3(a, b, d), s3 = cross3(c, d, a), s4 = cross3(c, d, b);
            if ((s1 * s2 < 0 && s3 * s4 < 0) || on_segment(a, b, c) || on_segment(a, b, d) || on_segment(c, d, a) ||
                on_segment(c, d, b))
                return {};
        }
    return p;
}
// 整数の多角形の内外（周上は boundary）
Location polygon_location(const vector<P> &p, P q) {
    bool inside = false;
    for (size_t i = 0; i < p.size(); ++i) {
        const P a = p[i], b = p[(i + 1) % p.size()];
        if (on_segment(a, b, q))
            return Location::boundary;
        if ((a.y > q.y) != (b.y > q.y)) {
            const long long lhs = (q.x - a.x) * (b.y - a.y), rhs = (b.x - a.x) * (q.y - a.y);
            if (b.y > a.y ? lhs < rhs : lhs > rhs)
                inside = !inside;
        }
    }
    return inside ? Location::inside : Location::outside;
}

// ---- 有理数の点 ----------------------------------------------------------------------------------------------------------
R::Point rp(P p) { return R::Point(p); }
R::Point rp(long long x, long long y, long long d = 1) { return {Q(BigInt(x), BigInt(d)), Q(BigInt(y), BigInt(d))}; }
vector<R::Point> rps(const vector<P> &p) {
    vector<R::Point> out;
    for (auto q : p)
        out.push_back(rp(q));
    return out;
}
Q rcross(const R::Point &a, const R::Point &b, const R::Point &c) {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}
Q rd2(const R::Point &a, const R::Point &b) { return (a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y); }
bool ron_segment(const R::Point &a, const R::Point &b, const R::Point &p) {
    return !rcross(a, b, p).sign() && std::min(a.x, b.x) <= p.x && p.x <= std::max(a.x, b.x) &&
           std::min(a.y, b.y) <= p.y && p.y <= std::max(a.y, b.y);
}
// 反時計回りの凸多角形（点・線分も）に閉じた意味で入るか。多角形が狭義凸で反時計回りなことも確かめる
bool rconvex_ccw(const vector<R::Point> &h) {
    for (size_t i = 0; i < h.size(); ++i)
        for (size_t j = i + 1; j < h.size(); ++j)
            if (h[i] == h[j])
                return false;
    if (h.size() < 3)
        return true;
    for (size_t i = 0; i < h.size(); ++i)
        if (rcross(h[i], h[(i + 1) % h.size()], h[(i + 2) % h.size()]).sign() <= 0)
            return false;
    return true;
}
bool rinside(const vector<R::Point> &h, const R::Point &q) {
    if (h.empty())
        return false;
    if (h.size() == 1)
        return h[0] == q;
    if (h.size() == 2)
        return ron_segment(h[0], h[1], q);
    for (size_t i = 0; i < h.size(); ++i)
        if (rcross(h[i], h[(i + 1) % h.size()], q).sign() < 0)
            return false;
    return true;
}
Q rarea2(const vector<R::Point> &p) {
    Q s;
    for (size_t i = 0; i < p.size(); ++i)
        s += p[i].x * p[(i + 1) % p.size()].y - p[i].y * p[(i + 1) % p.size()].x;
    return s;
}
Q rabs(const Q &x) { return x.sign() < 0 ? -x : x; }

// ---- 凸包まわり ------------------------------------------------------------------------------------------------------------
void hulls(int trials) {
    for (int trial = 0; trial < trials; ++trial) {
        // 凸包（厳密・浮動小数点）、最近点対・直径
        {
            const auto p = points(ri(0, 12), -5, 5);
            const auto want = hull_vertices(p);
            for (bool keep : {false, true}) {
                const auto h = E::convex_hull(p, keep);
                std::set<std::pair<long long, long long>> boundary;
                for (auto q : p)
                    if (locate(want, q) == Location::boundary)
                        boundary.insert({q.x, q.y});
                check(as_set(h) == (keep ? boundary : as_set(want)) && h.size() == as_set(h).size(), "convex_hull " + show(p));
                if (!keep)
                    check(strictly_convex_ccw(h), "convex_hull ccw " + show(p));
                if (!h.empty())
                    check(h[0] == *std::min_element(p.begin(), p.end()), "convex_hull starts at the smallest point");
                vector<F::Point> fp;
                for (auto q : p)
                    fp.push_back(F::Point(static_cast<long double>(q.x), static_cast<long double>(q.y)));
                const auto fh = F::convex_hull(fp, keep, F::Tolerance());
                bool same = fh.size() == h.size();
                for (size_t i = 0; same && i < h.size(); ++i)
                    same = fh[i].x == h[i].x && fh[i].y == h[i].y;
                check(same, "floating convex_hull equals exact on integers " + show(p));
            }
            long long closest = -1, farthest = -1;
            for (size_t i = 0; i < p.size(); ++i)
                for (size_t j = i + 1; j < p.size(); ++j) {
                    closest = closest < 0 ? d2(p[i], p[j]) : std::min(closest, d2(p[i], p[j]));
                    farthest = std::max(farthest, d2(p[i], p[j]));
                }
            const auto c = E::closest_pair(p);
            check(p.size() < 2 ? !c : c && static_cast<long long>(c->squared_distance) == closest && c->first != c->second &&
                                          d2(p[c->first], p[c->second]) == closest,
                  "closest_pair " + show(p));
            const auto h = E::convex_hull(p);
            const auto dia = E::convex_diameter(h);
            check(p.empty() ? !dia : dia && static_cast<long long>(dia->squared_distance) == std::max(farthest, 0LL) &&
                                         d2(h[dia->first], h[dia->second]) == std::max(farthest, 0LL),
                  "convex_diameter " + show(p));
        }
        // 凸包の層：残った点の閉じた凸包の周上の点を 1 層として除く
        {
            const auto p = points(ri(1, 12), -4, 4);
            vector<int> want(p.size(), -1);
            vector<size_t> alive(p.size());
            for (size_t i = 0; i < p.size(); ++i)
                alive[i] = i;
            for (int depth = 0; !alive.empty(); ++depth) {
                vector<P> rest;
                for (auto i : alive)
                    rest.push_back(p[i]);
                const auto v = hull_vertices(rest);
                vector<size_t> next;
                for (auto i : alive)
                    if (locate(v, p[i]) == Location::boundary)
                        want[i] = depth;
                    else
                        next.push_back(i);
                alive = next;
            }
            check(E::convex_layers(p) == want, "convex_layers " + show(p));
        }
        // ミンコフスキー和：全組の和の凸包の頂点
        {
            const auto a = points(ri(1, 6), -3, 3), b = points(ri(1, 6), -3, 3);
            vector<P> sums;
            for (auto u : a)
                for (auto v : b)
                    sums.push_back(u + v);
            const auto got = E::minkowski_sum(a, b);
            check(as_set(got) == as_set(hull_vertices(sums)) && got.size() == as_set(got).size() && strictly_convex_ccw(got),
                  "minkowski_sum " + show(a) + " " + show(b));
        }
        // 最遠点対：全点対。添字はその座標が最初に現れる位置。浮動小数点版も同じ値
        {
            const auto p = points(ri(0, 12), -6, 6);
            long long best = 0;
            for (auto u : p)
                for (auto v : p)
                    best = std::max(best, d2(u, v));
            const auto r = E::farthest_pair(p);
            vector<F::Point> fp;
            for (auto q : p)
                fp.push_back(F::Point(static_cast<long double>(q.x), static_cast<long double>(q.y)));
            const auto f = F::farthest_pair(fp);
            if (p.empty()) {
                check(!r && !f, "farthest_pair of nothing");
                continue;
            }
            const auto first = [&](size_t i) { return static_cast<size_t>(std::find(p.begin(), p.end(), p[i]) - p.begin()); };
            check(r && static_cast<long long>(r->squared_distance) == best && d2(p[r->first], p[r->second]) == best &&
                      first(r->first) == r->first && first(r->second) == r->second,
                  "farthest_pair " + show(p));
            check(f && f->squared_distance == static_cast<long double>(best) && d2(p[f->first], p[f->second]) == best &&
                      first(f->first) == f->first && first(f->second) == f->second,
                  "floating farthest_pair " + show(p));
        }
        // 凸多角形の各頂点の最遠点：どの順に並べても、全点対の最大と同じ距離の頂点を返す
        {
            auto v = hull_vertices(points(ri(3, 10), -6, 6));
            std::shuffle(v.begin(), v.end(), rng);
            if (v.size() >= 3) {
                const auto r = E::convex_farthest_neighbors(v);
                bool ok = r.size() == v.size();
                for (size_t i = 0; ok && i < v.size(); ++i) {
                    long long best = 0;
                    for (auto q : v)
                        best = std::max(best, d2(v[i], q));
                    ok = r[i].squared_distance == BigInt(best) && r[i].index < v.size() && d2(v[i], v[r[i].index]) == best;
                }
                check(ok, "convex_farthest_neighbors " + show(v));
                auto bad = v;
                bad.push_back(bad[0]);
                throws<std::invalid_argument>([&] { E::convex_farthest_neighbors(bad); }, "convex_farthest_neighbors duplicate");
            }
        }
        // 動的凸包：多重集合を直接持ち、hull・support・contains を総当たりで
        {
            E::DynamicConvexHull h(static_cast<size_t>(ri(1, 4)));
            vector<P> multiset;
            for (int k = 0; k < 30; ++k) {
                const auto t = ri(0, 5);
                const P p{ri(-4, 4), ri(-4, 4)};
                if (t <= 1) {
                    h.insert(p);
                    multiset.push_back(p);
                } else if (t == 2) {
                    const P q = !multiset.empty() && ri(0, 1) ? multiset[static_cast<size_t>(ri(0, static_cast<long long>(multiset.size()) - 1))] : p;
                    const auto it = std::find(multiset.begin(), multiset.end(), q);
                    const bool present = it != multiset.end();
                    if (present)
                        multiset.erase(it);
                    check(h.erase(q) == present, "dynamic hull erase");
                } else if (t == 3) {
                    const auto s = h.support(p);
                    if (multiset.empty())
                        check(!s, "dynamic hull support of nothing");
                    else {
                        long long best = multiset[0].x * p.x + multiset[0].y * p.y;
                        for (auto q : multiset)
                            best = std::max<long long>(best, q.x * p.x + q.y * p.y);
                        check(s && std::find(multiset.begin(), multiset.end(), *s) != multiset.end() &&
                                  s->x * p.x + s->y * p.y == best,
                              "dynamic hull support");
                    }
                } else if (t == 4) {
                    const auto &hull = h.hull();
                    check(as_set(hull) == as_set(hull_vertices(multiset)) && hull.size() == as_set(hull).size() &&
                              strictly_convex_ccw(hull),
                          "dynamic hull hull " + show(multiset));
                } else
                    check(h.contains(p) == locate(hull_vertices(multiset), p), "dynamic hull contains " + show(multiset));
            }
        }
    }
    throws<std::invalid_argument>([] { E::DynamicConvexHull h(0); }, "dynamic hull B = 0");
}

// ---- 半平面・凸多角形の共通部分 --------------------------------------------------------------------------------------------
void intersections(int trials) {
    for (int trial = 0; trial < trials; ++trial) {
        // 半平面の共通部分：半整数の格子点が全部の半平面と箱に入る ⇔ 結果の多角形に入る。浮動小数点版の面積も同じ
        {
            vector<std::pair<P, P>> lines;
            for (auto k = ri(0, 4); k-- > 0;) {
                P a, b;
                do {
                    a = {ri(-3, 3), ri(-3, 3)};
                    b = {ri(-3, 3), ri(-3, 3)};
                } while (a == b);
                lines.push_back({a, b});
            }
            const P lo{ri(-4, 0), ri(-4, 0)}, hi{ri(0, 4), ri(0, 4)};
            vector<E::Line> el;
            vector<F::Line> fl;
            for (auto &l : lines) {
                el.push_back(E::Line(l.first, l.second));
                fl.push_back(F::Line(F::Point(static_cast<long double>(l.first.x), static_cast<long double>(l.first.y)),
                                     F::Point(static_cast<long double>(l.second.x), static_cast<long double>(l.second.y))));
            }
            vector<R::Point> poly;
            for (auto &q : E::half_plane_intersection(el, lo, hi))
                poly.push_back(R::Point(q));
            check(rconvex_ccw(poly), "half_plane_intersection convex");
            for (long long x = 2 * lo.x - 1; x <= 2 * hi.x + 1; ++x)
                for (long long y = 2 * lo.y - 1; y <= 2 * hi.y + 1; ++y) {
                    bool want = 2 * lo.x <= x && x <= 2 * hi.x && 2 * lo.y <= y && y <= 2 * hi.y;
                    for (auto &l : lines)
                        want = want && cross3(l.first * 2, l.second * 2, P{x, y}) >= 0;
                    check(rinside(poly, rp(x, y, 2)) == want, "half_plane_intersection membership");
                }
            const auto fpoly = F::half_plane_intersection(fl, F::Point(static_cast<long double>(lo.x), static_cast<long double>(lo.y)),
                                                          F::Point(static_cast<long double>(hi.x), static_cast<long double>(hi.y)));
            check(near(F::polygon_area(fpoly), R::approximate(rabs(rarea2(poly)) / Q(2)), 1e-9L), "floating half_plane_intersection area");
        }
        // 凸多角形の共通部分：半整数の格子点が両方の凸包に入る ⇔ 結果に入る
        {
            const auto a = points(ri(1, 6), -3, 3), b = points(ri(1, 6), -3, 3);
            const auto got = R::convex_polygon_intersection(rps(a), rps(b));
            check(rconvex_ccw(got), "convex_polygon_intersection convex");
            vector<P> a2, b2;
            for (auto q : a)
                a2.push_back(q * 2);
            for (auto q : b)
                b2.push_back(q * 2);
            const auto ha = hull_vertices(a2), hb = hull_vertices(b2);
            for (long long x = -7; x <= 7; ++x)
                for (long long y = -7; y <= 7; ++y)
                    check(rinside(got, rp(x, y, 2)) == (locate(ha, {x, y}) != Location::outside && locate(hb, {x, y}) != Location::outside),
                          "convex_polygon_intersection membership " + show(a) + " " + show(b));
        }
    }
    throws<std::invalid_argument>([] { E::half_plane_intersection({}, P{1, 0}, P{0, 0}); }, "half_plane_intersection reversed box");
}

// ---- 格子点・長方形・多角形の和集合 -----------------------------------------------------------------------------------------
// 単純多角形の和集合の面積：頂点と辺どうしの交点の x で帯に切り、帯の中央の縦線の上で各多角形の区間（偶奇）の和集合の長さを取る
Q union_area(const vector<vector<P>> &polygons) {
    vector<Q> xs;
    vector<std::pair<P, P>> edges;
    for (auto &p : polygons)
        for (size_t i = 0; i < p.size(); ++i) {
            xs.push_back(Q(p[i].x));
            if (p[i] != p[(i + 1) % p.size()])
                edges.push_back({p[i], p[(i + 1) % p.size()]});
        }
    for (size_t i = 0; i < edges.size(); ++i)
        for (size_t j = i + 1; j < edges.size(); ++j) {
            const auto [a, b] = edges[i];
            const auto [c, d] = edges[j];
            const long long den = (b.x - a.x) * (d.y - c.y) - (b.y - a.y) * (d.x - c.x);
            if (!den)
                continue;
            const long long tn = (c.x - a.x) * (d.y - c.y) - (c.y - a.y) * (d.x - c.x);
            const long long un = (c.x - a.x) * (b.y - a.y) - (c.y - a.y) * (b.x - a.x);
            const auto within = [&](long long n) { return den > 0 ? 0 <= n && n <= den : den <= n && n <= 0; };
            if (within(tn) && within(un))
                xs.push_back(Q(a.x) + Q(BigInt(tn), BigInt(den)) * Q(b.x - a.x));
        }
    std::sort(xs.begin(), xs.end());
    xs.erase(std::unique(xs.begin(), xs.end()), xs.end());
    Q total;
    for (size_t k = 0; k + 1 < xs.size(); ++k) {
        const Q x = (xs[k] + xs[k + 1]) / Q(2);
        vector<std::pair<Q, Q>> intervals;
        for (auto &p : polygons) {
            vector<Q> ys;
            for (size_t i = 0; i < p.size(); ++i) {
                const P a = p[i], b = p[(i + 1) % p.size()];
                if ((Q(a.x) < x) != (Q(b.x) < x))
                    ys.push_back(Q(a.y) + Q(b.y - a.y) * (x - Q(a.x)) / Q(b.x - a.x));
            }
            std::sort(ys.begin(), ys.end());
            for (size_t i = 0; i + 1 < ys.size(); i += 2)
                intervals.push_back({ys[i], ys[i + 1]});
        }
        std::sort(intervals.begin(), intervals.end());
        Q length, end;
        bool open = false;
        for (auto &[l, r] : intervals) {
            if (!open || end < l) {
                length += r - l;
                end = r;
                open = true;
            } else if (end < r) {
                length += r - end;
                end = r;
            }
        }
        total += length * (xs[k + 1] - xs[k]);
    }
    return total;
}
void lattices(int trials) {
    for (int trial = 0; trial < trials; ++trial) {
        // Pick：箱の中の全格子点を数える（星形の単純多角形、向きは両方）
        {
            auto poly = star_polygon(static_cast<int>(ri(3, 8)), 2, 5);
            if (!poly.empty()) {
                long long interior = 0, boundary = 0;
                for (long long x = -6; x <= 6; ++x)
                    for (long long y = -6; y <= 6; ++y) {
                        const auto l = polygon_location(poly, {x, y});
                        interior += l == Location::inside;
                        boundary += l == Location::boundary;
                    }
                if (ri(0, 1))
                    std::reverse(poly.begin(), poly.end());
                const auto r = E::lattice_polygon_count(poly);
                check(static_cast<long long>(r.interior) == interior && static_cast<long long>(r.boundary) == boundary, "Pick " + show(poly));
            }
        }
        // 長方形の和集合：単位格子の塗りつぶし。多角形の和集合（長方形として）、原点を角とする長方形も
        {
            vector<E::Rectangle> rects;
            vector<vector<P>> polys;
            std::set<std::pair<long long, long long>> cells;
            for (auto k = ri(0, 5); k-- > 0;) {
                long long x1 = ri(-4, 4), x2 = ri(-4, 4), y1 = ri(-4, 4), y2 = ri(-4, 4);
                if (x1 > x2)
                    std::swap(x1, x2);
                if (y1 > y2)
                    std::swap(y1, y2);
                rects.push_back({x1, y1, x2, y2});
                polys.push_back({{x1, y1}, {x2, y1}, {x2, y2}, {x1, y2}});
                for (long long x = x1; x < x2; ++x)
                    for (long long y = y1; y < y2; ++y)
                        cells.insert({x, y});
            }
            long long perimeter = 0;
            for (auto [x, y] : cells)
                for (auto [u, w] : {std::pair{1, 0}, {-1, 0}, {0, 1}, {0, -1}})
                    perimeter += !cells.count({x + u, y + w});
            const auto m = E::rectangle_union_measure(rects);
            check(m.area == BigInt(static_cast<long long>(cells.size())) && m.perimeter == BigInt(perimeter), "rectangle_union_measure");
            check(E::rectangle_union_area(rects) == m.area && E::rectangle_union_perimeter(rects) == m.perimeter, "rectangle_union_area/perimeter");
            vector<vector<R::Point>> rpolys;
            for (auto &p : polys)
                rpolys.push_back(rps(p));
            check(R::polygon_union_area(rpolys) == Q(static_cast<long long>(cells.size())), "polygon_union_area of rectangles");
            E::OriginRectangleUnion u;
            std::set<std::pair<long long, long long>> seen;
            for (auto k = ri(1, 6); k-- > 0;) {
                const long long x = ri(0, 5), y = ri(0, 5);
                for (long long i = 0; i < x; ++i)
                    for (long long j = 0; j < y; ++j)
                        seen.insert({i, j});
                check(u.insert(x, y) == BigInt(static_cast<long long>(seen.size())) && u.area() == BigInt(static_cast<long long>(seen.size())),
                      "origin_rectangle_union");
            }
        }
        // 多角形の和集合：星形の単純多角形 1〜3 個を、縦の帯で厳密に測った面積と比べる
        {
            vector<vector<P>> polys;
            for (auto k = ri(1, 3); k-- > 0;) {
                auto p = star_polygon(static_cast<int>(ri(3, 6)), 1, 4);
                if (p.empty())
                    continue;
                const P shift{ri(-2, 2), ri(-2, 2)};
                for (auto &q : p)
                    q = q + shift;
                if (ri(0, 1))
                    std::reverse(p.begin(), p.end());
                polys.push_back(p);
            }
            vector<vector<R::Point>> rpolys;
            for (auto &p : polys)
                rpolys.push_back(rps(p));
            check(R::polygon_union_area(rpolys) == union_area(polys), "polygon_union_area of star polygons");
        }
        // 有理数の凸多角形の格子点：6 倍した整数の座標で数える。integer_hull は内側の格子点の凸包
        {
            vector<R::Point> v;
            vector<P> v6;
            for (auto k = ri(1, 6); k-- > 0;) {
                const long long d[4] = {1, 2, 3, 6};
                const long long dx = d[ri(0, 3)], dy = d[ri(0, 3)], nx = ri(-12, 12) * dx / 6 * 6 / dx, ny = ri(-12, 12);
                (void)nx;
                const long long x6 = ri(-12 * dx, 12 * dx) * (6 / dx), y6 = ny * (6 / dy) * dy / dy;
                v6.push_back({x6, y6});
                v.push_back(rp(x6, y6, 6));
            }
            const auto h6 = hull_vertices(v6);
            vector<P> inside;
            for (long long x = -14; x <= 14; ++x)
                for (long long y = -14; y <= 14; ++y)
                    if (locate(h6, {6 * x, 6 * y}) != Location::outside)
                        inside.push_back({x, y});
            check(R::count_lattice_points(v) == BigInt(static_cast<long long>(inside.size())), "count_lattice_points");
            std::set<std::pair<long long, long long>> got;
            for (auto &q : R::integer_hull(v)) {
                check(q.x.denominator() == BigInt(1) && q.y.denominator() == BigInt(1), "integer_hull has integer points");
                got.insert({std::stoll(q.x.numerator().to_string()), std::stoll(q.y.numerator().to_string())});
            }
            check(got == as_set(hull_vertices(inside)), "integer_hull");
        }
        // 三角形内の点の数：向きの符号で総当たり
        {
            const auto p = points(ri(0, 40), -5, 5);
            const E::TrianglePointCounter counter(p);
            for (auto k = ri(1, 6); k-- > 0;) {
                const auto t = points(3, -5, 5);
                const bool closed = ri(0, 1);
                long long want = 0;
                for (auto q : p) {
                    if (!cross3(t[0], t[1], t[2]))
                        want += closed && (on_segment(t[0], t[1], q) || on_segment(t[1], t[2], q) || on_segment(t[2], t[0], q));
                    else {
                        const long long s[3] = {cross3(t[0], t[1], q), cross3(t[1], t[2], q), cross3(t[2], t[0], q)};
                        want += closed ? (s[0] >= 0 && s[1] >= 0 && s[2] >= 0) || (s[0] <= 0 && s[1] <= 0 && s[2] <= 0)
                                       : (s[0] > 0 && s[1] > 0 && s[2] > 0) || (s[0] < 0 && s[1] < 0 && s[2] < 0);
                    }
                }
                check(static_cast<long long>(counter.count(t[0], t[1], t[2], closed)) == want, "TrianglePointCounter " + show(p) + " " + show(t));
            }
        }
    }
    throws<std::invalid_argument>([] { E::lattice_polygon_count({{0, 0}, {1, 0}}); }, "Pick of two points");
    throws<std::domain_error>([] { E::lattice_polygon_count({{0, 0}, {1, 1}, {2, 2}}); }, "Pick of zero area");
    throws<std::invalid_argument>([] { E::rectangle_union_area({{3, 0, 1, 2}}); }, "reversed rectangle");
    throws<std::invalid_argument>([] { E::OriginRectangleUnion u; u.insert(3, -1); }, "origin rectangle with a negative side");
    throws<std::length_error>([] { R::integer_hull({rp(0, 0), rp(10, 0), rp(0, 10)}, 3); }, "integer_hull column limit");
}

// ---- 線分・平面分割・三角形分割 -----------------------------------------------------------------------------------------------
void subdivisions(int trials) {
    for (int trial = 0; trial < trials; ++trial) {
        // 線分のアレンジメント：頂点は端点と交点、辺は各線分の上の頂点を順に結んだ組（重なりは 1 本、segments は辺を含む線分）
        {
            vector<std::pair<P, P>> segs;
            vector<R::Segment> rsegs;
            for (auto k = ri(1, 6); k-- > 0;) {
                const P a{ri(-3, 3), ri(-3, 3)}, b{ri(-3, 3), ri(-3, 3)};
                segs.push_back({a, b});
                rsegs.push_back({rp(a), rp(b)});
            }
            vector<R::Point> vs;
            for (auto &s : rsegs) {
                vs.push_back(s.a);
                vs.push_back(s.b);
            }
            for (size_t i = 0; i < segs.size(); ++i)
                for (size_t j = i + 1; j < segs.size(); ++j) {
                    const auto [a, b] = segs[i];
                    const auto [c, d] = segs[j];
                    const long long den = (b.x - a.x) * (d.y - c.y) - (b.y - a.y) * (d.x - c.x);
                    if (!den)
                        continue;
                    const long long tn = (c.x - a.x) * (d.y - c.y) - (c.y - a.y) * (d.x - c.x);
                    const long long un = (c.x - a.x) * (b.y - a.y) - (c.y - a.y) * (b.x - a.x);
                    const auto within = [&](long long n) { return den > 0 ? 0 <= n && n <= den : den <= n && n <= 0; };
                    if (within(tn) && within(un))
                        vs.push_back({Q(a.x) + Q(BigInt(tn), BigInt(den)) * Q(b.x - a.x), Q(a.y) + Q(BigInt(tn), BigInt(den)) * Q(b.y - a.y)});
                }
            std::sort(vs.begin(), vs.end());
            vs.erase(std::unique(vs.begin(), vs.end()), vs.end());
            std::set<std::pair<R::Point, R::Point>> edges;
            for (auto &s : rsegs) {
                if (s.a == s.b)
                    continue;
                vector<std::pair<Q, R::Point>> on;
                for (auto &v : vs)
                    if (ron_segment(s.a, s.b, v))
                        on.push_back({(v.x - s.a.x) * (s.b.x - s.a.x) + (v.y - s.a.y) * (s.b.y - s.a.y), v});
                std::sort(on.begin(), on.end(), [](auto &u, auto &w) { return u.first < w.first; });
                for (size_t k = 0; k + 1 < on.size(); ++k)
                    edges.insert(std::minmax(on[k].second, on[k + 1].second));
            }
            const auto arr = R::segment_arrangement(rsegs);
            bool ok = arr.vertices == vs;
            std::set<std::pair<R::Point, R::Point>> got;
            for (auto &e : arr.edges) {
                ok = ok && e.from < arr.vertices.size() && e.to < arr.vertices.size();
                if (!ok)
                    break;
                const auto &u = arr.vertices[e.from], &w = arr.vertices[e.to];
                got.insert(std::minmax(u, w));
                vector<size_t> carriers;
                for (size_t i = 0; i < rsegs.size(); ++i)
                    if (rsegs[i].a != rsegs[i].b && ron_segment(rsegs[i].a, rsegs[i].b, u) && ron_segment(rsegs[i].a, rsegs[i].b, w))
                        carriers.push_back(i);
                auto listed = e.segments;
                std::sort(listed.begin(), listed.end());
                ok = ok && listed == carriers;
            }
            check(ok && got == edges && got.size() == arr.edges.size(), "segment_arrangement");
        }
        // 平面埋め込み：交わらない辺だけを足したグラフで、V − E + F = 1 + 連結成分の数、半辺の構造、双対辺は E 本
        {
            const auto p = unique_points(points(ri(2, 9), -4, 4));
            vector<std::pair<size_t, size_t>> edges;
            const auto crosses = [](P a, P b, P c, P d) {
                return cross3(a, b, c) * cross3(a, b, d) < 0 && cross3(c, d, a) * cross3(c, d, b) < 0;
            };
            for (int k = 0; k < 14; ++k) {
                const auto u = static_cast<size_t>(ri(0, static_cast<long long>(p.size()) - 1)), v = static_cast<size_t>(ri(0, static_cast<long long>(p.size()) - 1));
                if (u == v || std::count(edges.begin(), edges.end(), std::pair{u, v}) || std::count(edges.begin(), edges.end(), std::pair{v, u}))
                    continue;
                bool ok = true;
                for (size_t i = 0; i < p.size() && ok; ++i)
                    ok = i == u || i == v || !on_segment(p[u], p[v], p[i]);
                for (auto [x, y] : edges) {
                    if (!ok)
                        break;
                    const bool shared = x == u || x == v || y == u || y == v;
                    if (!shared && (crosses(p[u], p[v], p[x], p[y]) || on_segment(p[u], p[v], p[x]) || on_segment(p[u], p[v], p[y]) ||
                                    on_segment(p[x], p[y], p[u]) || on_segment(p[x], p[y], p[v])))
                        ok = false;
                    if (shared && !cross3(p[u], p[v], p[x]) && !cross3(p[u], p[v], p[y]))
                        ok = false; // 同じ直線の上で端点を共有する 2 辺は、どちらかの内側に他方の端点が無い限り交わらないが、念のため除く
                }
                if (ok)
                    edges.push_back({u, v});
            }
            vector<size_t> parent(p.size());
            for (size_t i = 0; i < p.size(); ++i)
                parent[i] = i;
            const auto find = [&](size_t x) {
                while (parent[x] != x)
                    x = parent[x] = parent[parent[x]];
                return x;
            };
            for (auto [u, v] : edges)
                parent[find(u)] = find(v);
            size_t components = 0;
            for (size_t i = 0; i < p.size(); ++i)
                components += find(i) == i;
            const auto r = R::planar_embedding(rps(p), edges);
            bool ok = p.size() + r.faces.size() == 1 + components + edges.size() && r.dual_edges.size() == edges.size() &&
                      r.half_edges.size() == 2 * edges.size();
            vector<int> seen(r.half_edges.size());
            for (size_t f = 0; ok && f < r.faces.size(); ++f) {
                for (auto &walk : r.faces[f].boundaries)
                    for (auto h : walk) {
                        ok = ok && h < seen.size() && !seen[h]++ && r.half_edges[h].face == f;
                        if (!ok)
                            break;
                    }
                if (f)
                    ok = ok && r.faces[f].area.sign() > 0;
            }
            for (size_t h = 0; ok && h < r.half_edges.size(); ++h) {
                const auto &e = r.half_edges[h];
                ok = seen[h] == 1 && r.half_edges[e.twin].twin == h && r.half_edges[e.twin].from == e.to && r.half_edges[e.next].from == e.to;
            }
            check(ok, "planar_embedding " + show(p));
        }
        // 多角形の三角形分割：三角形は n − 2 個（一直線の頂点を除く）、どれも反時計回り、面積の和は多角形の面積、重心は多角形の内側
        {
            auto poly = star_polygon(static_cast<int>(ri(3, 9)), 2, 6);
            if (!poly.empty()) {
                const bool reversed = ri(0, 1);
                if (reversed)
                    std::reverse(poly.begin(), poly.end());
                const auto t = R::triangulate_polygon(rps(poly));
                size_t corners = 0;
                for (size_t i = 0; i < poly.size(); ++i)
                    corners += cross3(poly[(i + poly.size() - 1) % poly.size()], poly[i], poly[(i + 1) % poly.size()]) != 0;
                bool ok = t.size() + 2 == corners;
                long long sum = 0;
                for (auto &tri : t) {
                    const long long s = cross3(poly[tri[0]], poly[tri[1]], poly[tri[2]]);
                    ok = ok && s > 0;
                    sum += s;
                    const P c3{poly[tri[0]].x + poly[tri[1]].x + poly[tri[2]].x, poly[tri[0]].y + poly[tri[1]].y + poly[tri[2]].y};
                    vector<P> scaled;
                    for (auto q : poly)
                        scaled.push_back(q * 3);
                    ok = ok && polygon_location(scaled, c3) == Location::inside;
                }
                check(ok && sum == std::abs(area2(poly)), "triangulate_polygon " + show(poly));
            }
        }
        // Delaunay：どの三角形の外接円も他の点を真に含まない。三角形は 2n − b − 2 個（b は凸包の周上の点）、面積の和は凸包の面積
        {
            const auto input = points(ri(3, 11), -4, 4);
            const auto d = R::delaunay_triangulation(rps(input));
            const auto p = unique_points(input);
            bool ok = d.vertices == rps(p) && d.original_to_vertex.size() == input.size();
            for (size_t i = 0; ok && i < input.size(); ++i)
                ok = d.vertices[d.original_to_vertex[i]] == rp(input[i]);
            const auto h = hull_vertices(p);
            if (h.size() >= 3) {
                size_t b = 0;
                for (auto q : p)
                    b += locate(h, q) == Location::boundary;
                ok = ok && d.triangles.size() == 2 * p.size() - b - 2;
                long long sum = 0;
                for (auto &t : d.triangles) {
                    const P a = p[t[0]], bb = p[t[1]], c = p[t[2]];
                    sum += cross3(a, bb, c);
                    ok = ok && cross3(a, bb, c) > 0;
                    for (auto q : p) {
                        const long long m[3][3] = {{a.x - q.x, a.y - q.y, d2(a, q)}, {bb.x - q.x, bb.y - q.y, d2(bb, q)}, {c.x - q.x, c.y - q.y, d2(c, q)}};
                        const long long det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
                                              m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
                        ok = ok && det <= 0;
                    }
                }
                vector<P> order = E::convex_hull(p);
                ok = ok && sum == area2(order);
            } else
                ok = ok && d.triangles.empty() && d.edges.size() + 1 == p.size();
            check(ok, "delaunay_triangulation " + show(input));
        }
        // ボロノイ：領域は凸で、各頂点は自分のサイトに最も近い（同点は可）、面積の和は矩形の面積。辺は 2 サイトから等距離で垂直
        {
            const auto sites = unique_points(points(ri(1, 8), -4, 4));
            const P lo{ri(-7, -4), ri(-7, -4)}, hi{ri(4, 7), ri(4, 7)};
            const auto diagram = R::voronoi_diagram(rps(sites));
            const auto cells = R::voronoi_cells(diagram, rp(lo), rp(hi));
            bool ok = cells.size() == sites.size() && diagram.delaunay.vertices == rps(sites);
            Q total;
            for (size_t i = 0; ok && i < cells.size(); ++i) {
                ok = rconvex_ccw(cells[i]);
                total += rabs(rarea2(cells[i])) / Q(2);
                for (auto &v : cells[i])
                    for (size_t j = 0; ok && j < sites.size(); ++j)
                        ok = rd2(v, rp(sites[i])) <= rd2(v, rp(sites[j])) && Q(lo.x) <= v.x && v.x <= Q(hi.x) && Q(lo.y) <= v.y && v.y <= Q(hi.y);
            }
            for (auto &e : diagram.edges) {
                const auto s = rp(sites[e.first_site]), t = rp(sites[e.second_site]);
                ok = ok && rd2(e.origin, s) == rd2(e.origin, t) && !((e.direction.x * (t.x - s.x) + e.direction.y * (t.y - s.y)).sign()) &&
                     (e.direction.x.sign() || e.direction.y.sign());
            }
            check(ok && total == Q((hi.x - lo.x) * (hi.y - lo.y)), "voronoi " + show(sites));
        }
    }
    throws<std::invalid_argument>([] { R::voronoi_cells(R::voronoi_diagram({rp(0, 0)}), rp(1, 0), rp(0, 0)); }, "voronoi reversed box");
    throws<std::invalid_argument>([] { R::planar_embedding({rp(0, 0), rp(2, 2), rp(0, 2), rp(2, 0)}, {{0, 1}, {2, 3}}); }, "planar_embedding crossing edges");
    throws<std::invalid_argument>([] { R::planar_embedding({rp(0, 0), rp(0, 0)}, {}); }, "planar_embedding duplicate vertices");
    throws<std::length_error>([] {
        vector<R::Segment> s;
        for (long long i = 0; i < 6; ++i)
            s.push_back({rp(i, 0), rp(i, 10)}), s.push_back({rp(0, i), rp(10, i)});
        R::segment_arrangement(s, 5);
    }, "segment_arrangement pair budget");
}

// ---- 多角形の重心 -----------------------------------------------------------------------------------------------------------
void centroids(int trials) {
    for (int trial = 0; trial < trials; ++trial) {
        // 階段状の多角形（幅 1 の長方形を並べたもの）：重心は長方形の重心の面積による平均
        const long long x0 = ri(-5, 5), y0 = ri(-5, 5);
        const auto k = ri(1, 6);
        vector<long long> h(static_cast<size_t>(k));
        for (auto &v : h)
            v = ri(1, 5);
        vector<P> poly{{x0, y0}, {x0 + k, y0}};
        for (long long i = k - 1; i >= 0; --i) {
            poly.push_back({x0 + i + 1, y0 + h[static_cast<size_t>(i)]});
            poly.push_back({x0 + i, y0 + h[static_cast<size_t>(i)]});
        }
        poly.erase(std::unique(poly.begin(), poly.end()), poly.end());
        Q area, mx, my;
        for (long long i = 0; i < k; ++i) {
            const Q a(h[static_cast<size_t>(i)]);
            area += a;
            mx += a * (Q(x0 + i) + Q(BigInt(1), BigInt(2)));
            my += a * (Q(y0) + Q(h[static_cast<size_t>(i)]) / Q(2));
        }
        if (ri(0, 1))
            std::reverse(poly.begin(), poly.end());
        const auto c = R::polygon_centroid(rps(poly));
        check(c && c->x == mx / area && c->y == my / area, "polygon_centroid " + show(poly));
    }
    check(!R::polygon_centroid({rp(0, 0), rp(1, 1), rp(2, 2)}), "polygon_centroid of zero area");
}

// ---- 頑健な判定 -------------------------------------------------------------------------------------------------------------
int big_sign(const BigInt &x) { return x.sign(); }
void robust(int trials) {
    const auto orient = [](P a, P b, P c) {
        return big_sign((BigInt(b.x) - BigInt(a.x)) * (BigInt(c.y) - BigInt(a.y)) - (BigInt(b.y) - BigInt(a.y)) * (BigInt(c.x) - BigInt(a.x)));
    };
    const auto incircle = [](P a, P b, P c, P d) {
        BigInt m[3][3];
        const P q[3] = {a, b, c};
        for (int i = 0; i < 3; ++i) {
            const BigInt x = BigInt(q[i].x) - BigInt(d.x), y = BigInt(q[i].y) - BigInt(d.y);
            m[i][0] = x;
            m[i][1] = y;
            m[i][2] = x * x + y * y;
        }
        return big_sign(m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
                        m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]));
    };
    const long long big = (1LL << 62) - 1;
    for (int trial = 0; trial < trials; ++trial) {
        // 整数：全範囲と、一直線・同一円の上に作った点（大きく平行移動）
        vector<P> q;
        const int kind = static_cast<int>(ri(0, 2));
        if (kind == 0)
            q = points(4, -big, big);
        else if (kind == 1) {
            const P a{ri(-1000000, 1000000), ri(-1000000, 1000000)}, v{ri(-1000, 1000), ri(-1000, 1000)};
            const P shift{ri(-(1LL << 40), 1LL << 40), ri(-(1LL << 40), 1LL << 40)};
            q = {a + shift, a + v * ri(-5, 5) + shift, a + v * ri(-5, 5) + shift, P{ri(-1000000, 1000000), ri(-1000000, 1000000)} + shift};
        } else {
            static const P on[] = {{5, 0}, {-5, 0}, {0, 5}, {0, -5}, {3, 4}, {-3, 4}, {3, -4}, {-3, -4}, {4, 3}, {-4, 3}, {4, -3}, {-4, -3}};
            const long long s = ri(1, 1LL << 20);
            const P center{ri(-(1LL << 40), 1LL << 40), ri(-(1LL << 40), 1LL << 40)};
            for (int i = 0; i < 4; ++i)
                q.push_back(on[ri(0, 11)] * s + center);
            if (ri(0, 1))
                q[3] = q[3] + P{ri(-1, 1), ri(-1, 1)};
        }
        check(G::robust::orientation(q[0], q[1], q[2]) == orient(q[0], q[1], q[2]), "robust orientation (integer)");
        check(G::robust::incircle(q[0], q[1], q[2], q[3]) == incircle(q[0], q[1], q[2], q[3]), "robust incircle (integer)");
        // 浮動小数点：2^-20 刻みの dyadic な座標（2^20 倍すると整数）で、厳密な符号と比べる
        vector<P> m(4);
        if (kind == 0)
            m = points(4, -(1LL << 28), 1LL << 28);
        else if (kind == 1) {
            const P a{ri(-(1LL << 24), 1LL << 24), ri(-(1LL << 24), 1LL << 24)}, v{ri(-(1LL << 20), 1LL << 20), ri(-(1LL << 20), 1LL << 20)};
            m = {a, a + v * ri(-3, 3), a + v * ri(-3, 3), a + v};
        } else {
            static const P on[] = {{5, 0}, {-5, 0}, {0, 5}, {0, -5}, {3, 4}, {-3, 4}, {3, -4}, {-3, -4}, {4, 3}, {-4, 3}, {4, -3}, {-4, -3}};
            const long long s = ri(1, 1LL << 22);
            const P center{ri(-(1LL << 26), 1LL << 26), ri(-(1LL << 26), 1LL << 26)};
            for (int i = 0; i < 4; ++i)
                m[static_cast<size_t>(i)] = on[ri(0, 11)] * s + center;
        }
        vector<F::Point> f;
        for (auto p : m)
            f.push_back(F::Point(std::ldexp(static_cast<long double>(p.x), -20), std::ldexp(static_cast<long double>(p.y), -20)));
        check(G::robust::orientation(f[0], f[1], f[2]) == orient(m[0], m[1], m[2]), "robust orientation (floating)");
        check(G::robust::incircle(f[0], f[1], f[2], f[3]) == incircle(m[0], m[1], m[2], m[3]), "robust incircle (floating)");
    }
    // 浮動小数点で区間演算の符号が決まらない入力：2^59 ほど離れた点と、原点から k·2^-40 だけずらした点。
    // 値は「整数部 I（大きい点）か、2^-40 の倍数（原点の近くの点）」なので long double で正確に表せ、2^40 倍した BigInt で厳密に比べる
    struct Exact {
        BigInt x, y;
        F::Point f;
    };
    const auto large = [](long long x, long long y) {
        return Exact{BigInt(x) * BigInt(1LL << 40), BigInt(y) * BigInt(1LL << 40), F::Point(static_cast<long double>(x), static_cast<long double>(y))};
    };
    const auto tiny = [](long long u, long long w) {
        return Exact{BigInt(u), BigInt(w), F::Point(std::ldexp(static_cast<long double>(u), -40), std::ldexp(static_cast<long double>(w), -40))};
    };
    const auto exact_orient = [](const Exact &a, const Exact &b, const Exact &c) { return big_sign((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)); };
    const auto exact_incircle = [](const Exact &a, const Exact &b, const Exact &c, const Exact &d) {
        BigInt m[3][3];
        const Exact *q[3] = {&a, &b, &c};
        for (int i = 0; i < 3; ++i) {
            const BigInt x = q[i]->x - d.x, y = q[i]->y - d.y;
            m[i][0] = x;
            m[i][1] = y;
            m[i][2] = x * x + y * y;
        }
        return big_sign(m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
                        m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]));
    };
    std::array<size_t, 3> fallback{}; // 符号ごと（−1・0・1）の件数：0 以外も出ることを確かめる
    for (int trial = 0; trial < trials / 4; ++trial) {
        const auto sign = [] { return ri(0, 1) ? 1LL : -1LL; };
        const P v{sign() * ri(1LL << 55, 1LL << 57), sign() * ri(1LL << 55, 1LL << 57)};
        long long k1 = ri(-3, 3), k2 = ri(-3, 3);
        if (k1 == k2)
            k2 = k1 + 1;
        const auto a = large(v.x * k1, v.y * k1), b = large(v.x * k2, v.y * k2), c = ri(0, 7) ? tiny(ri(-1000, 1000), ri(-1000, 1000)) : tiny(0, 0);
        const int want = exact_orient(a, b, c);
        ++fallback[static_cast<size_t>(want + 1)];
        check(G::robust::orientation(a.f, b.f, c.f) == want, "robust orientation (floating, nearly collinear)");
        // 原点を通る半径 5s の円（中心 (0, 5s)）の上の 3 点と、原点の近くの点
        static const P on[] = {{5, 0}, {-5, 0}, {0, 5}, {3, 4}, {-3, 4}, {3, -4}, {-3, -4}, {4, 3}, {-4, 3}, {4, -3}, {-4, -3}};
        const long long s = ri(1LL << 50, 1LL << 56);
        vector<Exact> circle;
        for (size_t i : {static_cast<size_t>(ri(0, 10)), static_cast<size_t>(ri(0, 10)), static_cast<size_t>(ri(0, 10))})
            circle.push_back(large(on[i].x * s, on[i].y * s + 5 * s));
        const auto d = tiny(ri(-1000, 1000), ri(-1000, 1000));
        const int in = exact_incircle(circle[0], circle[1], circle[2], d);
        check(G::robust::incircle(circle[0].f, circle[1].f, circle[2].f, d.f) == in, "robust incircle (floating, nearly cocircular)");
    }
    check(fallback[0] && fallback[1] && fallback[2], "nearly collinear cases of every sign");
}

// ---- 三次元 ---------------------------------------------------------------------------------------------------------------
using P3 = std::array<long long, 3>;
long long det3(P3 a, P3 b, P3 c, P3 d) {
    const long long u[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, v[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]},
                    w[3] = {d[0] - a[0], d[1] - a[1], d[2] - a[2]};
    return u[0] * (v[1] * w[2] - v[2] * w[1]) - u[1] * (v[0] * w[2] - v[2] * w[0]) + u[2] * (v[0] * w[1] - v[1] * w[0]);
}
int affine_rank(const vector<P3> &p) {
    int rank = 0;
    for (size_t i = 1; i < p.size() && rank < 1; ++i)
        rank = p[i] != p[0] ? 1 : 0;
    if (!rank)
        return p.empty() ? -1 : 0;
    for (size_t i = 0; i < p.size(); ++i)
        for (size_t j = 0; j < p.size(); ++j) {
            const long long u[3] = {p[i][0] - p[0][0], p[i][1] - p[0][1], p[i][2] - p[0][2]}, v[3] = {p[j][0] - p[0][0], p[j][1] - p[0][1], p[j][2] - p[0][2]};
            if (u[1] * v[2] - u[2] * v[1] || u[2] * v[0] - u[0] * v[2] || u[0] * v[1] - u[1] * v[0])
                rank = 2;
        }
    if (rank < 2)
        return rank;
    for (size_t i = 0; i < p.size(); ++i)
        for (size_t j = 0; j < p.size(); ++j)
            for (size_t k = 0; k < p.size(); ++k)
                if (det3(p[0], p[i], p[j], p[k]))
                    return 3;
    return 2;
}
long long ll(const Q &x) { return std::stoll(x.numerator().to_string()); }
void spatial(int trials) {
    const auto to_exact = [](const vector<P3> &p) {
        vector<S::exact::Point> out;
        for (auto q : p)
            out.push_back({Q(q[0]), Q(q[1]), Q(q[2])});
        return out;
    };
    for (int trial = 0; trial < trials; ++trial) {
        // 凸包：次元はアフィン階数。三次元なら、どの面も外向きで全点が内側か面上、各有向辺は 1 回ずつ（閉じた面）、F = 2V − 4
        vector<P3> p;
        const int shape = static_cast<int>(ri(0, 3));
        for (auto n = ri(1, 12); n-- > 0;) {
            P3 q{ri(-3, 3), ri(-3, 3), ri(-3, 3)};
            if (shape == 1)
                q[2] = 0;
            if (shape == 2)
                q = {q[0], 2 * q[0] + 1, -q[0]};
            p.push_back(q);
        }
        const auto h = S::exact::convex_hull(to_exact(p));
        const int rank = affine_rank(p);
        bool ok = h.dimension == rank;
        check(ok, "3D convex_hull dimension " + std::to_string(h.dimension) + " (affine rank " + std::to_string(rank) + ")");
        vector<P3> hp;
        for (auto &q : h.points)
            hp.push_back({ll(q.x), ll(q.y), ll(q.z)});
        if (rank == 3) {
            std::map<std::pair<size_t, size_t>, int> directed;
            std::set<size_t> used;
            for (auto &f : h.faces) {
                for (int k = 0; k < 3; ++k) {
                    ++directed[{f[static_cast<size_t>(k)], f[static_cast<size_t>((k + 1) % 3)]}];
                    used.insert(f[static_cast<size_t>(k)]);
                }
                for (auto q : p)
                    ok = ok && det3(hp[f[0]], hp[f[1]], hp[f[2]], q) <= 0;
                ok = ok && (hp[f[0]] != hp[f[1]] && hp[f[1]] != hp[f[2]] && hp[f[0]] != hp[f[2]]);
            }
            for (auto &[e, count] : directed)
                ok = ok && count == 1 && directed.count({e.second, e.first}) && directed[{e.second, e.first}] == 1;
            check(ok, "3D convex_hull faces are outward and closed");
            ok = ok && h.faces.size() + 4 == 2 * used.size();
            check(ok, "3D convex_hull Euler");
            // 体積：面の三角形と内側の点で作る四面体の和
            long long six = 0;
            for (auto &f : h.faces)
                six += -det3(hp[f[0]], hp[f[1]], hp[f[2]], hp[0]);
            ok = ok && h.volume() == Q(BigInt(six), BigInt(6));
            check(ok, "3D convex_hull volume");
        } else if (rank == 2) {
            // 平面：boundary は射影した凸包の頂点（反時計回り）、faces はその扇形分割
            P3 normal{0, 0, 0};
            for (size_t i = 0; i < p.size(); ++i)
                for (size_t j = 0; j < p.size(); ++j) {
                    const long long u[3] = {p[i][0] - p[0][0], p[i][1] - p[0][1], p[i][2] - p[0][2]}, v[3] = {p[j][0] - p[0][0], p[j][1] - p[0][1], p[j][2] - p[0][2]};
                    const P3 n{u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
                    if (n != P3{0, 0, 0})
                        normal = n;
                }
            const int drop = normal[0] ? 0 : normal[1] ? 1 : 2;
            const auto flat = [&](P3 q) { return drop == 0 ? P{q[1], q[2]} : drop == 1 ? P{q[2], q[0]} : P{q[0], q[1]}; };
            vector<P> projected, boundary;
            for (auto q : p)
                projected.push_back(flat(q));
            for (auto i : h.boundary)
                boundary.push_back(flat(hp[i]));
            ok = ok && as_set(boundary) == as_set(hull_vertices(projected)) && boundary.size() == h.boundary.size() &&
                 (strictly_convex_ccw(boundary) || [&] { auto r = boundary; std::reverse(r.begin(), r.end()); return strictly_convex_ccw(r); }()) &&
                 h.faces.size() + 2 == h.boundary.size() && h.volume() == Q(0);
            for (size_t i = 0; ok && i < h.faces.size(); ++i)
                ok = h.faces[i] == std::array<size_t, 3>{h.boundary[0], h.boundary[i + 1], h.boundary[i + 2]};
            check(ok, "3D convex_hull of a plane");
        } else {
            ok = ok && h.faces.empty() && h.volume() == Q(0) && h.boundary.size() == static_cast<size_t>(rank + 1);
            check(ok, "3D convex_hull of a point or a line");
        }
        // 浮動小数点の入力でも、実際の値で厳密に同じ凸包
        vector<S::Point> fp;
        for (auto q : p)
            fp.push_back(S::Point{static_cast<long double>(q[0]), static_cast<long double>(q[1]), static_cast<long double>(q[2])});
        const auto fh = S::convex_hull(fp);
        ok = ok && fh.dimension == h.dimension && fh.faces == h.faces && fh.boundary == h.boundary;
        if (!ok) {
            string text;
            for (auto q : p)
                text += "(" + std::to_string(q[0]) + "," + std::to_string(q[1]) + "," + std::to_string(q[2]) + ")";
            text += " dim " + std::to_string(fh.dimension) + "/" + std::to_string(h.dimension) + " faces " + std::to_string(fh.faces.size()) + "/" +
                    std::to_string(h.faces.size()) + " boundary " + std::to_string(fh.boundary.size()) + "/" + std::to_string(h.boundary.size());
            check(false, "3D convex_hull of floating points " + text);
        }
        // 直方体と四面体の体積
        {
            const long long w = ri(1, 4), hh = ri(1, 4), d = ri(1, 4);
            const P3 o{ri(-3, 3), ri(-3, 3), ri(-3, 3)};
            vector<P3> box;
            for (long long x : {0LL, w})
                for (long long y : {0LL, hh})
                    for (long long z : {0LL, d})
                        box.push_back({o[0] + x, o[1] + y, o[2] + z});
            for (int k = 0; k < 3; ++k)
                box.push_back({o[0] + ri(0, w), o[1] + ri(0, hh), o[2] + ri(0, d)});
            const auto bh = S::exact::convex_hull(to_exact(box));
            check(bh.dimension == 3 && bh.volume() == Q(w * hh * d), "3D box volume");
            const vector<P3> t{{0, 0, 0}, {ri(1, 5), ri(-2, 2), 0}, {ri(-2, 2), ri(1, 5), 0}, {ri(-2, 2), ri(-2, 2), ri(1, 5)}};
            const long long six = std::abs(det3(t[0], t[1], t[2], t[3]));
            if (six)
                check(S::exact::convex_hull(to_exact(t)).volume() == Q(BigInt(six), BigInt(6)), "3D tetrahedron volume");
        }
        // 浮動小数点の基本操作：性質で確かめる
        {
            const auto rnd = [] { return static_cast<long double>(ri(-1000, 1000)) / 100; };
            const auto pt = [&] { return S::Point{rnd(), rnd(), rnd()}; };
            const auto len = [](S::Point v) { return std::sqrt(S::dot(v, v)); };
            const auto zero = [](S::Point v) { return std::fabs(v.x) < 1e-9L && std::fabs(v.y) < 1e-9L && std::fabs(v.z) < 1e-9L; };
            S::Point dir = pt();
            if (dir == S::Point{})
                dir = {1, 0, 0};
            const S::Line line(pt(), dir);
            const S::Point a = pt();
            const auto pr = S::projection(line, a);
            ok = zero(S::cross(pr - line.origin, line.direction)) && std::fabs(S::dot(a - pr, line.direction)) < 1e-9L;
            S::Point normal = pt();
            if (normal == S::Point{})
                normal = {0, 0, 1};
            const S::Plane plane(normal, rnd());
            const auto pp = S::projection(plane, a);
            ok = ok && std::fabs(S::dot(plane.normal, pp) - plane.offset) < 1e-9L && zero(S::cross(a - pp, plane.normal));
            // 線分と点：凸な関数を三分探索
            const S::Segment seg{pt(), pt()};
            long double lo = 0, hi = 1;
            const auto at = [&](long double t) { return len(seg.a + (seg.b - seg.a) * t - a); };
            for (int it = 0; it < 200; ++it) {
                const long double m1 = lo + (hi - lo) / 3, m2 = hi - (hi - lo) / 3;
                (at(m1) < at(m2) ? hi : lo) = at(m1) < at(m2) ? m2 : m1;
            }
            ok = ok && near(S::distance(seg, a), at((lo + hi) / 2), 1e-7L);
            // 2 直線：正規方程式で最も近い 2 点
            S::Point dir2 = pt();
            if (dir2 == S::Point{})
                dir2 = {0, 1, 0};
            const S::Line other(pt(), dir2);
            const long double aa = S::dot(line.direction, line.direction), bb = S::dot(line.direction, other.direction),
                              cc = S::dot(other.direction, other.direction), dd = S::dot(line.direction, line.origin - other.origin),
                              ee = S::dot(other.direction, line.origin - other.origin), den = aa * cc - bb * bb;
            if (den > 1e-6L) {
                const long double s = (bb * ee - cc * dd) / den, t = (aa * ee - bb * dd) / den;
                ok = ok && near(S::distance(line, other), len(line.origin + line.direction * s - (other.origin + other.direction * t)), 1e-7L);
            }
            // 直線と平面・2 平面・直線と球・平面と球・2 球
            const auto lp = S::intersection(line, plane);
            if (lp.relation == G::LineRelation::unique)
                ok = ok && lp.point && std::fabs(S::dot(plane.normal, *lp.point) - plane.offset) < 1e-7L && zero(S::cross(*lp.point - line.origin, line.direction) * 1e-3L);
            const S::Plane plane2(pt() == S::Point{} ? S::Point{1, 0, 0} : pt(), rnd());
            const auto pl = S::intersection(plane, plane2);
            if (pl.relation == G::LineRelation::unique)
                ok = ok && pl.line && std::fabs(S::dot(plane.normal, pl.line->origin) - plane.offset) < 1e-7L &&
                     std::fabs(S::dot(plane2.normal, pl.line->origin) - plane2.offset) < 1e-7L && std::fabs(S::dot(pl.line->direction, plane.normal)) < 1e-7L &&
                     std::fabs(S::dot(pl.line->direction, plane2.normal)) < 1e-7L;
            const S::Sphere sphere(pt(), std::fabs(rnd()) + 1);
            for (auto &x : S::intersection(line, sphere))
                ok = ok && near(len(x - sphere.center), sphere.radius, 1e-7L) && zero(S::cross(x - line.origin, line.direction) * 1e-3L);
            if (const auto c = S::intersection(plane, sphere))
                ok = ok && std::fabs(S::dot(plane.normal, c->center) - plane.offset) < 1e-7L &&
                     near(c->radius * c->radius + S::dot(c->center - sphere.center, c->center - sphere.center), sphere.radius * sphere.radius, 1e-7L);
            const S::Sphere sphere2(pt(), std::fabs(rnd()) + 1);
            const auto ss = S::intersection(sphere, sphere2);
            if (ss.circle && ss.circle->radius > 0) {
                const auto n = ss.circle->normal;
                S::Point u = S::cross(n, S::Point{1, 0, 0});
                if (len(u) < 1e-3L)
                    u = S::cross(n, S::Point{0, 1, 0});
                const auto x = ss.circle->center + u * (ss.circle->radius / len(u));
                ok = ok && near(len(x - sphere.center), sphere.radius, 1e-7L) && near(len(x - sphere2.center), sphere2.radius, 1e-7L);
            }
            check(ok, "3D floating primitives");
        }
    }
}

// ---- 円（浮動小数点） ---------------------------------------------------------------------------------------------------------
using LD = long double;
vector<std::pair<LD, LD>> gauss_legendre(int n) {
    vector<std::pair<LD, LD>> out;
    const LD pi = std::acos(-1.0L);
    for (int i = 1; i <= n; ++i) {
        LD x = std::cos(pi * (i - 0.25L) / (n + 0.5L)), dp = 0;
        for (int it = 0; it < 100; ++it) {
            LD p0 = 1, p1 = x;
            for (int k = 2; k <= n; ++k) {
                const LD p2 = ((2 * k - 1) * x * p1 - (k - 1) * p0) / k;
                p0 = p1;
                p1 = p2;
            }
            dp = n * (x * p1 - p0) / (x * x - 1);
            const LD dx = p1 / dp;
            x -= dx;
            if (std::fabs(dx) < 1e-19L)
                break;
        }
        out.push_back({x, 2 / ((1 - x * x) * dp * dp)});
    }
    return out;
}
// [l, r] の積分。両端に平方根の特異点があってよい（x = m + h sin t と置き、t の区間を 8 つに分けて Gauss–Legendre）。breaks で区切る
template <class Fn> LD integrate(Fn f, vector<LD> breaks) {
    static const auto nodes = gauss_legendre(32);
    std::sort(breaks.begin(), breaks.end());
    const LD half_pi = std::acos(-1.0L) / 2;
    LD sum = 0;
    for (size_t k = 0; k + 1 < breaks.size(); ++k) {
        const LD l = breaks[k], r = breaks[k + 1];
        if (r - l < 1e-15L)
            continue;
        const LD m = (l + r) / 2, h = (r - l) / 2;
        constexpr int panels = 8; // t を 8 つに分けると、端の近くの急な変化でも 1e-15 程度まで収束する
        for (int k2 = 0; k2 < panels; ++k2) {
            const LD t0 = -half_pi + 2 * half_pi * k2 / panels, th = half_pi / panels;
            for (auto [u, w] : nodes) {
                const LD t = t0 + th * (u + 1);
                sum += w * th * f(m + h * std::sin(t)) * h * std::cos(t);
            }
        }
    }
    return sum;
}
LD union_length(const vector<std::pair<LD, LD>> &intervals) {
    auto v = intervals;
    std::sort(v.begin(), v.end());
    LD length = 0, end = -1e300L;
    for (auto [l, r] : v)
        if (r > end) {
            length += r - std::max(l, end);
            end = r;
        }
    return length;
}
struct Disc {
    LD x, y, r;
};
vector<LD> circle_breaks(const vector<Disc> &c) {
    vector<LD> b;
    for (auto &d : c) {
        b.push_back(d.x - d.r);
        b.push_back(d.x + d.r);
    }
    for (size_t i = 0; i < c.size(); ++i)
        for (size_t j = i + 1; j < c.size(); ++j) {
            const LD dx = c[j].x - c[i].x, dy = c[j].y - c[i].y, d = std::hypot(dx, dy);
            if (d == 0 || d > c[i].r + c[j].r || d < std::fabs(c[i].r - c[j].r))
                continue;
            const LD a = (c[i].r * c[i].r - c[j].r * c[j].r + d * d) / (2 * d), h = std::sqrt(std::max(0.0L, c[i].r * c[i].r - a * a));
            b.push_back(c[i].x + a * dx / d - h * dy / d);
            b.push_back(c[i].x + a * dx / d + h * dy / d);
        }
    return b;
}
LD union_of_discs(const vector<Disc> &c) {
    if (c.empty())
        return 0;
    return integrate(
        [&](LD x) {
            vector<std::pair<LD, LD>> v;
            for (auto &d : c)
                if (std::fabs(x - d.x) < d.r) {
                    const LD s = std::sqrt(d.r * d.r - (x - d.x) * (x - d.x));
                    v.push_back({d.y - s, d.y + s});
                }
            return union_length(v);
        },
        circle_breaks(c));
}
LD disc_and_polygon(const Disc &d, const vector<P> &poly) {
    vector<LD> b{d.x - d.r, d.x + d.r};
    for (size_t i = 0; i < poly.size(); ++i) {
        const P a = poly[i], c = poly[(i + 1) % poly.size()];
        b.push_back(static_cast<LD>(a.x));
        const LD ux = static_cast<LD>(c.x - a.x), uy = static_cast<LD>(c.y - a.y), fx = static_cast<LD>(a.x) - d.x, fy = static_cast<LD>(a.y) - d.y;
        const LD A = ux * ux + uy * uy, B = 2 * (fx * ux + fy * uy), C = fx * fx + fy * fy - d.r * d.r, D = B * B - 4 * A * C;
        if (A > 0 && D >= 0)
            for (LD s : {-1.0L, 1.0L}) {
                const LD t = (-B + s * std::sqrt(D)) / (2 * A);
                if (t >= 0 && t <= 1)
                    b.push_back(static_cast<LD>(a.x) + t * ux);
            }
    }
    const LD lo = d.x - d.r, hi = d.x + d.r;
    for (auto &x : b)
        x = std::clamp(x, lo, hi);
    return integrate(
        [&](LD x) {
            if (std::fabs(x - d.x) >= d.r)
                return 0.0L;
            const LD s = std::sqrt(d.r * d.r - (x - d.x) * (x - d.x));
            vector<LD> ys;
            for (size_t i = 0; i < poly.size(); ++i) {
                const P a = poly[i], c = poly[(i + 1) % poly.size()];
                if ((static_cast<LD>(a.x) < x) != (static_cast<LD>(c.x) < x))
                    ys.push_back(static_cast<LD>(a.y) + static_cast<LD>(c.y - a.y) * (x - static_cast<LD>(a.x)) / static_cast<LD>(c.x - a.x));
            }
            std::sort(ys.begin(), ys.end());
            LD length = 0;
            for (size_t i = 0; i + 1 < ys.size(); i += 2)
                length += std::max(0.0L, std::min(d.y + s, ys[i + 1]) - std::max(d.y - s, ys[i]));
            return length;
        },
        b);
}
F::Point fpt(LD x, LD y) { return F::Point(x, y); }
void circles(int trials) {
    for (int trial = 0; trial < trials; ++trial) {
        // 最小包含円：2 点を直径とする円と 3 点を通る円のうち、全点を含む最小の円。seed を変えても同じ
        {
            const auto p = points(ri(1, 9), -6, 6);
            vector<F::Point> fp;
            for (auto q : p)
                fp.push_back(fpt(static_cast<LD>(q.x), static_cast<LD>(q.y)));
            LD best = 1e300L;
            const auto consider = [&](LD x, LD y, LD r) {
                for (auto q : p)
                    if (std::hypot(static_cast<LD>(q.x) - x, static_cast<LD>(q.y) - y) > r + 1e-9L)
                        return;
                best = std::min(best, r);
            };
            for (auto a : p)
                for (auto b : p)
                    consider((a.x + b.x) / 2.0L, (a.y + b.y) / 2.0L, std::sqrt(static_cast<LD>(d2(a, b))) / 2);
            for (auto a : p)
                for (auto b : p)
                    for (auto c : p) {
                        const LD dd = 2.0L * cross3(a, b, c);
                        if (!dd)
                            continue;
                        const LD ux = b.x - a.x, uy = b.y - a.y, vx = c.x - a.x, vy = c.y - a.y, uu = ux * ux + uy * uy, vv = vx * vx + vy * vy;
                        const LD x = a.x + (vy * uu - uy * vv) / dd, y = a.y + (ux * vv - vx * uu) / dd;
                        consider(x, y, std::hypot(x - a.x, y - a.y));
                    }
            const auto c1 = F::minimum_enclosing_circle(fp), c2 = F::minimum_enclosing_circle(fp, rng());
            bool ok = c1 && c2 && near(c1->radius, best) && near(c2->radius, best);
            for (auto q : fp)
                ok = ok && std::hypot(q.x - c1->center.x, q.y - c1->center.y) <= c1->radius + 1e-9L;
            check(ok, "minimum_enclosing_circle " + show(p));
        }
        // 2 円の交点：個数を整数で厳密に分類。点は両方の円周上
        {
            const P ca{ri(-4, 4), ri(-4, 4)}, cb{ri(-4, 4), ri(-4, 4)};
            const long long ra = ri(0, 5), rb = ri(0, 5), dd = d2(ca, cb);
            const F::Circle a(fpt(static_cast<LD>(ca.x), static_cast<LD>(ca.y)), static_cast<LD>(ra)), b(fpt(static_cast<LD>(cb.x), static_cast<LD>(cb.y)), static_cast<LD>(rb));
            const auto r = F::circle_circle_intersection(a, b);
            size_t want = 0;
            bool coincident = false;
            if (!dd) {
                coincident = ra == rb && ra;
                want = ra == rb && !ra ? 1 : 0;
            } else if (dd > (ra + rb) * (ra + rb) || dd < (ra - rb) * (ra - rb))
                want = 0;
            else if (dd == (ra + rb) * (ra + rb) || dd == (ra - rb) * (ra - rb))
                want = 1;
            else
                want = 2;
            bool ok = r.coincident == coincident && r.points.size() == want;
            for (auto q : r.points)
                ok = ok && near(std::hypot(q.x - a.center.x, q.y - a.center.y), a.radius, 1e-8L) && near(std::hypot(q.x - b.center.x, q.y - b.center.y), b.radius, 1e-8L);
            check(ok, "circle_circle_intersection");
            // 円と直線：中心から直線への距離² = cross² / |b − a|² を整数で比べる
            P la{ri(-5, 5), ri(-5, 5)}, lb{ri(-5, 5), ri(-5, 5)};
            if (la == lb)
                lb.x += 1;
            const long long cr = cross3(la, lb, ca), len2 = d2(la, lb);
            const size_t lines_want = cr * cr > ra * ra * len2 ? 0 : cr * cr == ra * ra * len2 ? 1 : 2;
            const auto l = F::circle_line_intersection(a, F::Line(fpt(static_cast<LD>(la.x), static_cast<LD>(la.y)), fpt(static_cast<LD>(lb.x), static_cast<LD>(lb.y))));
            ok = l.points.size() == lines_want;
            for (auto q : l.points)
                ok = ok && near(std::hypot(q.x - a.center.x, q.y - a.center.y), a.radius, 1e-8L) &&
                     std::fabs((lb.x - la.x) * (q.y - la.y) - (lb.y - la.y) * (q.x - la.x)) < 1e-8L;
            check(ok, "circle_line_intersection");
            // 共通接線（半径 1 以上）：個数を分類し、各直線が両方の円に接し、接点が直線と円の上にあること
            if (ra >= 1 && rb >= 1) {
                const auto t = F::common_tangents(a, b);
                bool infinite = false;
                size_t count = 0;
                if (!dd)
                    infinite = ra == rb;
                else if (dd > (ra + rb) * (ra + rb))
                    count = 4;
                else if (dd == (ra + rb) * (ra + rb))
                    count = 3;
                else if (dd > (ra - rb) * (ra - rb))
                    count = 2;
                else if (dd == (ra - rb) * (ra - rb))
                    count = 1;
                ok = t.infinite == infinite && t.lines.size() == count;
                for (auto &line : t.lines)
                    ok = ok && near(std::hypot(line.normal.x, line.normal.y), 1, 1e-12L) &&
                         near(std::fabs(line.normal.x * a.center.x + line.normal.y * a.center.y - line.offset), a.radius, 1e-8L) &&
                         near(std::fabs(line.normal.x * b.center.x + line.normal.y * b.center.y - line.offset), b.radius, 1e-8L) &&
                         std::fabs(line.normal.x * line.first.x + line.normal.y * line.first.y - line.offset) < 1e-8L &&
                         std::fabs(line.normal.x * line.second.x + line.normal.y * line.second.y - line.offset) < 1e-8L &&
                         near(std::hypot(line.first.x - a.center.x, line.first.y - a.center.y), a.radius, 1e-8L) &&
                         near(std::hypot(line.second.x - b.center.x, line.second.y - b.center.y), b.radius, 1e-8L);
                check(ok, "common_tangents");
                // 点からの接線：外 2 本・周上 1 本・内 0 本
                const auto fp = F::tangents_from_point(a, fpt(static_cast<LD>(cb.x), static_cast<LD>(cb.y)));
                ok = !fp.infinite && fp.lines.size() == (dd > ra * ra ? 2u : dd == ra * ra ? 1u : 0u);
                for (auto &line : fp.lines)
                    ok = ok && near(std::fabs(line.normal.x * a.center.x + line.normal.y * a.center.y - line.offset), a.radius, 1e-8L) &&
                         std::fabs(line.normal.x * cb.x + line.normal.y * cb.y - line.offset) < 1e-8L;
                check(ok, "tangents_from_point");
            }
            // 共通部分・和集合の面積：縦線の上の長さを積分
            const vector<Disc> two{{static_cast<LD>(ca.x), static_cast<LD>(ca.y), static_cast<LD>(ra)}, {static_cast<LD>(cb.x), static_cast<LD>(cb.y), static_cast<LD>(rb)}};
            const LD pi = std::acos(-1.0L);
            check(near(F::circle_intersection_area(a, b), pi * ra * ra + pi * rb * rb - union_of_discs(two), 1e-9L), "circle_intersection_area");
        }
        {
            vector<Disc> discs;
            vector<F::Circle> fc;
            for (auto k = ri(0, 5); k-- > 0;) {
                const Disc d{static_cast<LD>(ri(-4, 4)), static_cast<LD>(ri(-4, 4)), static_cast<LD>(ri(0, 4))};
                discs.push_back(d);
                fc.push_back(F::Circle(fpt(d.x, d.y), d.r));
            }
            check(near(F::circle_union_area(fc), union_of_discs(discs), 1e-9L), "circle_union_area");
        }
        // 円と多角形（星形の単純多角形、向きは両方）
        {
            auto poly = star_polygon(static_cast<int>(ri(3, 8)), 2, 6);
            if (!poly.empty()) {
                const Disc d{static_cast<LD>(ri(-3, 3)) + ri(0, 9) / 10.0L, static_cast<LD>(ri(-3, 3)), static_cast<LD>(ri(1, 6))};
                const LD want = disc_and_polygon(d, poly);
                if (ri(0, 1))
                    std::reverse(poly.begin(), poly.end());
                vector<F::Point> fp;
                for (auto q : poly)
                    fp.push_back(fpt(static_cast<LD>(q.x), static_cast<LD>(q.y)));
                const LD got = F::circle_polygon_intersection_area(F::Circle(fpt(d.x, d.y), d.r), fp);
                check(near(got, want, 1e-9L), "circle_polygon_intersection_area " + show(poly) + " circle " + std::to_string(static_cast<double>(d.x)) + " " +
                                                  std::to_string(static_cast<double>(d.y)) + " " + std::to_string(static_cast<double>(d.r)) + ": " +
                                                  std::to_string(static_cast<double>(got)) + " != " + std::to_string(static_cast<double>(want)) + " diff " + std::to_string(static_cast<double>(got - want)));
            }
        }
        // 三角形の中心：外心は等距離、内心は 3 辺から内接円の半径 2S / 周長、重心は平均、垂心は (H − A)·(B − C) = 0。一直線は nullopt
        {
            const auto t = points(3, -6, 6);
            const auto r = F::triangle_centers(fpt(static_cast<LD>(t[0].x), static_cast<LD>(t[0].y)), fpt(static_cast<LD>(t[1].x), static_cast<LD>(t[1].y)),
                                               fpt(static_cast<LD>(t[2].x), static_cast<LD>(t[2].y)));
            if (!cross3(t[0], t[1], t[2])) {
                check(!r, "triangle_centers of a line");
                continue;
            }
            bool ok = static_cast<bool>(r);
            const LD s = std::fabs(static_cast<LD>(cross3(t[0], t[1], t[2]))) / 2,
                     perimeter = std::sqrt(static_cast<LD>(d2(t[0], t[1]))) + std::sqrt(static_cast<LD>(d2(t[1], t[2]))) + std::sqrt(static_cast<LD>(d2(t[2], t[0])));
            for (int i = 0; ok && i < 3; ++i) {
                const P a = t[static_cast<size_t>(i)], b = t[static_cast<size_t>((i + 1) % 3)], c = t[static_cast<size_t>((i + 2) % 3)];
                const auto &cc = r->circumcircle, &in = r->incircle;
                const LD line = std::fabs((b.x - a.x) * (in.center.y - a.y) - (b.y - a.y) * (in.center.x - a.x)) / std::sqrt(static_cast<LD>(d2(a, b)));
                ok = near(std::hypot(cc.center.x - a.x, cc.center.y - a.y), cc.radius, 1e-9L) && near(line, in.radius, 1e-9L) &&
                     std::fabs((r->orthocenter.x - a.x) * (b.x - c.x) + (r->orthocenter.y - a.y) * (b.y - c.y)) < 1e-8L;
            }
            ok = ok && near(r->incircle.radius, 2 * s / perimeter, 1e-9L) && near(r->centroid.x, (t[0].x + t[1].x + t[2].x) / 3.0L, 1e-12L) &&
                 near(r->centroid.y, (t[0].y + t[1].y + t[2].y) / 3.0L, 1e-12L);
            check(ok, "triangle_centers " + show(t));
        }
    }
    // 辺が円にちょうど接する（高さ² = 0）：接する辺は円の外側。内接円は π、外から接する円は 0
    const vector<F::Point> square{fpt(0, 0), fpt(2, 0), fpt(2, 2), fpt(0, 2)};
    check(near(F::circle_polygon_intersection_area(F::Circle(fpt(1, 1), 1), square), std::acos(-1.0L)), "inscribed circle");
    check(near(F::circle_polygon_intersection_area(F::Circle(fpt(1, 3), 1), square), 0), "circle touching a square from outside");
    check(near(F::circle_polygon_intersection_area(F::Circle(fpt(-2.5L, 3), 1), {fpt(2, 1), fpt(2, 5), fpt(0, 2), fpt(-5, 2), fpt(-3, 0), fpt(-2, -4), fpt(1, -4), fpt(2, -1)}), 0),
          "circle touching a concave polygon from outside");
    throws<std::invalid_argument>([] { F::Circle(fpt(0, 0), -1); }, "negative radius");
    check(!F::minimum_enclosing_circle({}), "minimum_enclosing_circle of nothing");
}
} // namespace

int main() {
    hulls(1500);
    intersections(500);
    lattices(1000);
    subdivisions(800);
    centroids(500);
    robust(20000);
    spatial(600);
    circles(1500);
    std::cout << "computational geometry random test: " << checks << " checks passed\n";
}
