// Independent check of the manifold metrics (Sec. VI-B, Table II of the paper).
//
// The ground truth is an exhaustive search with distance formulas written for
// this file; they do not call the library. Angles use std::remainder(), unit
// vectors the cross product, quaternions the vector part of conj(p)*q.
//
// Usage: verify_exact <max_N> <repetitions>
// CSV on stdout: test,space,N,metric,value

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <nanoflann.hpp>
#include <random>
#include <string>
#include <vector>

namespace nf = nanoflann;

template <size_t D>
struct Cloud
{
    std::vector<std::array<double, D>> p;
    size_t                             kdtree_get_point_count() const { return p.size(); }
    double                             kdtree_get_pt(size_t i, size_t k) const { return p[i][k]; }
    template <class B>
    bool kdtree_get_bbox(B&) const
    {
        return false;
    }
};

template <class Space>
using Exact = nf::Manifold_Adaptor<Space, double, Cloud<Space::ambient>>;

// Same metric with the paper's block-level quaternion bound switched off, so
// that only the per-coordinate bound of Eq. (2) prunes.
template <class Space>
struct LooseBound : Exact<Space>
{
    using Exact<Space>::Exact;
    static constexpr bool hasQuaternionBlock = false;
};

// Without this trait the library would search LooseBound as a Euclidean metric.
template <class Space>
struct nanoflann::is_manifold_metric<LooseBound<Space>> : std::true_type
{
};

namespace
{
constexpr double kPi      = 3.14159265358979323846;
constexpr size_t kQueries = 2000;
constexpr size_t kLeaf    = 10;

using Rng = std::mt19937_64;

double now_us()
{
    return std::chrono::duration<double, std::micro>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

double median(std::vector<double> v)
{
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
}

void emit(
    const char* test, const std::string& space, size_t n, const std::string& metric, double value)
{
    std::printf("%s,%s,%zu,%s,%.9g\n", test, space.c_str(), n, metric.c_str(), value);
    std::fflush(stdout);
}

// ---- own squared distances -------------------------------------------------
double own_linear(const double* a, const double* b, int n)
{
    double s = 0;
    for (int i = 0; i < n; ++i) s += (a[i] - b[i]) * (a[i] - b[i]);
    return s;
}

double own_angle(double a, double b)
{
    const double d = std::remainder(a - b, 2 * kPi);
    return d * d;
}

// Chord^2 = 2 (1 - cos t); for t < 90 deg evaluated as 2 sin^2 t / (1 + cos t).
double own_direction(const double* a, const double* b)
{
    const double cx = a[1] * b[2] - a[2] * b[1];
    const double cy = a[2] * b[0] - a[0] * b[2];
    const double cz = a[0] * b[1] - a[1] * b[0];
    const double c  = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    if (c < 0) return 2 - 2 * c;
    return 2 * (cx * cx + cy * cy + cz * cz) / (1 + c);
}

// Quaternions (x,y,z,w). r = conj(a)*b; |vector part| = sin(t/2) of the
// relative rotation t. Chordal^2 = 4 sin^2(t/4) = 2 sin^2(t/2) / (1 + |cos(t/2)|).
double own_rotation(const double* a, const double* b)
{
    const double x = a[3] * b[0] - a[0] * b[3] - (a[1] * b[2] - a[2] * b[1]);
    const double y = a[3] * b[1] - a[1] * b[3] - (a[2] * b[0] - a[0] * b[2]);
    const double z = a[3] * b[2] - a[2] * b[3] - (a[0] * b[1] - a[1] * b[0]);
    const double c = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    return 2 * (x * x + y * y + z * z) / (1 + std::fabs(c));
}

// ---- random samples --------------------------------------------------------
void unit_vector(Rng& g, double* out, int n)
{
    std::normal_distribution<double> gauss(0, 1);
    double                           s = 0;
    for (int i = 0; i < n; ++i)
    {
        out[i] = gauss(g);
        s += out[i] * out[i];
    }
    s = std::sqrt(s);
    for (int i = 0; i < n; ++i) out[i] /= s;
}

void uniform(Rng& g, double* out, int n, double lim)
{
    std::uniform_real_distribution<double> u(-lim, lim);
    for (int i = 0; i < n; ++i) out[i] = u(g);
}

// ---- trees -----------------------------------------------------------------
template <class Space>
using Naive = nf::L2_Simple_Adaptor<double, Cloud<Space::ambient>>;

template <class Metric, size_t D>
using Tree = nf::KDTreeSingleIndexAdaptor<Metric, Cloud<D>, D, size_t>;

template <size_t D>
using Points = std::vector<std::array<double, D>>;

template <class T, size_t D>
std::vector<size_t> search(const T& tree, const Points<D>& q, double* us = nullptr)
{
    std::vector<size_t> out(q.size());
    const double        t0 = now_us();
    for (size_t i = 0; i < q.size(); ++i)
    {
        double d;
        tree.knnSearch(q[i].data(), 1, &out[i], &d);
    }
    if (us != nullptr) *us = (now_us() - t0) / double(q.size());
    return out;
}

template <size_t D, class F>
std::vector<double> own_minimum(const Cloud<D>& c, const Points<D>& q, F dist)
{
    std::vector<double> best(q.size(), 1e300);
    for (size_t i = 0; i < q.size(); ++i)
        for (const auto& p : c.p) best[i] = std::min(best[i], dist(q[i].data(), p.data()));
    return best;
}

template <size_t D, class F>
double recall(
    const Cloud<D>& c, const Points<D>& q, const std::vector<size_t>& idx,
    const std::vector<double>& best, F dist)
{
    size_t ok = 0;
    for (size_t i = 0; i < q.size(); ++i)
        ok += dist(q[i].data(), c.p[idx[i]].data()) <= best[i] * (1 + 1e-9) + 1e-15;
    return double(ok) / double(q.size());
}

template <class Space, class Gen, class F>
void table2(const std::string& name, size_t maxN, int reps, Gen gen, F dist)
{
    constexpr size_t D = Space::ambient;
    for (size_t n = 1000; n <= maxN; n *= 10)
    {
        Rng      g(1000 + n);
        Cloud<D> c;
        c.p.resize(n);
        for (auto& p : c.p) gen(g, p.data());
        Points<D> q(kQueries);
        for (auto& p : q) gen(g, p.data());

        Tree<Exact<Space>, D> tree(D, c, nf::KDTreeSingleIndexAdaptorParams(kLeaf));
        Tree<Naive<Space>, D> naive(D, c, nf::KDTreeSingleIndexAdaptorParams(kLeaf));
        const auto            best = own_minimum(c, q, dist);
        search(tree, q);  // warm-up
        std::vector<double> tk;
        std::vector<size_t> idx;
        for (int r = 0; r < reps; ++r)
        {
            double us = 0;
            idx       = search(tree, q, &us);
            tk.push_back(us);
        }
        emit("table2", name, n, "recall_ours", recall(c, q, idx, best, dist));
        emit("table2", name, n, "recall_naive", recall(c, q, search(naive, q), best, dist));

        // The same with queries that were not searched before, so that the tree
        // nodes they visit are not yet in the CPU cache.
        std::vector<double> tf;
        for (int r = 0; r < reps; ++r)
        {
            Points<D> fresh(kQueries);
            for (auto& p : fresh) gen(g, p.data());
            double us = 0;
            search(tree, fresh, &us);
            tf.push_back(us);
        }

        // Exhaustive scan with the library's own metric, for the speed-up.
        const Exact<Space>  metric(c);
        const size_t        nb = n >= 100000 ? 100 : kQueries;
        std::vector<double> tb;
        double              sink = 0;
        for (int r = 0; r < reps; ++r)
        {
            const double t0 = now_us();
            for (size_t i = 0; i < nb; ++i)
            {
                double m = 1e300;
                for (size_t j = 0; j < n; ++j)
                    m = std::min(m, metric.evalMetric(q[i].data(), j, D));
                sink += m;
            }
            tb.push_back((now_us() - t0) / double(nb));
        }
        if (sink < 0) std::puts("unreachable");
        emit("table2", name, n, "t_kd_us", median(tk));
        emit("table2", name, n, "t_kd_min_us", *std::min_element(tk.begin(), tk.end()));
        emit("table2", name, n, "t_kd_max_us", *std::max_element(tk.begin(), tk.end()));
        emit("table2", name, n, "t_bf_us", median(tb));
        emit("table2", name, n, "speedup", median(tb) / median(tk));
        emit("table2", name, n, "t_kd_fresh_us", median(tf));
        emit("table2", name, n, "speedup_fresh", median(tb) / median(tf));

        if (n == 10000)
        {
            size_t ok = 0;
            for (const auto& qi : q)
            {
                std::array<size_t, 8> ti;
                std::array<double, 8> td;
                tree.knnSearch(qi.data(), 8, ti.data(), td.data());
                std::vector<std::pair<double, size_t>> all(n);
                for (size_t j = 0; j < n; ++j) all[j] = {dist(qi.data(), c.p[j].data()), j};
                std::partial_sort(all.begin(), all.begin() + 8, all.end());
                bool same = true;
                for (size_t k = 0; k < 8; ++k)
                    same = same && ti[k] == all[k].second &&
                           std::fabs(td[k] - all[k].first) <= 1e-9 * (1 + all[k].first);
                ok += same;
            }
            emit("table2", name, n, "recall8_ours", double(ok) / double(q.size()));
        }
    }
}

// SO(2) queries within +-10 mean gaps of the +-pi seam.
void seam(size_t n, int seeds)
{
    double sumNaive = 0, minNaive = 1, minOurs = 1;
    for (int s = 0; s < seeds; ++s)
    {
        Rng      g(77000 + s);
        Cloud<1> c;
        c.p.resize(n);
        for (auto& p : c.p) uniform(g, p.data(), 1, kPi);
        Points<1> q(kQueries);
        for (auto& p : q)
        {
            uniform(g, p.data(), 1, 10 * 2 * kPi / double(n));
            p[0] = p[0] >= 0 ? kPi - p[0] : -kPi - p[0];
        }
        auto dist = [](const double* a, const double* b) { return own_angle(*a, *b); };
        Tree<Exact<nf::SO2>, 1> tree(1, c, nf::KDTreeSingleIndexAdaptorParams(kLeaf));
        Tree<Naive<nf::SO2>, 1> naive(1, c, nf::KDTreeSingleIndexAdaptorParams(kLeaf));
        const auto              best = own_minimum(c, q, dist);
        const double            rn   = recall(c, q, search(naive, q), best, dist);
        minOurs                      = std::min(minOurs, recall(c, q, search(tree, q), best, dist));
        minNaive                     = std::min(minNaive, rn);
        sumNaive += rn;
    }
    emit("seam", "SO2", n, "recall_ours_min", minOurs);
    emit("seam", "SO2", n, "recall_naive_mean", sumNaive / seeds);
    emit("seam", "SO2", n, "recall_naive_min", minNaive);
}

// SO(3), N = 1e5: quaternion sign conventions, and the per-coordinate bound.
void signs_and_bound(int reps)
{
    const size_t n    = 100000;
    auto         dist = [](const double* a, const double* b) { return own_rotation(a, b); };
    Rng          g(4242);
    Points<4>    data(n), queries(kQueries);
    for (auto& p : data) unit_vector(g, p.data(), 4);
    for (auto& p : queries) unit_vector(g, p.data(), 4);

    for (const std::string mode : {"random", "canonical", "continuous"})
    {
        auto fix = [&mode](Points<4>& v)
        {
            std::array<double, 4> prev{0, 0, 0, 1};
            for (auto& p : v)
            {
                double dot = 0;
                for (int k = 0; k < 4; ++k) dot += p[k] * prev[k];
                const bool flip =
                    mode == "canonical" ? p[3] < 0 : (mode == "continuous" && dot < 0);
                if (flip)
                    for (double& x : p) x = -x;
                prev = p;
            }
        };
        Cloud<4> c{data};
        auto     q = queries;
        fix(c.p);
        fix(q);
        const auto              best = own_minimum(c, q, dist);
        Tree<Exact<nf::SO3>, 4> tree(4, c, nf::KDTreeSingleIndexAdaptorParams(kLeaf));
        Tree<Naive<nf::SO3>, 4> naive(4, c, nf::KDTreeSingleIndexAdaptorParams(kLeaf));
        std::vector<double>     t;
        std::vector<size_t>     idx = search(tree, q);
        for (int r = 0; r < reps; ++r)
        {
            double us = 0;
            search(tree, q, &us);
            t.push_back(us);
        }
        emit("signs", "SO3", n, "recall_ours_" + mode, recall(c, q, idx, best, dist));
        emit("signs", "SO3", n, "recall_naive_" + mode, recall(c, q, search(naive, q), best, dist));
        emit("signs", "SO3", n, "t_us_" + mode, median(t));

        if (mode == "random")
        {
            Tree<LooseBound<nf::SO3>, 4> loose(4, c, nf::KDTreeSingleIndexAdaptorParams(kLeaf));
            std::vector<double>          tl;
            for (int r = 0; r < reps; ++r)
            {
                double us = 0;
                idx       = search(loose, q, &us);
                tl.push_back(us);
            }
            emit("bound", "SO3", n, "recall_loose", recall(c, q, idx, best, dist));
            emit("bound", "SO3", n, "t_loose_us", median(tl));
            emit("bound", "SO3", n, "ratio_loose_block", median(tl) / median(t));
        }
    }
}

// The value of an argument, or -1 if it is not a whole number.
long whole_number(const char* text)
{
    char*      end   = nullptr;
    const long value = std::strtol(text, &end, 10);
    return end != text && *end == '\0' ? value : -1;
}
}  // namespace

int main(int argc, char** argv)
{
    const long maxN = argc > 1 ? whole_number(argv[1]) : 100000;
    const long reps = argc > 2 ? whole_number(argv[2]) : 5;
    if (maxN < 1000 || maxN > 10000000 || reps < 1 || reps > 1000)
    {
        std::fprintf(stderr, "usage: verify_exact [largest N, 1000 to 10000000] [repetitions, 1 to 1000]\n");
        return 2;
    }
    using CD          = const double*;
    std::puts("test,space,N,metric,value");

    table2<nf::SO2>(
        "SO2", maxN, reps, [](Rng& g, double* p) { uniform(g, p, 1, kPi); },
        [](CD a, CD b) { return own_angle(*a, *b); });
    table2<nf::S2>(
        "S2", maxN, reps, [](Rng& g, double* p) { unit_vector(g, p, 3); },
        [](CD a, CD b) { return own_direction(a, b); });
    table2<nf::SO3>(
        "SO3", maxN, reps, [](Rng& g, double* p) { unit_vector(g, p, 4); },
        [](CD a, CD b) { return own_rotation(a, b); });
    table2<nf::SE3>(
        "SE3", maxN, reps,
        [](Rng& g, double* p)
        {
            uniform(g, p, 3, 10);
            unit_vector(g, p + 3, 4);
        },
        [](CD a, CD b) { return own_linear(a, b, 3) + own_rotation(a + 3, b + 3); });
    table2<nf::Product<nf::SO3, nf::SO3>>(
        "SO3xSO3", maxN, reps,
        [](Rng& g, double* p)
        {
            unit_vector(g, p, 4);
            unit_vector(g, p + 4, 4);
        },
        [](CD a, CD b) { return own_rotation(a, b) + own_rotation(a + 4, b + 4); });
    // Not in Table II, but named in the paper.
    table2<nf::SE2>(
        "SE2", maxN, reps,
        [](Rng& g, double* p)
        {
            uniform(g, p, 2, 10);
            uniform(g, p + 2, 1, kPi);
        },
        [](CD a, CD b) { return own_linear(a, b, 2) + own_angle(a[2], b[2]); });
    table2<nf::Torus<2>>(
        "T2", maxN, reps, [](Rng& g, double* p) { uniform(g, p, 2, kPi); },
        [](CD a, CD b) { return own_angle(a[0], b[0]) + own_angle(a[1], b[1]); });
    table2<nf::Product<nf::Rn<3>, nf::S2>>(
        "R3xS2", maxN, reps,
        [](Rng& g, double* p)
        {
            uniform(g, p, 3, 10);
            unit_vector(g, p + 3, 3);
        },
        [](CD a, CD b) { return own_linear(a, b, 3) + own_direction(a + 3, b + 3); });

    for (size_t n = 1000; n <= static_cast<size_t>(maxN); n *= 10)
        if (n != 10000) seam(n, n >= 1000000 ? 10 : 30);
    signs_and_bound(reps);
    return 0;
}
