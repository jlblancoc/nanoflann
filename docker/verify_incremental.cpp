// Exactness of the incremental index under churn (Sec. V of the paper): poses
// are added in batches, trimmed by a sliding box and removed one by one, while
// k-NN results are compared with an exhaustive scan that uses its own formulas.
//
// CSV on stdout: test,space,N,metric,value

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <nanoflann.hpp>
#include <random>
#include <vector>

namespace nf = nanoflann;

namespace
{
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

// Squared translation, plus 2 - 2|<p,q>| for the rotation if there is one.
template <size_t D>
double own_distance(const std::array<double, D>& a, const std::array<double, D>& b)
{
    double s = 0;
    for (int k = 0; k < 3; ++k) s += (a[k] - b[k]) * (a[k] - b[k]);
    if constexpr (D == 7)
    {
        double c = 0;
        for (int k = 3; k < 7; ++k) c += a[k] * b[k];
        s += 2 - 2 * std::fabs(c);
    }
    return s;
}

template <size_t D>
std::array<double, D> sample(std::mt19937_64& g, double cx)
{
    std::uniform_real_distribution<double> u(-10, 10);
    std::normal_distribution<double>       gauss(0, 1);
    std::array<double, D>                  p{};
    for (int k = 0; k < 3; ++k) p[k] = u(g);
    p[0] += cx;
    if constexpr (D == 7)
    {
        double s = 0;
        for (int k = 3; k < 7; ++k)
        {
            p[k] = gauss(g);
            s += p[k] * p[k];
        }
        for (int k = 3; k < 7; ++k) p[k] /= std::sqrt(s);
    }
    return p;
}

template <size_t D, class Index>
bool run(const char* name, Index& index, Cloud<D>& c)
{
    constexpr int     kFrames = 60, kBatch = 2000, kNeighbors = 5;
    std::mt19937_64   g(31);
    std::vector<char> live;
    c.p.reserve(kFrames * kBatch);  // the asynchronous index reads it concurrently
    live.reserve(kFrames * kBatch);
    size_t queries = 0, exact = 0, liveOk = 0;
    for (int f = 0; f < kFrames; ++f)
    {
        const double   cx    = 0.7 * f;
        const uint32_t start = uint32_t(c.p.size());
        for (int i = 0; i < kBatch; ++i)
        {
            c.p.push_back(sample<D>(g, cx));
            live.push_back(1);
        }
        index.addPoints(start, uint32_t(c.p.size()) - 1);

        typename Index::BoundingBox keep;
        nf::resize(keep, D);
        for (size_t k = 0; k < D; ++k)
        {
            keep[k].low  = k == 0 ? cx - 8 : (k < 3 ? -9.0 : -1.0);
            keep[k].high = k == 0 ? cx + 8 : (k < 3 ? 9.0 : 1.0);
        }
        index.removeOutsideBox(keep);
        for (size_t i = 0; i < c.p.size(); ++i)
            for (int k = 0; k < 3; ++k)
                if (c.p[i][k] < keep[k].low || c.p[i][k] > keep[k].high) live[i] = 0;
        for (int i = 0; i < 100; ++i)
        {
            const uint32_t r = uint32_t(g() % c.p.size());
            if (!live[r]) continue;
            index.removePoint(r);
            live[r] = 0;
        }
        liveOk += index.size() == size_t(std::count(live.begin(), live.end(), 1));

        for (int i = 0; i < 100; ++i)
        {
            const auto                               q = sample<D>(g, cx);
            std::vector<std::pair<double, uint32_t>> all;
            for (uint32_t j = 0; j < c.p.size(); ++j)
                if (live[j]) all.emplace_back(own_distance<D>(q, c.p[j]), j);
            std::partial_sort(all.begin(), all.begin() + kNeighbors, all.end());
            uint32_t   ti[kNeighbors];
            double     td[kNeighbors];
            const auto found = index.knnSearch(q.data(), kNeighbors, ti, td);
            bool       ok    = size_t(found) == size_t(kNeighbors);
            for (int k = 0; ok && k < kNeighbors; ++k)
                ok = ti[k] == all[k].second && std::fabs(td[k] - all[k].first) < 1e-9 * (1 + td[k]);
            exact += ok;
            ++queries;
        }
    }
    std::printf("churn,%s,%zu,recall5,%.6f\n", name, index.size(), double(exact) / double(queries));
    std::printf("churn,%s,%zu,live_count_ok,%.6f\n", name, index.size(), double(liveOk) / kFrames);
    return exact == queries && liveOk == kFrames;
}
}  // namespace

int main()
{
    using R3      = nf::L2_Simple_Adaptor<double, Cloud<3>>;
    using Se3     = nf::Manifold_Adaptor<nf::SE3, double, Cloud<7>>;
    const auto p  = nf::KDTreeIncrementalIndexParams(0.85f, 0.5f);
    bool       ok = true;
    {
        Cloud<3>                                                           c;
        nf::KDTreeSingleIndexIncrementalAdaptor<R3, Cloud<3>, 3, uint32_t> t(3, c, p);
        ok = run<3>("R3_sync", t, c) && ok;
    }
    {
        Cloud<7>                                                            c;
        nf::KDTreeSingleIndexIncrementalAdaptor<Se3, Cloud<7>, 7, uint32_t> t(7, c, p);
        ok = run<7>("SE3_sync", t, c) && ok;
    }
    {
        Cloud<3>                                                             c;
        nf::KDTreeSingleIndexIncrementalAdaptorMT<R3, Cloud<3>, 3, uint32_t> t(3, c, p, 1.3, 2000);
        ok = run<3>("R3_async", t, c) && ok;
    }
    {
        Cloud<7>                                                              c;
        nf::KDTreeSingleIndexIncrementalAdaptorMT<Se3, Cloud<7>, 7, uint32_t> t(7, c, p, 1.3, 2000);
        ok = run<7>("SE3_async", t, c) && ok;
    }
    return ok ? 0 : 1;
}
