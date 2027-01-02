/***********************************************************************
 * Software License Agreement (BSD License)
 *
 * Copyright 2011-2026 Jose Luis Blanco (joseluisblancoc@gmail.com).
 *   All rights reserved.
 *
 * THE BSD LICENSE
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
 * NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *************************************************************************/

// ===========================================================================
//  Chebyshev (L-infinity) metric: Linf_Adaptor / metric_Linf, checked against
//  brute force on the static, dynamic and incremental indices.
// ===========================================================================

#include "test_helpers.h"

namespace
{
/** N-dimensional point cloud (one std::vector per point). */
template <typename T>
struct LinfCloud
{
    std::vector<std::vector<T>> pts;

    size_t kdtree_get_point_count() const { return pts.size(); }
    T      kdtree_get_pt(const size_t idx, const size_t dim) const { return pts[idx][dim]; }
    template <class BBOX>
    bool kdtree_get_bbox(BBOX&) const
    {
        return false;
    }
};

/** Coordinates in [0, levels) * step: few levels give many exact ties, both
 *  between neighbor distances and with the splitting planes. */
template <typename T>
std::vector<T> random_point(std::mt19937& rng, const size_t dim, const int levels, const T step)
{
    std::uniform_int_distribution<int> coord(0, levels - 1);
    std::vector<T>                     p(dim);
    for (auto& v : p) v = static_cast<T>(coord(rng)) * step;
    return p;
}

template <typename D, typename T>
D linf_dist(const std::vector<T>& p, const T* q)
{
    D d = D();
    for (size_t i = 0; i < p.size(); ++i)
        d = std::max(d, static_cast<D>(std::abs(static_cast<D>(q[i]) - static_cast<D>(p[i]))));
    return d;
}

/** Brute-force L-infinity distances to the live points, ascending. */
template <typename D, typename T, typename IndexType>
std::vector<std::pair<D, IndexType>> bruteforce(
    const LinfCloud<T>& cloud, const std::set<IndexType>& live, const T* q)
{
    std::vector<std::pair<D, IndexType>> all;
    for (const IndexType i : live) all.emplace_back(linf_dist<D>(cloud.pts[i], q), i);
    std::sort(all.begin(), all.end());
    return all;
}

/** KNN results: the k smallest distances, in order, each one the true distance
 *  of its returned point (any point may be returned among equal distances). */
template <typename D, typename T, typename IndexType>
void check_knn(
    const LinfCloud<T>& cloud, const std::set<IndexType>& live, const T* q, const size_t k,
    const size_t nFound, const IndexType* idx, const D* dist)
{
    const auto bf = bruteforce<D>(cloud, live, q);
    ASSERT_EQ(nFound, std::min(k, bf.size()));
    std::set<IndexType> seen;
    for (size_t i = 0; i < nFound; ++i)
    {
        EXPECT_EQ(dist[i], bf[i].first) << "k=" << k << " i=" << i;
        ASSERT_EQ(live.count(idx[i]), 1u);
        EXPECT_EQ(linf_dist<D>(cloud.pts[idx[i]], q), dist[i]);
        EXPECT_TRUE(seen.insert(idx[i]).second) << "duplicate index " << idx[i];
    }
}

/** Radius results: exactly the points strictly closer than the radius. */
template <typename D, typename T, typename IndexType>
void check_radius(
    const LinfCloud<T>& cloud, const std::set<IndexType>& live, const T* q, const D radius,
    const std::vector<nanoflann::ResultItem<IndexType, D>>& matches)
{
    std::set<IndexType> expected;
    for (const auto& e : bruteforce<D>(cloud, live, q))
        if (e.first < radius) expected.insert(e.second);
    std::set<IndexType> got;
    for (const auto& m : matches)
    {
        EXPECT_EQ(linf_dist<D>(cloud.pts[m.first], q), m.second);
        got.insert(m.first);
    }
    EXPECT_EQ(got.size(), matches.size()) << "duplicate indices";
    EXPECT_EQ(got, expected) << "radius=" << radius;
}

template <typename T, typename D, int32_t DIM>
void static_vs_bruteforce(
    const size_t N, const size_t dim, const size_t leaf, const int levels, const T step,
    const unsigned seed)
{
    using cloud_t = LinfCloud<T>;
    using tree_t  = nanoflann::KDTreeSingleIndexAdaptor<
        nanoflann::Linf_Adaptor<T, cloud_t, D, uint32_t>, cloud_t, DIM, uint32_t>;

    std::mt19937 rng(seed);
    cloud_t      cloud;
    for (size_t i = 0; i < N; ++i) cloud.pts.push_back(random_point<T>(rng, dim, levels, step));
    std::set<uint32_t> live;
    for (uint32_t i = 0; i < N; ++i) live.insert(i);

    tree_t index(static_cast<int>(dim), cloud, nanoflann::KDTreeSingleIndexAdaptorParams(leaf));

    for (int t = 0; t < 40; ++t)
    {
        // Queries also fall outside the data range (initial distances > 0).
        const std::vector<T> q = random_point<T>(rng, dim, levels + 2, step);
        for (const size_t k : {size_t(1), size_t(4), size_t(25)})
        {
            std::vector<uint32_t> idx(k);
            std::vector<D>        dist(k);
            const size_t          n = index.knnSearch(q.data(), k, idx.data(), dist.data());
            check_knn(cloud, live, q.data(), k, n, idx.data(), dist.data());

            // rknn: the KNN results closer than the radius.
            const D      r        = static_cast<D>(step * static_cast<T>(levels / 4 + 1));
            const size_t nr       = index.rknnSearch(q.data(), k, idx.data(), dist.data(), r);
            const auto   bf       = bruteforce<D>(cloud, live, q.data());
            size_t       inRadius = 0;
            while (inRadius < bf.size() && bf[inRadius].first < r) ++inRadius;
            ASSERT_EQ(nr, std::min(k, inRadius));
            for (size_t i = 0; i < nr; ++i) EXPECT_EQ(dist[i], bf[i].first);
        }
        for (const int r : {0, 1, levels / 4 + 1, levels})
        {
            const D radius = static_cast<D>(static_cast<T>(r) * step);
            std::vector<nanoflann::ResultItem<uint32_t, D>> matches;
            (void)index.radiusSearch(q.data(), radius, matches);
            check_radius(cloud, live, q.data(), radius, matches);
        }
    }
}
}  // namespace

TEST(kdtree_linf, evalMetric_known_values)
{
    LinfCloud<double> cloud;
    cloud.pts = {{0.0, 0.0, 0.0}, {1.0, -2.0, 0.5}, {-3.0, 1.0, 2.5}};
    nanoflann::Linf_Adaptor<double, LinfCloud<double>> metric(cloud);
    const double                                       q[3] = {0.5, 0.5, 0.5};
    EXPECT_DOUBLE_EQ(metric.evalMetric(q, 0, 3), 0.5);
    EXPECT_DOUBLE_EQ(metric.evalMetric(q, 1, 3), 2.5);
    EXPECT_DOUBLE_EQ(metric.evalMetric(q, 2, 3), 3.5);
    EXPECT_DOUBLE_EQ(metric.accum_dist(-1.0, 2.0, 0), 3.0);

    EXPECT_TRUE(
        (nanoflann::is_max_metric<nanoflann::Linf_Adaptor<double, LinfCloud<double>>>::value));
    EXPECT_FALSE(
        (nanoflann::is_max_metric<nanoflann::L1_Adaptor<double, LinfCloud<double>>>::value));
    EXPECT_FALSE(
        (nanoflann::is_max_metric<nanoflann::L2_Adaptor<double, LinfCloud<double>>>::value));
}

// A point that is near in every coordinate must beat one that is very near in
// all but one coordinate: L1/L2-style summed pruning bounds get this wrong.
TEST(kdtree_linf, known_answer)
{
    LinfCloud<double> cloud;
    cloud.pts    = {{0.0, 0.0, 3.0}, {2.0, 2.0, 2.0}, {2.9, 0.0, 0.0}, {-2.5, -2.5, 0.0}};
    using tree_t = nanoflann::KDTreeSingleIndexAdaptor<
        nanoflann::Linf_Adaptor<double, LinfCloud<double>>, LinfCloud<double>, 3, uint32_t>;
    tree_t index(3, cloud, nanoflann::KDTreeSingleIndexAdaptorParams(1));

    const double q[3] = {0.0, 0.0, 0.0};
    uint32_t     idx[4];
    double       dist[4];
    ASSERT_EQ(index.knnSearch(q, 4, idx, dist), 4u);
    const uint32_t expectedIdx[4]  = {1, 3, 2, 0};
    const double   expectedDist[4] = {2.0, 2.5, 2.9, 3.0};
    for (int i = 0; i < 4; ++i)
    {
        EXPECT_EQ(idx[i], expectedIdx[i]);
        EXPECT_DOUBLE_EQ(dist[i], expectedDist[i]);
    }

    std::vector<nanoflann::ResultItem<uint32_t, double>> matches;
    ASSERT_EQ(index.radiusSearch(q, 2.6, matches), 2u);  // plain (not squared) radius
}

TEST(kdtree_linf, static_vs_bruteforce)
{
    unsigned seed = 1;
    for (const size_t dim : {size_t(1), size_t(2), size_t(3), size_t(7)})
        for (const size_t leaf : {size_t(1), size_t(3), size_t(10)})
            for (const size_t N : {size_t(1), size_t(10), size_t(300)})
            {
                // Coarse grid (many ties) and fine grid (few ties).
                static_vs_bruteforce<float, float, -1>(N, dim, leaf, 6, 0.5f, seed++);
                static_vs_bruteforce<double, double, -1>(N, dim, leaf, 6, 0.5, seed++);
                static_vs_bruteforce<double, double, -1>(N, dim, leaf, 1000, 0.01, seed++);
            }
}

TEST(kdtree_linf, static_fixed_dim_vs_bruteforce)
{
    for (unsigned seed = 0; seed < 5; ++seed)
    {
        static_vs_bruteforce<float, float, 3>(500, 3, 2, 20, 0.25f, seed);
        static_vs_bruteforce<double, double, 2>(500, 2, 5, 1000, 0.001, seed);
    }
}

TEST(kdtree_linf, unsigned_elements_vs_bruteforce)
{
    for (unsigned seed = 0; seed < 5; ++seed)
    {
        static_vs_bruteforce<uint8_t, int32_t, -1>(400, 4, 3, 256, uint8_t(1), seed);
        static_vs_bruteforce<int16_t, int32_t, -1>(400, 3, 1, 9, int16_t(1000), seed);
    }
}

TEST(kdtree_linf, metric_traits_vector_of_vectors)
{
    std::vector<std::vector<double>> samples;
    srand(3);
    generateRandomPointCloud(samples, 400, 5, 10.0);
    using kd_t = KDTreeVectorOfVectorsAdaptor<
        std::vector<std::vector<double>>, double, -1, nanoflann::metric_Linf>;
    kd_t index(5, samples, 4);

    LinfCloud<double> cloud;
    cloud.pts = samples;
    std::set<size_t> live;
    for (size_t i = 0; i < samples.size(); ++i) live.insert(i);

    std::mt19937 rng(5);
    for (int t = 0; t < 50; ++t)
    {
        const std::vector<double>       q = random_point<double>(rng, 5, 1000, 0.01);
        size_t                          idx[8];
        double                          dist[8];
        nanoflann::KNNResultSet<double> rs(8);
        rs.init(idx, dist);
        index.index->findNeighbors(rs, q.data());
        check_knn(cloud, live, q.data(), 8, rs.size(), idx, dist);
    }
}

TEST(kdtree_linf, dynamic_add_remove_vs_bruteforce)
{
    using cloud_t = LinfCloud<double>;
    using tree_t  = nanoflann::KDTreeSingleIndexDynamicAdaptor<
        nanoflann::Linf_Adaptor<double, cloud_t, double, size_t>, cloud_t, -1, size_t>;

    std::mt19937     rng(11);
    cloud_t          cloud;
    tree_t           index(3, cloud, nanoflann::KDTreeSingleIndexAdaptorParams(2), 4000);
    std::set<size_t> live;

    for (int batch = 0; batch < 5; ++batch)
    {
        const size_t start = cloud.pts.size();
        for (int i = 0; i < 200; ++i) cloud.pts.push_back(random_point<double>(rng, 3, 12, 0.5));
        index.addPoints(start, cloud.pts.size() - 1);
        for (size_t i = start; i < cloud.pts.size(); ++i) live.insert(i);

        // Remove a third of the live points.
        std::vector<size_t> order(live.begin(), live.end());
        std::shuffle(order.begin(), order.end(), rng);
        for (size_t i = 0; i < order.size() / 3; ++i)
        {
            index.removePoint(order[i]);
            live.erase(order[i]);
        }

        for (int t = 0; t < 30; ++t)
        {
            const std::vector<double>               q = random_point<double>(rng, 3, 14, 0.5);
            const size_t                            k = 10;
            std::vector<size_t>                     idx(k);
            std::vector<double>                     dist(k);
            nanoflann::KNNResultSet<double, size_t> rs(k);
            rs.init(idx.data(), dist.data());
            index.findNeighbors(rs, q.data());
            check_knn(cloud, live, q.data(), k, rs.size(), idx.data(), dist.data());

            std::vector<nanoflann::ResultItem<size_t, double>> matches;
            nanoflann::RadiusResultSet<double, size_t>         rr(1.25, matches);
            index.findNeighbors(rr, q.data());
            check_radius(cloud, live, q.data(), 1.25, matches);
        }
    }
}

/** Incremental index vs. brute force with interleaved adds/removes. A
 *  compile-time DIM also caches the coordinates in each node, which is what the
 *  NANOFLANN_INCREMENTAL_INNODE_DISTANCE path combines per axis; DIM=-1 goes
 *  through evalMetric() instead. */
template <int32_t DIM>
void incremental_vs_bruteforce(const size_t dim)
{
    using cloud_t = LinfCloud<double>;
    using tree_t  = nanoflann::KDTreeSingleIndexIncrementalAdaptor<
        nanoflann::Linf_Adaptor<double, cloud_t, double, uint32_t>, cloud_t, DIM, uint32_t>;

    std::mt19937       rng(static_cast<unsigned>(100 + dim));
    cloud_t            cloud;
    tree_t             index(static_cast<int32_t>(dim), cloud);
    std::set<uint32_t> live;

    for (int batch = 0; batch < 6; ++batch)
    {
        const uint32_t start = static_cast<uint32_t>(cloud.pts.size());
        for (int i = 0; i < 250; ++i) cloud.pts.push_back(random_point<double>(rng, dim, 15, 0.5));
        const uint32_t end = static_cast<uint32_t>(cloud.pts.size()) - 1;
        index.addPoints(start, end);
        for (uint32_t i = start; i <= end; ++i) live.insert(i);

        std::vector<uint32_t> order(live.begin(), live.end());
        std::shuffle(order.begin(), order.end(), rng);
        for (size_t i = 0; i < order.size() / 4; ++i)
        {
            index.removePoint(order[i]);
            live.erase(order[i]);
        }
        ASSERT_EQ(index.size(), live.size());

        for (int t = 0; t < 30; ++t)
        {
            const std::vector<double> q = random_point<double>(rng, dim, 17, 0.5);
            for (const size_t k : {size_t(1), size_t(7)})
            {
                std::vector<uint32_t> idx(k);
                std::vector<double>   dist(k);
                const size_t          n = index.knnSearch(q.data(), k, idx.data(), dist.data());
                check_knn(cloud, live, q.data(), k, n, idx.data(), dist.data());
            }
            std::vector<nanoflann::ResultItem<uint32_t, double>> matches;
            (void)index.radiusSearch(q.data(), 1.5, matches);
            check_radius(cloud, live, q.data(), 1.5, matches);
        }
    }
}

TEST(kdtree_linf, incremental_add_remove_vs_bruteforce)
{
    for (const size_t dim : {size_t(2), size_t(3), size_t(6)}) incremental_vs_bruteforce<-1>(dim);
}

TEST(kdtree_linf, incremental_fixed_dim_vs_bruteforce)
{
    incremental_vs_bruteforce<2>(2);
    incremental_vs_bruteforce<3>(3);
    incremental_vs_bruteforce<6>(6);
}

namespace
{
template <typename T>
void check_linf_evalMetric_lanes_and_edges()
{
    const size_t dims[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 15, 16, 17, 31, 32, 33, 64, 65};
    for (const size_t dim : dims)
    {
        LinfCloud<T> cloud;
        cloud.pts.assign(1, std::vector<T>(dim, T(0)));
        std::vector<T>                              q(dim, T(0));
        nanoflann::Linf_Adaptor<T, LinfCloud<T>, T> metric(cloud);

        // Empty / all-zero (including -0.0) must return +0.0.
        if (dim == 0)
        {
            const T dummy = T(0);
            const T got   = metric.evalMetric(&dummy, 0, 0);
            EXPECT_EQ(got, T(0));
            EXPECT_FALSE(std::signbit(got));
            continue;
        }
        std::fill(cloud.pts[0].begin(), cloud.pts[0].end(), T(-0.0));
        std::fill(q.begin(), q.end(), T(-0.0));
        {
            const T got = metric.evalMetric(q.data(), 0, dim);
            EXPECT_EQ(got, T(0));
            EXPECT_FALSE(std::signbit(got));
        }

        // Place the unique maximum at every coordinate index (covers every lane
        // and every tail remainder position).
        for (size_t pos = 0; pos < dim; ++pos)
        {
            for (size_t i = 0; i < dim; ++i)
            {
                cloud.pts[0][i] = static_cast<T>(i % 5);
                q[i]            = static_cast<T>((i % 5) + 1);
            }
            const T peak = static_cast<T>(100 + pos);
            q[pos]       = cloud.pts[0][pos] - peak;
            EXPECT_EQ(metric.evalMetric(q.data(), 0, dim), peak);
        }

        // NaN must be ignored (matching `if (diff > result) result = diff`), both
        // alone and alongside a finite maximum, and +Inf must win over finite values.
        for (size_t pos = 0; pos < std::min<size_t>(dim, 10); ++pos)
        {
            std::fill(cloud.pts[0].begin(), cloud.pts[0].end(), T(0));
            std::fill(q.begin(), q.end(), T(0));
            q[pos] = std::numeric_limits<T>::quiet_NaN();
            EXPECT_EQ(metric.evalMetric(q.data(), 0, dim), T(0));

            if (dim > 1)
            {
                const size_t finPos = (pos + 1) % dim;
                q[finPos]           = T(-17.5);
                EXPECT_EQ(metric.evalMetric(q.data(), 0, dim), T(17.5));
            }
            if (dim >= 8)
            {
                // Finite values in the same lane (pos +/- 4 and pos +/- 2) must
                // survive a NaN in that lane.
                std::fill(q.begin(), q.end(), T(0));
                q[pos]             = std::numeric_limits<T>::quiet_NaN();
                q[(pos + 4) % dim] = T(21.25);
                EXPECT_EQ(metric.evalMetric(q.data(), 0, dim), T(21.25));

                std::fill(q.begin(), q.end(), T(0));
                q[pos]             = T(19.5);
                q[(pos + 2) % dim] = std::numeric_limits<T>::quiet_NaN();
                EXPECT_EQ(metric.evalMetric(q.data(), 0, dim), T(19.5));
            }

            q[pos] = std::numeric_limits<T>::infinity();
            EXPECT_TRUE(std::isinf(metric.evalMetric(q.data(), 0, dim)));
        }
    }
}
}  // namespace

TEST(kdtree_linf, evalMetric_high_dim_lanes_and_edges)
{
    check_linf_evalMetric_lanes_and_edges<float>();
    check_linf_evalMetric_lanes_and_edges<double>();

    // Unsigned elements with signed wider DistanceType across lane/tail boundaries.
    for (const size_t dim : {size_t(0), size_t(3), size_t(7), size_t(8), size_t(9), size_t(19)})
    {
        LinfCloud<uint8_t> cloud;
        cloud.pts.assign(1, std::vector<uint8_t>(dim, uint8_t(10)));
        std::vector<uint8_t>                                          q(dim, uint8_t(12));
        nanoflann::Linf_Adaptor<uint8_t, LinfCloud<uint8_t>, int32_t> metric(cloud);
        if (dim == 0)
        {
            const uint8_t dummy = 0;
            EXPECT_EQ(metric.evalMetric(&dummy, 0, 0), 0);
            continue;
        }
        for (size_t pos = 0; pos < dim; ++pos)
        {
            std::fill(cloud.pts[0].begin(), cloud.pts[0].end(), uint8_t(10));
            std::fill(q.begin(), q.end(), uint8_t(12));
            cloud.pts[0][pos] = 250;
            q[pos]            = 3;
            EXPECT_EQ(metric.evalMetric(q.data(), 0, dim), 247);
        }
    }
}

TEST(kdtree_linf, high_dim_static_vs_bruteforce)
{
    static_vs_bruteforce<float, float, -1>(256, 16, 8, 20, 0.25f, 41);
    static_vs_bruteforce<float, float, -1>(256, 33, 8, 20, 0.25f, 42);
    static_vs_bruteforce<double, double, -1>(256, 17, 8, 100, 0.05, 43);
    static_vs_bruteforce<double, double, -1>(256, 64, 8, 100, 0.05, 44);
}
