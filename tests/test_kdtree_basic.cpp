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

#include "test_helpers.h"

TEST(kdtree, L1_vs_bruteforce)
{
    srand(static_cast<unsigned int>(time(nullptr)));
    for (int knn = 1; knn < 20; knn += 3)
    {
        for (int i = 0; i < 500; i++)
        {
            L1_vs_bruteforce_test<float>(10, 2, knn);

            L1_vs_bruteforce_test<float>(100, 2, knn);
            L1_vs_bruteforce_test<float>(100, 3, knn);
            L1_vs_bruteforce_test<float>(100, 7, knn);

            L1_vs_bruteforce_test<double>(100, 2, knn);
            L1_vs_bruteforce_test<double>(100, 3, knn);
            L1_vs_bruteforce_test<double>(100, 7, knn);
        }
    }
}

TEST(kdtree, L1_vs_bruteforce_rknn)
{
    srand(static_cast<unsigned int>(time(nullptr)));
    for (size_t knn = 1; knn < 20; knn += 3)
    {
        for (int r = 1; r < 5; r++)
        {
            const float rf = static_cast<float>(r);
            for (int i = 0; i < 100; i++)
            {
                rknn_L1_vs_bruteforce_test<float>(100, 2, knn, 9.0f * rf * rf);
                rknn_L1_vs_bruteforce_test<float>(100, 3, knn, 9.0f * rf * rf);
                rknn_L1_vs_bruteforce_test<float>(100, 7, knn, 9.0f * rf * rf);

                rknn_L1_vs_bruteforce_test<double>(100, 2, knn, 9.0 * r * r);
                rknn_L1_vs_bruteforce_test<double>(100, 3, knn, 9.0 * r * r);
                rknn_L1_vs_bruteforce_test<double>(100, 7, knn, 9.0 * r * r);
            }
        }
    }
}

TEST(kdtree, L2_vs_L2_simple)
{
    for (int nResults = 1; nResults < 10; nResults++)
    {
        L2_vs_L2_simple_test<float>(5, nResults);

        L2_vs_L2_simple_test<float>(100, nResults);
        L2_vs_L2_simple_test<double>(100, nResults);
    }
}

TEST(kdtree, robust_empty_tree)
{
    // Try to build a tree with 0 data points, to test
    // robustness against this situation:
    PointCloud<double> cloud;

    double query_pt[3] = {0.5, 0.5, 0.5};

    // construct a kd-tree index:
    typedef KDTreeSingleIndexAdaptor<
        L2_Simple_Adaptor<double, PointCloud<double>>, PointCloud<double>, 3 /* dim */
        >
        my_kd_tree_simple_t;

    my_kd_tree_simple_t index1(3 /*dim*/, cloud, KDTreeSingleIndexAdaptorParams(10 /* max leaf */));

    // Now we will try to search in the tree, and WE EXPECT a result of
    // no neighbors found if the error detection works fine:
    const size_t                    num_results = 1;
    std::vector<size_t>             ret_index(num_results);
    std::vector<double>             out_dist_sqr(num_results);
    nanoflann::KNNResultSet<double> resultSet(num_results);
    resultSet.init(&ret_index[0], &out_dist_sqr[0]);
    bool result = index1.findNeighbors(resultSet, &query_pt[0]);
    EXPECT_EQ(result, false);
}

TEST(kdtree, L2_vs_bruteforce)
{
    srand(static_cast<unsigned int>(time(nullptr)));
    for (int knn = 1; knn < 20; knn += 3)
    {
        for (int i = 0; i < 500; i++)
        {
            L2_vs_bruteforce_test<float>(10, 2, knn);

            L2_vs_bruteforce_test<float>(100, 2, knn);
            L2_vs_bruteforce_test<float>(100, 3, knn);
            L2_vs_bruteforce_test<float>(100, 7, knn);

            L2_vs_bruteforce_test<double>(100, 2, knn);
            L2_vs_bruteforce_test<double>(100, 3, knn);
            L2_vs_bruteforce_test<double>(100, 7, knn);
        }
    }
}

TEST(kdtree, box_L2_vs_bruteforce)
{
    srand(static_cast<unsigned int>(time(nullptr)));
    for (int i = 0; i < 500; i++)
    {
        box_L2_vs_bruteforce_test<float>(10, 2);

        box_L2_vs_bruteforce_test<float>(100, 2);
        box_L2_vs_bruteforce_test<float>(100, 3);
        box_L2_vs_bruteforce_test<float>(100, 7);

        box_L2_vs_bruteforce_test<double>(100, 2);
        box_L2_vs_bruteforce_test<double>(100, 3);
        box_L2_vs_bruteforce_test<double>(100, 7);
    }
}

TEST(kdtree, L2_vs_bruteforce_rknn)
{
    srand(static_cast<unsigned int>(time(nullptr)));
    for (size_t knn = 1; knn < 20; knn += 3)
    {
        for (int r = 1; r < 5; r++)
        {
            const float rf = static_cast<float>(r);
            for (int i = 0; i < 100; i++)
            {
                rknn_L2_vs_bruteforce_test<float>(100, 2, knn, 9.0f * rf * rf);
                rknn_L2_vs_bruteforce_test<float>(100, 3, knn, 9.0f * rf * rf);
                rknn_L2_vs_bruteforce_test<float>(100, 7, knn, 9.0f * rf * rf);

                rknn_L2_vs_bruteforce_test<double>(100, 2, knn, 9.0 * r * r);
                rknn_L2_vs_bruteforce_test<double>(100, 3, knn, 9.0 * r * r);
                rknn_L2_vs_bruteforce_test<double>(100, 7, knn, 9.0 * r * r);
            }
        }
    }
}

// The concurrent (multi-threaded) build path is compiled out under
// NANOFLANN_NO_THREADS (requesting n_thread_build != 1 then throws), so these
// tests only apply when threading is enabled.
#ifndef NANOFLANN_NO_THREADS
TEST(kdtree, L2_concurrent_build_vs_bruteforce)
{
    srand(static_cast<unsigned int>(time(nullptr)));
    for (int i = 0; i < 10; i++)
    {
        L2_concurrent_build_vs_bruteforce_test<float>(100, 2);
        L2_concurrent_build_vs_bruteforce_test<float>(100, 3);
        L2_concurrent_build_vs_bruteforce_test<float>(100, 7);

        L2_concurrent_build_vs_bruteforce_test<double>(100, 2);
        L2_concurrent_build_vs_bruteforce_test<double>(100, 3);
        L2_concurrent_build_vs_bruteforce_test<double>(100, 7);
    }
}

TEST(kdtree, L2_concurrent_build_vs_L2)
{
    srand(static_cast<unsigned int>(time(nullptr)));
    for (int i = 0; i < 10; i++)
    {
        L2_concurrent_build_vs_L2_test<float>(100, 2);
        L2_concurrent_build_vs_L2_test<float>(100, 3);
        L2_concurrent_build_vs_L2_test<float>(100, 7);

        L2_concurrent_build_vs_L2_test<double>(100, 2);
        L2_concurrent_build_vs_L2_test<double>(100, 3);
        L2_concurrent_build_vs_L2_test<double>(100, 7);
    }
}
#endif  // NANOFLANN_NO_THREADS

TEST(kdtree, same_points)
{
    using num_t         = double;
    using point_cloud_t = PointCloud<num_t>;
    using kdtree_t      = KDTreeSingleIndexAdaptor<
        L2_Simple_Adaptor<num_t, point_cloud_t>, point_cloud_t, 3 /* dim */>;

    point_cloud_t cloud;
    cloud.pts.resize(16);
    for (size_t i = 0; i < 16; ++i)
    {
        cloud.pts[i].x = -1.;
        cloud.pts[i].y = 0.;
        cloud.pts[i].z = 1.;
    }

    kdtree_t idx(3 /*dim*/, cloud);
}

// Pins the (documented) exclusive radius-search boundary: a candidate is
// accepted only when its squared distance is *strictly less than* the radius.
TEST(kdtree, radius_search_exclusive_boundary)
{
    using num_t         = double;
    using point_cloud_t = PointCloud<num_t>;
    using kdtree_t      = KDTreeSingleIndexAdaptor<
        L2_Simple_Adaptor<num_t, point_cloud_t>, point_cloud_t, 3 /* dim */>;

    // Three points on the x-axis at squared distances 1, 4, 9 from the origin.
    point_cloud_t cloud;
    cloud.pts = {{1., 0., 0.}, {2., 0., 0.}, {3., 0., 0.}};

    kdtree_t index(3 /*dim*/, cloud, KDTreeSingleIndexAdaptorParams(10));

    using IndexType                                               = typename kdtree_t::IndexType;
    const num_t                                          query[3] = {0., 0., 0.};
    std::vector<nanoflann::ResultItem<IndexType, num_t>> matches;
    nanoflann::SearchParameters                          sp;  // sorted == true by default

    // radius == 4 (squared): the point at squared-distance 4 must be EXCLUDED;
    // only the point at squared-distance 1 qualifies.
    const size_t n = index.radiusSearch(query, num_t(4), matches, sp);
    EXPECT_EQ(n, 1u);
    ASSERT_EQ(matches.size(), 1u);
    EXPECT_EQ(matches[0].first, 0u);
    EXPECT_NEAR(matches[0].second, num_t(1), 1e-12);

    // A radius just above 4 now includes the second point (squared-distance 4).
    const size_t n2 = index.radiusSearch(query, std::nextafter(num_t(4), num_t(1e9)), matches, sp);
    EXPECT_EQ(n2, 2u);
}

// Direct known-answer check of KDTreeVectorOfVectorsAdaptor over the plain
// std::vector<std::vector<T>> container (also exercised indirectly by the
// L1/L2/rknn/box brute-force helpers).
TEST(kdtree, vector_of_vectors_known_answer)
{
    using num_t                         = double;
    std::vector<std::vector<num_t>> pts = {{0., 0.}, {1., 0.}, {0., 1.}, {5., 5.}};

    using kdtree_t = KDTreeVectorOfVectorsAdaptor<std::vector<std::vector<num_t>>, num_t, 2>;
    kdtree_t index(2 /*dim*/, pts, 10 /* max leaf */);

    const num_t                    q[2] = {0.9, 0.1};
    size_t                         idx  = 0;
    num_t                          d2   = 0;
    nanoflann::KNNResultSet<num_t> rs(1);
    rs.init(&idx, &d2);
    index.index->findNeighbors(rs, q);

    EXPECT_EQ(idx, 1u);  // (1,0) is the nearest to (0.9,0.1)
    EXPECT_NEAR(d2, 0.01 + 0.01, 1e-12);
}

// ---------------------------------------------------------------------------
// Unsigned / integral ElementType.
//
// Building an index over an unsigned ElementType used to abort with a
// heap-buffer-overflow inside planeSplit(): the spread sentinel in
// middleSplit_() wrapped around to the largest representable value, no cut
// dimension was ever selected, and the resulting degenerate cut sent every
// point to the same side of the partition.
// ---------------------------------------------------------------------------

TEST(kdtree, unsigned_vs_bruteforce)
{
    for (uint64_t seed = 0; seed < 20; seed++)
    {
        integral_kd_vs_bruteforce_test<uint8_t, int32_t, L2_Simple_Adaptor, false>(
            200, 5, 255, seed);
        integral_kd_vs_bruteforce_test<uint8_t, int32_t, L2_Adaptor, false>(200, 5, 255, seed);
        integral_kd_vs_bruteforce_test<uint8_t, int32_t, L1_Adaptor, true>(200, 5, 255, seed);

        // A floating-point DistanceType is equally valid:
        integral_kd_vs_bruteforce_test<uint8_t, float, L2_Simple_Adaptor, false>(200, 5, 255, seed);

        integral_kd_vs_bruteforce_test<uint16_t, int64_t, L2_Simple_Adaptor, false>(
            300, 5, 65535, seed);

        // Full uint32_t and uint64_t ranges: exercise the span and midpoint
        // computations in middleSplit_(), which overflow if done in
        // ElementType, and the metric subtractions, which wrap around.
        integral_kd_vs_bruteforce_test<uint32_t, double, L2_Simple_Adaptor, false>(
            300, 5, std::numeric_limits<uint32_t>::max(), seed);
        integral_kd_vs_bruteforce_test<uint64_t, double, L2_Simple_Adaptor, false>(
            300, 5, std::numeric_limits<uint64_t>::max(), seed);
    }
}

TEST(kdtree, signed_extreme_range)
{
    // Coordinates spanning nearly the whole int32_t range: computing spans,
    // spreads or the split midpoint in ElementType overflows (UB), so they
    // must be evaluated in the wider DistanceType.
    using cloud_t   = PointCloud<int32_t>;
    using adaptor_t = L2_Simple_Adaptor<int32_t, cloud_t, double>;
    using kdtree_t  = KDTreeSingleIndexAdaptor<adaptor_t, cloud_t, 3 /* dim */>;

    const int32_t lo = std::numeric_limits<int32_t>::min();
    const int32_t hi = std::numeric_limits<int32_t>::max();

    std::mt19937_64                        rng(99);
    std::uniform_int_distribution<int32_t> dis(lo, hi);

    cloud_t cloud;
    cloud.pts.resize(400);
    for (auto& p : cloud.pts)
    {
        p.x = dis(rng);
        p.y = dis(rng);
        p.z = dis(rng);
    }
    // Force the bounding box to actually span the full range:
    cloud.pts[0] = {lo, lo, lo};
    cloud.pts[1] = {hi, hi, hi};

    kdtree_t index(3 /*dim*/, cloud, KDTreeSingleIndexAdaptorParams(10));

    const int32_t query_pt[3] = {0, 1000, -1000};
    size_t        ret_index   = 0;
    double        out_dist    = -1;

    nanoflann::KNNResultSet<double> resultSet(1);
    resultSet.init(&ret_index, &out_dist);
    ASSERT_TRUE(index.findNeighbors(resultSet, &query_pt[0]));

    double bf_best = std::numeric_limits<double>::max();
    for (const auto& p : cloud.pts)
    {
        const double dx = double(query_pt[0]) - double(p.x);
        const double dy = double(query_pt[1]) - double(p.y);
        const double dz = double(query_pt[2]) - double(p.z);
        bf_best         = std::min(bf_best, dx * dx + dy * dy + dz * dz);
    }

    EXPECT_EQ(out_dist, bf_best);
}

TEST(kdtree, unsigned_radius_search)
{
    using cloud_t   = PointCloud<uint8_t>;
    using adaptor_t = L2_Simple_Adaptor<uint8_t, cloud_t, int32_t>;
    using kdtree_t  = KDTreeSingleIndexAdaptor<adaptor_t, cloud_t, 3 /* dim */>;

    cloud_t cloud;
    generateRandomIntegralPointCloud<uint8_t>(cloud, 500, 255, 42);

    kdtree_t index(3 /*dim*/, cloud, KDTreeSingleIndexAdaptorParams(10));

    const uint8_t query_pt[3] = {100, 120, 140};
    const int32_t radius      = 10000;

    std::vector<nanoflann::ResultItem<typename kdtree_t::IndexType, int32_t>> matches;
    const size_t nFound = index.radiusSearch(&query_pt[0], radius, matches);

    const auto sq_dist = [&](const size_t i) -> int32_t
    {
        const int32_t dx = int32_t(query_pt[0]) - int32_t(cloud.pts[i].x);
        const int32_t dy = int32_t(query_pt[1]) - int32_t(cloud.pts[i].y);
        const int32_t dz = int32_t(query_pt[2]) - int32_t(cloud.pts[i].z);
        return dx * dx + dy * dy + dz * dz;
    };

    // RadiusResultSet::addPoint keeps a point only if dist < radius (strict):
    std::set<kdtree_t::IndexType> expected;
    for (size_t i = 0; i < cloud.pts.size(); i++)
        if (sq_dist(i) < radius) expected.insert(static_cast<kdtree_t::IndexType>(i));

    // Compare the actual membership, not just the count. The results are not
    // requested sorted, so compare them as a set:
    std::set<kdtree_t::IndexType> found;
    for (const auto& m : matches)
    {
        found.insert(m.first);
        EXPECT_EQ(m.second, sq_dist(m.first));
    }

    EXPECT_GT(expected.size(), 0u);
    EXPECT_EQ(nFound, expected.size());
    EXPECT_TRUE(found == expected);
}

namespace
{
template <typename Index>
void check_maximum_representable_knn_distance(Index& index, const int32_t* query, int32_t max_dist)
{
    for (size_t capacity : {1u, 2u})
    {
        uint32_t                        ids[2]   = {5, 5};
        int32_t                         dists[2] = {-1, -1};
        KNNResultSet<int32_t, uint32_t> knn(capacity);
        knn.init(ids, dists);
        index.findNeighbors(knn, query);
        ASSERT_EQ(knn.size(), 1u);
        EXPECT_EQ(ids[0], 0u);
        EXPECT_EQ(dists[0], max_dist);

        RKNNResultSet<int32_t, uint32_t> rknn(capacity, max_dist);
        rknn.init(ids, dists);
        index.findNeighbors(rknn, query);
        EXPECT_TRUE(rknn.empty());
    }

    std::vector<ResultItem<uint32_t, int32_t>> matches;
    RadiusResultSet<int32_t, uint32_t>         radius(max_dist, matches);
    index.findNeighbors(radius, query);
    EXPECT_TRUE(matches.empty());
}
}  // namespace

TEST(kdtree, maximum_representable_knn_distance)
{
    // The largest representable integer is a valid point distance, not an
    // exclusive radius limit for a kNN result set that still has free slots.
    const int32_t max_dist = std::numeric_limits<int32_t>::max();
    using cloud_t          = PointCloud<int32_t>;
    using metric_t         = L1_Adaptor<int32_t, cloud_t, int32_t, uint32_t>;
    cloud_t cloud;
    cloud.pts.push_back({max_dist, 0, 0});
    const int32_t query[2] = {0, 0};

    KDTreeSingleIndexAdaptor<metric_t, cloud_t, 2, uint32_t> index(2, cloud);
    check_maximum_representable_knn_distance(index, query, max_dist);

    KDTreeSingleIndexDynamicAdaptor<metric_t, cloud_t, 2, uint32_t> dynamic(2, cloud);
    check_maximum_representable_knn_distance(dynamic, query, max_dist);

    KDTreeSingleIndexIncrementalAdaptor<metric_t, cloud_t, 2, uint32_t> incremental(2, cloud);
    incremental.addPoints(0, 0);
    check_maximum_representable_knn_distance(incremental, query, max_dist);
}

TEST(kdtree, rounded_subtree_bound_keeps_closer_point)
{
    // Both points are at the same exact distance from the query, but their
    // float distances differ by a few ulps, and the bound of the subtree that
    // holds the closer one rounds above the farther one.
    PointCloud<float> cloud;
    cloud.pts      = {{0.3f, 0.1f, 0.2f}, {0.3f, 0.2f, 0.1f}};
    using metric_t = L2_Simple_Adaptor<float, PointCloud<float>>;
    KDTreeSingleIndexAdaptor<metric_t, PointCloud<float>, 3> index(
        3, cloud, KDTreeSingleIndexAdaptorParams(1));

    const float    query[3] = {0.25f, 0.35f, 0.35f};
    const metric_t metric(cloud);
    const float    d0 = metric.evalMetric(query, 0, 3);
    const float    d1 = metric.evalMetric(query, 1, 3);

    uint32_t id   = 2;
    float    dist = 0;
    ASSERT_EQ(index.knnSearch(query, 1, &id, &dist), 1u);
    EXPECT_EQ(dist, std::min(d0, d1));

    // The radius is exclusive: only the closer point, if any, is inside it.
    const float                              radius = std::max(d0, d1);
    std::vector<ResultItem<uint32_t, float>> matches;
    EXPECT_EQ(index.radiusSearch(query, radius, matches), d0 == d1 ? 0u : 1u);
    EXPECT_EQ(index.rknnSearch(query, 1, &id, &dist, radius), d0 == d1 ? 0u : 1u);
}

namespace
{
template <typename T>
size_t radius_search_after_repeated_updates()
{
    // On the path to the last point the x bound is updated a dozen times, and
    // each increase is an integer minus 15/32 ulps, so every addition rounds up.
    PointCloud<T> cloud;
    const T       e = std::numeric_limits<T>::epsilon();
    for (int i = 0; i < 13; i++)
    {
        cloud.pts.push_back({(4096 - (1 << (12 - i)) - T(i) * 15 / 32) * e, T(1), T(0)});
    }
    using metric_t = L1_Adaptor<T, PointCloud<T>>;
    KDTreeSingleIndexAdaptor<metric_t, PointCloud<T>, 2> index(
        2, cloud, KDTreeSingleIndexAdaptorParams(1));

    const T                              query[2] = {0, 0};
    std::vector<ResultItem<uint32_t, T>> matches;
    return index.radiusSearch(query, 1 + 4090 * e, matches);
}
}  // namespace

TEST(kdtree, rounding_across_repeated_bound_updates)
{
    // All the points are strictly inside the radius.
    EXPECT_EQ(radius_search_after_repeated_updates<float>(), 13u);
    EXPECT_EQ(radius_search_after_repeated_updates<double>(), 13u);
}

namespace
{
// Stops the search at the second point it receives.
class StopAtSecondPointResultSet
{
   public:
    using DistanceType = double;
    using IndexType    = uint32_t;

    size_t       size() const { return found.size(); }
    bool         full() const { return true; }
    DistanceType worstDist() const { return std::numeric_limits<DistanceType>::max(); }
    void         sort() {}
    bool         addPoint(DistanceType, IndexType index)
    {
        found.push_back(index);
        return found.size() < 2;
    }

    std::vector<IndexType> found;
};
}  // namespace

TEST(kdtree, result_set_stops_search)
{
    // With one point per leaf, the second point is reached through a far child.
    PointCloud<double> cloud;
    for (int i = 0; i < 10; i++)
    {
        cloud.pts.push_back({double(i), 0, 0});
    }
    using metric_t = L2_Simple_Adaptor<double, PointCloud<double>>;
    KDTreeSingleIndexAdaptor<metric_t, PointCloud<double>, 3> index(
        3, cloud, KDTreeSingleIndexAdaptorParams(1));

    const double               query[3] = {4.6, 0, 0};
    StopAtSecondPointResultSet result;
    index.findNeighbors(result, query);
    EXPECT_EQ(result.found.size(), 2u);
}

#ifdef NANOFLANN_FIRST_MATCH
TEST(kdtree, first_match_at_capacity)
{
    // At the midpoint the right leaf (index 1) is visited first.
    PointCloud<double> cloud;
    cloud.pts.push_back({-1, 0, 0});
    cloud.pts.push_back({1, 0, 0});
    using metric_t = L2_Simple_Adaptor<double, PointCloud<double>>;
    KDTreeSingleIndexAdaptor<metric_t, PointCloud<double>, 3> index(
        3, cloud, KDTreeSingleIndexAdaptorParams(1));

    const double query[3] = {0, 0, 0};
    uint32_t     id       = 2;
    double       dist     = 0;
    ASSERT_EQ(index.knnSearch(query, 1, &id, &dist), 1u);
    EXPECT_EQ(id, 0u);
    EXPECT_EQ(dist, 1.0);

    EXPECT_EQ(index.rknnSearch(query, 1, &id, &dist, 1.0), 0u);
    ASSERT_EQ(index.rknnSearch(query, 1, &id, &dist, 2.0), 1u);
    EXPECT_EQ(id, 0u);
}

TEST(kdtree, first_match_rounded_subtree_bound)
{
    // Updating the bound at the split can round it above the distance
    // already found, even though the other point is identical.
    PointCloud<float> cloud;
    cloud.pts      = {{0, 0.5f, 0}, {0, 0.5f, 0}};
    using metric_t = L2_Simple_Adaptor<float, PointCloud<float>>;
    KDTreeSingleIndexAdaptor<metric_t, PointCloud<float>, 2> index(
        2, cloud, KDTreeSingleIndexAdaptorParams(1));
    KDTreeSingleIndexIncrementalAdaptor<metric_t, PointCloud<float>, 2> incremental(2, cloud);
    incremental.addPoints(0, 1);

    // In the second case, adding the full axis contribution again before
    // subtracting the old one would overflow despite a finite distance.
    for (float x : {0.2f, 1.6e19f})
    {
        const float query[2] = {x, -0.9f};
        uint32_t    id       = 2;
        float       dist     = 0;
        ASSERT_EQ(index.knnSearch(query, 1, &id, &dist), 1u);
        EXPECT_EQ(id, 0u);
        ASSERT_EQ(incremental.knnSearch(query, 1, &id, &dist), 1u);
        EXPECT_EQ(id, 0u);
    }
}

TEST(kdtree, first_match_grouped_l2_sum)
{
    // L2 sums four coordinates at a time, while the initial bound adds
    // them one by one. The two results differ by more than a few ulps.
    using points_t = std::vector<std::vector<float>>;
    const points_t                                    points(2, std::vector<float>(32, 0.0f));
    KDTreeVectorOfVectorsAdaptor<points_t, float, 32> tree(32, points, 1);
    std::vector<float>                                query(32, 0.00027f);
    query[0]    = 1.0f;
    size_t id   = 2;
    float  dist = 0;
    ASSERT_EQ(tree.index->knnSearch(query.data(), 1, &id, &dist), 1u);
    EXPECT_EQ(id, 0u);
}

TEST(kdtree, first_match_repeated_bound_updates)
{
    // Inserting without rebalancing makes a chain of nodes along which the bound
    // is updated dozens of times on the same axis, each update rounding upward.
    // Indices 0 and 6 are at the same distance; 6 is found first.
    using cloud_t    = PointCloud<float>;
    const float    e = std::numeric_limits<float>::epsilon();
    const uint32_t n = 87;
    cloud_t        cloud;
    cloud.pts.resize(n);
    for (uint32_t i = 0; i < n; i++)
    {
        cloud.pts[n - 1 - i] = {std::sqrt(float(i / 2) * 0.6f * e), 1.0f, 0.0f};
    }
    cloud.pts[n - 1 - 80].y = std::nextafter(1.0f, 2.0f);

    using metric_t = L2_Simple_Adaptor<float, cloud_t>;
    KDTreeSingleIndexIncrementalAdaptor<metric_t, cloud_t, 2> index(2, cloud);
    index.setInlineRebuild(false);
    for (uint32_t i = 0; i < n; i++)
    {
        index.addPoint(n - 1 - i);
    }
    for (uint32_t i = 0; i < n; i++)
    {
        if (i != 0 && i != 6)
        {
            index.removePoint(i);
        }
    }

    const float query[2] = {0, 0};
    uint32_t    id       = 99;
    float       dist     = 0;
    ASSERT_EQ(index.knnSearch(query, 1, &id, &dist), 1u);
    EXPECT_EQ(id, 0u);
}

TEST(kdtree, first_match_sorted_radius_search)
{
    // Sorted radius results list equal distances by increasing index.
    PointCloud<double> cloud;
    for (int i = 0; i < 200; i++)
    {
        cloud.pts.push_back({double(i % 2), 0, 0});
    }
    using metric_t = L2_Simple_Adaptor<double, PointCloud<double>>;
    KDTreeSingleIndexAdaptor<metric_t, PointCloud<double>, 3> index(
        3, cloud, KDTreeSingleIndexAdaptorParams(4));

    const double                              query[3] = {0.5, 0, 0};
    std::vector<ResultItem<uint32_t, double>> matches;
    ASSERT_EQ(index.radiusSearch(query, 1.0, matches), cloud.pts.size());
    for (size_t i = 1; i < matches.size(); i++)
    {
        EXPECT_EQ(matches[i].second, matches[i - 1].second);
        EXPECT_LT(matches[i - 1].first, matches[i].first);
    }
}
#endif

TEST(kdtree, heavy_ties_vs_bruteforce)
{
    // Coordinates drawn from a handful of integers, so many points lie exactly
    // on the split planes and planeSplit() fills all three of its regions
    // (below, equal to and above the cut value).
    for (uint64_t seed = 0; seed < 20; seed++)
    {
        integral_kd_vs_bruteforce_test<uint8_t, int32_t, L2_Simple_Adaptor, false>(
            2000, 30, 4, seed);
        integral_kd_vs_bruteforce_test<uint8_t, int32_t, L1_Adaptor, true>(2000, 30, 4, seed);
        integral_kd_vs_bruteforce_test<int16_t, float, L2_Simple_Adaptor, false>(3000, 50, 2, seed);
    }
}

TEST(kdtree, unsigned_same_points)
{
    // Degenerate case: every value equals the cut value, so the partition
    // takes only the "equal" branch and must still terminate.
    using cloud_t   = PointCloud<uint8_t>;
    using adaptor_t = L2_Simple_Adaptor<uint8_t, cloud_t, int32_t>;
    using kdtree_t  = KDTreeSingleIndexAdaptor<adaptor_t, cloud_t, 3 /* dim */>;

    cloud_t cloud;
    cloud.pts.resize(16);
    for (auto& p : cloud.pts)
    {
        p.x = 200;
        p.y = 0;
        p.z = 255;
    }

    kdtree_t index(3 /*dim*/, cloud, KDTreeSingleIndexAdaptorParams(4));

    const uint8_t query_pt[3] = {200, 0, 255};
    size_t        ret_index   = 0;
    int32_t       out_dist    = -1;

    nanoflann::KNNResultSet<int32_t> resultSet(1);
    resultSet.init(&ret_index, &out_dist);
    ASSERT_TRUE(index.findNeighbors(resultSet, &query_pt[0]));
    EXPECT_EQ(out_dist, 0);
}

TEST(kdtree, unsigned_incremental_index)
{
    // The incremental index selects its cut axis with the same "widest
    // spread" logic, which has to stay unsigned-safe too.
    using cloud_t   = PointCloud<uint8_t>;
    using adaptor_t = L2_Simple_Adaptor<uint8_t, cloud_t, int32_t>;
    using kdtree_t  = nanoflann::KDTreeSingleIndexIncrementalAdaptor<adaptor_t, cloud_t, 3>;

    cloud_t cloud;
    generateRandomIntegralPointCloud<uint8_t>(cloud, 300, 255, 7);

    kdtree_t index(3 /*dim*/, cloud);
    index.addPoints(0, static_cast<kdtree_t::IndexType>(cloud.pts.size() - 1));

    const uint8_t query_pt[3] = {30, 60, 90};

    size_t  ret_index = 0;
    int32_t out_dist  = -1;

    nanoflann::KNNResultSet<int32_t> resultSet(1);
    resultSet.init(&ret_index, &out_dist);
    ASSERT_TRUE(index.findNeighbors(resultSet, &query_pt[0]));

    int32_t bf_best = std::numeric_limits<int32_t>::max();
    for (const auto& p : cloud.pts)
    {
        const int32_t dx = int32_t(query_pt[0]) - int32_t(p.x);
        const int32_t dy = int32_t(query_pt[1]) - int32_t(p.y);
        const int32_t dz = int32_t(query_pt[2]) - int32_t(p.z);
        bf_best          = std::min(bf_best, dx * dx + dy * dy + dz * dz);
    }

    EXPECT_EQ(out_dist, bf_best);
}
