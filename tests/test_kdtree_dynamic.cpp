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

#include <array>
#include <limits>
#include <sstream>
#include <stdexcept>

#include "test_helpers.h"

TEST(kdtree, L2_dynamic_vs_bruteforce)
{
    srand(static_cast<unsigned int>(time(nullptr)));
    for (int i = 0; i < 10; i++)
    {
        L2_dynamic_vs_bruteforce_test<float>(100);
        L2_dynamic_vs_bruteforce_test<float>(100);
        L2_dynamic_vs_bruteforce_test<float>(100);

        L2_dynamic_vs_bruteforce_test<double>(100);
        L2_dynamic_vs_bruteforce_test<double>(100);
        L2_dynamic_vs_bruteforce_test<double>(100);
    }
}

TEST(kdtree, L2_static_vs_dynamic)
{
    for (int nResults = 0; nResults < 10; nResults++)
    {
        L2_dynamic_sorted_test<float>(100, nResults);
        L2_dynamic_sorted_test<double>(100, nResults);
    }
}

TEST(kdtree, robust_nonempty_tree)
{
    // Try to build a dynamic tree with some initial points
    PointCloud<double> cloud;
    const size_t       max_point_count = 1000;
    generateRandomPointCloud(cloud, max_point_count);

    const double query_pt[3] = {0.5, 0.5, 0.5};

    // construct a kd-tree index:
    typedef KDTreeSingleIndexDynamicAdaptor<
        L2_Simple_Adaptor<double, PointCloud<double>>, PointCloud<double>, 3>
        my_kd_tree_simple_t;

    my_kd_tree_simple_t index1(
        3 /*dim*/, cloud, KDTreeSingleIndexAdaptorParams(10 /* max leaf */), max_point_count);

    // Try a search and expect a neighbor to exist because the dynamic tree was
    // passed a non-empty cloud
    const size_t                    num_results = 1;
    std::vector<size_t>             ret_index(num_results);
    std::vector<double>             out_dist_sqr(num_results);
    nanoflann::KNNResultSet<double> resultSet(num_results);
    resultSet.init(&ret_index[0], &out_dist_sqr[0]);
    bool result = index1.findNeighbors(resultSet, &query_pt[0]);
    EXPECT_EQ(result, true);
}

TEST(kdtree, add_and_remove_points)
{
    PointCloud<double> cloud;
    cloud.pts = {{0.0, 0.0, 0.0}, {0.5, 0.5, 0.5}, {0.7, 0.7, 0.7}};

    typedef KDTreeSingleIndexDynamicAdaptor<
        L2_Simple_Adaptor<double, PointCloud<double>>, PointCloud<double>, 3>
        my_kd_tree_simple_t;

    my_kd_tree_simple_t index(3 /*dim*/, cloud, KDTreeSingleIndexAdaptorParams(10 /* max leaf */));

    const auto query = [&index]() -> size_t
    {
        const double                    query_pt[3] = {0.5, 0.5, 0.5};
        const size_t                    num_results = 1;
        std::vector<size_t>             ret_index(num_results);
        std::vector<double>             out_dist_sqr(num_results);
        nanoflann::KNNResultSet<double> resultSet(num_results);

        resultSet.init(&ret_index[0], &out_dist_sqr[0]);
        index.findNeighbors(resultSet, &query_pt[0]);

        return ret_index[0];
    };

    auto actual = query();
    EXPECT_EQ(actual, static_cast<size_t>(1));

    index.removePoint(1);
    actual = query();
    EXPECT_EQ(actual, static_cast<size_t>(2));

    index.addPoints(1, 1);
    actual = query();
    EXPECT_EQ(actual, static_cast<size_t>(1));

    index.removePoint(1);
    index.removePoint(2);
    actual = query();
    EXPECT_EQ(actual, static_cast<size_t>(0));
}

TEST(kdtree, dynamic_search_methods)
{
    // knnSearch(), rknnSearch() and radiusSearch() agree with the static index
    // over the same live points.
    PointCloud<double> cloud;
    generateRandomPointCloud(cloud, 2000);
    using metric_t  = L2_Simple_Adaptor<double, PointCloud<double>>;
    using dynamic_t = KDTreeSingleIndexDynamicAdaptor<metric_t, PointCloud<double>, 3>;
    using static_t  = KDTreeSingleIndexAdaptor<metric_t, PointCloud<double>, 3>;
    dynamic_t dyn(3, cloud, KDTreeSingleIndexAdaptorParams(10));
    static_t  st(3, cloud, KDTreeSingleIndexAdaptorParams(10));

    const double query[3] = {5.0, 5.0, 5.0};
    const size_t k        = 7;
    uint32_t     idx_d[k];
    uint32_t     idx_s[k];
    double       dist_d[k];
    double       dist_s[k];
    ASSERT_EQ(dyn.knnSearch(query, k, idx_d, dist_d), k);
    ASSERT_EQ(st.knnSearch(query, k, idx_s, dist_s), k);
    for (size_t i = 0; i < k; i++)
    {
        EXPECT_EQ(dist_d[i], dist_s[i]);
    }

    const double radius = dist_s[k / 2];
    const size_t n_s    = st.rknnSearch(query, k, idx_s, dist_s, radius);
    ASSERT_EQ(dyn.rknnSearch(query, k, idx_d, dist_d, radius), n_s);
    for (size_t i = 0; i < n_s; i++)
    {
        EXPECT_EQ(dist_d[i], dist_s[i]);
    }

    std::vector<ResultItem<uint32_t, double>> found_d;
    std::vector<ResultItem<uint32_t, double>> found_s;
    EXPECT_EQ(dyn.radiusSearch(query, 4.0, found_d), st.radiusSearch(query, 4.0, found_s));
    ASSERT_EQ(found_d.size(), found_s.size());
    for (size_t i = 0; i < found_d.size(); i++)
    {
        EXPECT_EQ(found_d[i].second, found_s[i].second);
    }
}

namespace
{
// Accepts the first point found, then stops the search.
class StopAtFirstPointResultSet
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
        return false;
    }

    std::vector<IndexType> found;
};
}  // namespace

TEST(kdtree, dynamic_result_set_stops_search)
{
    // Three points live in two sub-trees: stopping in the first one must not
    // search the other.
    PointCloud<double> cloud;
    cloud.pts       = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}};
    using dynamic_t = KDTreeSingleIndexDynamicAdaptor<
        L2_Simple_Adaptor<double, PointCloud<double>>, PointCloud<double>, 3>;
    dynamic_t index(3, cloud, KDTreeSingleIndexAdaptorParams(10));

    const double              query[3] = {0.0, 0.0, 0.0};
    StopAtFirstPointResultSet result;
    EXPECT_EQ(index.radiusSearchCustomCallback(query, result), 1u);
    EXPECT_EQ(result.found.size(), 1u);
}

// Test that repeated removePoint/addPoints cycles work correctly.
// This exercises the case where the dynamic adaptor's internal pointCount_
// grows beyond kdtree_get_point_count() due to re-adding removed points,
// which must not cause assertion failures in divideTree.
TEST(kdtree, dynamic_repeated_remove_readd)
{
    PointCloud<double> cloud;
    // Create enough points that sub-trees accumulate entries exceeding N
    const size_t N = 20;
    for (size_t i = 0; i < N; i++)
    {
        cloud.pts.push_back({
            static_cast<double>(i),
            static_cast<double>(i * 2),
            static_cast<double>(i * 3),
        });
    }

    typedef KDTreeSingleIndexDynamicAdaptor<
        L2_Simple_Adaptor<double, PointCloud<double>>, PointCloud<double>, 3>
        my_kd_tree_t;

    my_kd_tree_t index(3, cloud, KDTreeSingleIndexAdaptorParams(10));

    // Repeatedly remove and re-add groups of points, simulating the pattern
    // of temporarily excluding points from queries then restoring them.
    for (size_t iteration = 0; iteration < 10; iteration++)
    {
        // Remove a group of points
        for (size_t i = 0; i < N / 2; i++)
        {
            index.removePoint(i);
        }

        // Query while points are removed
        const double                    query_pt[3] = {5.0, 10.0, 15.0};
        std::vector<size_t>             ret_index(1);
        std::vector<double>             out_dist_sqr(1);
        nanoflann::KNNResultSet<double> resultSet(1);
        resultSet.init(&ret_index[0], &out_dist_sqr[0]);
        index.findNeighbors(resultSet, &query_pt[0]);

        // The nearest point should be among the non-removed ones (indices N/2..N-1)
        EXPECT_GE(ret_index[0], N / 2);

        // Re-add the removed points
        for (size_t i = 0; i < N / 2; i++)
        {
            index.addPoints(static_cast<uint32_t>(i), static_cast<uint32_t>(i));
        }

        // Query again - nearest should be index 5 (closest to query point)
        nanoflann::KNNResultSet<double> resultSet2(1);
        resultSet2.init(&ret_index[0], &out_dist_sqr[0]);
        index.findNeighbors(resultSet2, &query_pt[0]);
        EXPECT_EQ(ret_index[0], static_cast<size_t>(5));
    }
}

// Re-adding a previously-removed point must reactivate the existing entry in
// place, not insert a duplicate. Otherwise repeated remove/add cycles make the
// internal index vectors grow without bound and cause the same point index to
// be reported multiple times in radius/knn searches.
TEST(kdtree, dynamic_readd_no_duplicates)
{
    PointCloud<double> cloud;
    const size_t       N = 20;
    for (size_t i = 0; i < N; i++)
    {
        cloud.pts.push_back({
            static_cast<double>(i),
            static_cast<double>(i * 2),
            static_cast<double>(i * 3),
        });
    }

    typedef KDTreeSingleIndexDynamicAdaptor<
        L2_Simple_Adaptor<double, PointCloud<double>>, PointCloud<double>, 3>
        my_kd_tree_t;

    my_kd_tree_t index(3, cloud, KDTreeSingleIndexAdaptorParams(10));

    // Helper: total number of entries physically stored across all sub-trees.
    const auto total_stored_entries = [&index]() -> size_t
    {
        size_t total = 0;
        for (const auto& subtree : index.getAllIndices()) total += subtree.vAcc_.size();
        return total;
    };

    // Right after construction every point is stored exactly once.
    EXPECT_EQ(total_stored_entries(), N);

    // Repeatedly remove and re-add the same group of points.
    for (size_t iteration = 0; iteration < 10; iteration++)
    {
        for (size_t i = 0; i < N / 2; i++) index.removePoint(i);
        for (size_t i = 0; i < N / 2; i++)
            index.addPoints(static_cast<uint32_t>(i), static_cast<uint32_t>(i));
    }

    // The number of stored entries must not have grown: re-adding a removed
    // point reuses its slot rather than appending a duplicate.
    EXPECT_EQ(total_stored_entries(), N);

    // A radius search large enough to cover every point must return each point
    // index exactly once (no duplicates).
    const double                                       query_pt[3] = {0.0, 0.0, 0.0};
    std::vector<nanoflann::ResultItem<size_t, double>> matches;
    nanoflann::RadiusResultSet<double, size_t>         resultSet(1e30, matches);
    index.findNeighbors(resultSet, &query_pt[0]);

    EXPECT_EQ(matches.size(), N);
    std::set<size_t> unique_indices;
    for (const auto& m : matches) unique_indices.insert(m.first);
    EXPECT_EQ(unique_indices.size(), N);
}

namespace
{
using dyn_cloud_t = PointCloud<double>;
using dyn_index_t =
    KDTreeSingleIndexDynamicAdaptor<L2_Simple_Adaptor<double, dyn_cloud_t>, dyn_cloud_t, 3>;

dyn_cloud_t::Point random_dyn_point(std::mt19937& rng)
{
    std::uniform_real_distribution<double> coord(-10.0, 10.0);
    dyn_cloud_t::Point                     p;
    p.x = coord(rng);
    p.y = coord(rng);
    p.z = coord(rng);
    return p;
}

// Number of entries physically stored across all the sub-trees.
size_t stored_entries(const dyn_index_t& index)
{
    size_t total = 0;
    for (const auto& subtree : index.getAllIndices())
    {
        total += subtree.vAcc_.size();
    }
    return total;
}

// Checks kNN and radius searches against brute force over the live points.
void check_dynamic_vs_bruteforce(
    const dyn_cloud_t& cloud, const dyn_index_t& index, const std::set<uint32_t>& live,
    const double* query)
{
    const L2_Simple_Adaptor<double, dyn_cloud_t> metric(cloud);

    std::vector<std::pair<double, uint32_t>> expected;
    for (const uint32_t i : live)
    {
        expected.emplace_back(metric.evalMetric(query, i, 3), i);
    }
    std::sort(expected.begin(), expected.end());

    const size_t                   k = 5;
    std::vector<uint32_t>          idx(k);
    std::vector<double>            dist(k);
    KNNResultSet<double, uint32_t> knn(k);
    knn.init(idx.data(), dist.data());
    index.findNeighbors(knn, query);
    ASSERT_EQ(knn.size(), std::min(k, expected.size()));
    for (size_t i = 0; i < knn.size(); i++)
    {
        EXPECT_EQ(dist[i], expected[i].first);
        EXPECT_EQ(live.count(idx[i]), 1u);
        EXPECT_EQ(metric.evalMetric(query, idx[i], 3), dist[i]);
    }

    // Each point within the radius must be found, and only once.
    const double                              radius = expected[expected.size() / 3].first;
    std::vector<ResultItem<uint32_t, double>> matches;
    RadiusResultSet<double, uint32_t>         within(radius, matches);
    index.findNeighbors(within, query);
    std::vector<uint32_t> found;
    for (const auto& m : matches)
    {
        found.push_back(m.first);
    }
    std::vector<uint32_t> expected_found;
    for (const auto& e : expected)
    {
        if (e.first < radius)
        {
            expected_found.push_back(e.second);
        }
    }
    std::sort(found.begin(), found.end());
    std::sort(expected_found.begin(), expected_found.end());
    EXPECT_EQ(found, expected_found);
}
}  // namespace

// A slot can be recycled for another point: remove it, overwrite its
// coordinates, and add it again. The sub-tree that holds it was split for the
// old coordinates, so it must not be reused as is.
TEST(kdtree, dynamic_readd_moved_point)
{
    for (const bool overwrite_before_removing : {false, true})
    {
        dyn_cloud_t cloud;
        cloud.pts = {{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}};
        dyn_index_t index(3, cloud, KDTreeSingleIndexAdaptorParams(1 /* max leaf */));

        if (overwrite_before_removing)
        {
            cloud.pts[0].x = 40.0;
            index.removePoint(0);
        }
        else
        {
            index.removePoint(0);
            cloud.pts[0].x = 40.0;
        }
        index.addPoints(0, 0);

        const double                   query[3] = {40.0, 0.0, 0.0};
        uint32_t                       idx      = 0;
        double                         dist     = 0;
        KNNResultSet<double, uint32_t> knn(1);
        knn.init(&idx, &dist);
        ASSERT_TRUE(index.findNeighbors(knn, query));
        EXPECT_EQ(idx, 0u);
        EXPECT_EQ(dist, 0.0);
        EXPECT_EQ(stored_entries(index), 2u);
    }
}

// The point moves out of the bounding box of its sub-tree, but stays on the same
// side of all the split planes.
TEST(kdtree, dynamic_readd_point_moved_out_of_bbox)
{
    dyn_cloud_t cloud;
    cloud.pts = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 10.0, 0.0}, {1.0, 10.0, 0.0}};
    dyn_index_t index(3, cloud, KDTreeSingleIndexAdaptorParams(1 /* max leaf */));

    index.removePoint(3);
    cloud.pts[3].x = 100.0;
    index.addPoints(3, 3);

    const double query[3] = {100.0, 4.9, 0.0};
    check_dynamic_vs_bruteforce(cloud, index, {0, 1, 2, 3}, query);
}

// The index grows if it gets more points than initially expected.
TEST(kdtree, dynamic_more_points_than_expected)
{
    for (const size_t expected_points : {0, 1, 4, 100})
    {
        std::mt19937       rng(1);
        dyn_cloud_t        cloud;
        std::set<uint32_t> live;
        for (uint32_t i = 0; i < 20; i++)
        {
            cloud.pts.push_back(random_dyn_point(rng));
            live.insert(i);
        }
        dyn_index_t index(3, cloud, KDTreeSingleIndexAdaptorParams(2), expected_points);

        for (uint32_t i = 20; i < 300; i++)
        {
            cloud.pts.push_back(random_dyn_point(rng));
            index.addPoints(i, i);
            live.insert(i);
            if (i % 3 == 0)
            {
                index.removePoint(i / 2);
                live.erase(i / 2);
            }
            const dyn_cloud_t::Point q        = random_dyn_point(rng);
            const double             query[3] = {q.x, q.y, q.z};
            check_dynamic_vs_bruteforce(cloud, index, live, query);
        }
    }
}

// Recycles slots at random, also while the sub-trees holding the removed points
// are merged and rebuilt with whatever coordinates the free slots have then.
TEST(kdtree, dynamic_recycled_slots_vs_bruteforce)
{
    for (const size_t leaf_size : {1, 4, 10})
    {
        std::mt19937       rng(static_cast<unsigned int>(leaf_size));
        dyn_cloud_t        cloud;
        dyn_index_t        index(3, cloud, KDTreeSingleIndexAdaptorParams(leaf_size));
        std::set<uint32_t> live;

        const auto grow = [&](const size_t count)
        {
            const uint32_t first = static_cast<uint32_t>(cloud.pts.size());
            for (size_t i = 0; i < count; i++)
            {
                live.insert(static_cast<uint32_t>(cloud.pts.size()));
                cloud.pts.push_back(random_dyn_point(rng));
            }
            index.addPoints(first, static_cast<uint32_t>(cloud.pts.size() - 1));
        };
        const auto check = [&]()
        {
            const dyn_cloud_t::Point p        = random_dyn_point(rng);
            const double             query[3] = {p.x, p.y, p.z};
            check_dynamic_vs_bruteforce(cloud, index, live, query);
        };

        grow(100);
        for (int iteration = 0; iteration < 150; iteration++)
        {
            const uint32_t first = static_cast<uint32_t>(rng() % cloud.pts.size());
            const uint32_t last  = std::min(first + 3, static_cast<uint32_t>(cloud.pts.size() - 1));
            const auto     overwrite = [&]()
            {
                for (uint32_t i = first; i <= last; i++)
                {
                    cloud.pts[i] = random_dyn_point(rng);
                }
            };

            for (uint32_t i = first; i <= last; i++)
            {
                index.removePoint(i);
                live.erase(i);
            }
            overwrite();
            if (iteration % 3 == 0)
            {
                grow(1 + rng() % 5);
                overwrite();
            }
            check();

            index.addPoints(first, last);
            for (uint32_t i = first; i <= last; i++)
            {
                live.insert(i);
            }
            check();
            ASSERT_EQ(stored_entries(index), cloud.pts.size());
        }
    }
}

// Adding an index that is already active must not store it twice, and must
// refresh its position if the point moved.
TEST(kdtree, dynamic_add_active_point)
{
    std::mt19937       rng(1);
    dyn_cloud_t        cloud;
    dyn_index_t        index(3, cloud, KDTreeSingleIndexAdaptorParams(4));
    std::set<uint32_t> live;
    for (uint32_t i = 0; i < 101; i++)
    {
        cloud.pts.push_back(random_dyn_point(rng));
        live.insert(i);
    }
    // Consecutive chunks share one index.
    for (uint32_t i = 0; i < 100; i += 10)
    {
        index.addPoints(i, i + 10);
    }
    EXPECT_EQ(stored_entries(index), cloud.pts.size());

    const double query[3] = {1.0, 2.0, 3.0};
    check_dynamic_vs_bruteforce(cloud, index, live, query);

    // Points on a chunk boundary can be removed and recycled as any other.
    for (uint32_t i = 10; i < 100; i += 10)
    {
        index.removePoint(i);
        live.erase(i);
    }
    check_dynamic_vs_bruteforce(cloud, index, live, query);
    for (uint32_t i = 10; i < 100; i += 10)
    {
        cloud.pts[i] = random_dyn_point(rng);
        index.addPoints(i, i);
        live.insert(i);
        check_dynamic_vs_bruteforce(cloud, index, live, query);
    }

    for (uint32_t i = 0; i < 101; i++)
    {
        cloud.pts[i] = random_dyn_point(rng);
    }
    index.addPoints(0, 100);
    check_dynamic_vs_bruteforce(cloud, index, live, query);
    EXPECT_EQ(stored_entries(index), cloud.pts.size());
}

// Points can be added in any order, not only from index 0 onward.
TEST(kdtree, dynamic_add_points_in_any_order)
{
    std::mt19937 rng(1);
    dyn_cloud_t  cloud;
    dyn_index_t  index(3, cloud, KDTreeSingleIndexAdaptorParams(4));
    for (size_t i = 0; i < 60; i++)
    {
        cloud.pts.push_back(random_dyn_point(rng));
    }
    const double       query[3] = {1.0, 2.0, 3.0};
    std::set<uint32_t> live;
    for (const uint32_t first : {40, 0, 20})
    {
        index.addPoints(first, first + 19);
        for (uint32_t i = first; i < first + 20; i++)
        {
            live.insert(i);
        }
        check_dynamic_vs_bruteforce(cloud, index, live, query);

        index.removePoint(first + 5);
        live.erase(first + 5);
        check_dynamic_vs_bruteforce(cloud, index, live, query);
    }
    // Removing an index out of the dataset does nothing.
    index.removePoint(1000);
    check_dynamic_vs_bruteforce(cloud, index, live, query);
}

// A point that did not move is well placed, also if it lies on a split plane, so
// adding it again does not rebuild its sub-tree.
TEST(kdtree, dynamic_well_placed_points)
{
    std::mt19937 rng(1);
    dyn_cloud_t  cloud;
    for (size_t i = 0; i < 500; i++)
    {
        const double x = static_cast<double>(rng() % 4);
        const double y = static_cast<double>(rng() % 4);
        const double z = static_cast<double>(rng() % 4);
        cloud.pts.push_back({x, y, z});
    }
    const dyn_index_t index(3, cloud, KDTreeSingleIndexAdaptorParams(2));
    for (const auto& subtree : index.getAllIndices())
    {
        for (const uint32_t i : subtree.vAcc_)
        {
            size_t leaves_visited = 0;
            EXPECT_TRUE(subtree.isWellPlaced(i, leaves_visited));
        }
    }

    // Out of the bounding box of its tree:
    const auto& largest = index.getAllIndices()[8];
    ASSERT_EQ(largest.vAcc_.size(), 256u);
    const uint32_t moved  = largest.vAcc_[0];
    cloud.pts[moved].y    = 5.0;
    size_t leaves_visited = 0;
    EXPECT_FALSE(largest.isWellPlaced(moved, leaves_visited));
}

namespace
{
// Counts how many coordinates the index reads, and optionally fails to read them.
struct CountingCloud
{
    std::vector<std::array<double, 2>> pts;
    mutable size_t                     reads     = 0;
    size_t                             max_reads = std::numeric_limits<size_t>::max();

    size_t kdtree_get_point_count() const { return pts.size(); }
    double kdtree_get_pt(const size_t idx, const size_t dim) const
    {
        if (reads++ >= max_reads)
        {
            throw std::runtime_error("Cannot read the point");
        }
        return pts[idx][dim];
    }
    template <class BBOX>
    bool kdtree_get_bbox(BBOX&) const
    {
        return false;
    }
};
}  // namespace

// Adding again a point that did not move must not rebuild its sub-tree.
TEST(kdtree, dynamic_readd_unmoved_point_is_cheap)
{
    std::mt19937                           rng(1);
    std::uniform_real_distribution<double> coord(-10.0, 10.0);
    CountingCloud                          cloud;
    for (size_t i = 0; i < (1 << 12); i++)
    {
        const double x = coord(rng);
        const double y = coord(rng);
        cloud.pts.push_back({{x, y}});
    }
    using index_t =
        KDTreeSingleIndexDynamicAdaptor<L2_Simple_Adaptor<double, CountingCloud>, CountingCloud, 2>;
    index_t index(2, cloud, KDTreeSingleIndexAdaptorParams(10));

    cloud.reads = 0;
    for (uint32_t i = 0; i < 100; i++)
    {
        index.removePoint(i);
        index.addPoints(i, i);
    }
    // On average, less reads per point than a small fraction of the tree.
    EXPECT_LT(cloud.reads, 100 * cloud.pts.size() / 50);
}

// Equal points may be in any leaf. Adding many of them again must not search the
// whole tree for each one.
TEST(kdtree, dynamic_readd_equal_points)
{
    CountingCloud cloud;
    cloud.pts.assign(1 << 12, {{1.0, 2.0}});
    const uint32_t last = static_cast<uint32_t>(cloud.pts.size() - 1);

    using index_t =
        KDTreeSingleIndexDynamicAdaptor<L2_Simple_Adaptor<double, CountingCloud>, CountingCloud, 2>;
    index_t      index(2, cloud, KDTreeSingleIndexAdaptorParams(1));
    const size_t build_reads = cloud.reads;

    for (uint32_t i = 0; i <= last; i++)
    {
        index.removePoint(i);
    }
    cloud.reads = 0;
    index.addPoints(0, last);
    EXPECT_LT(cloud.reads, 2 * build_reads);

    const double                              query[2] = {1.0, 2.0};
    std::vector<ResultItem<uint32_t, double>> matches;
    RadiusResultSet<double, uint32_t>         within(1.0, matches);
    index.findNeighbors(within, query);
    EXPECT_EQ(matches.size(), cloud.pts.size());
}

// Checking the points of one sub-tree must not cause the rebuild of others.
TEST(kdtree, dynamic_readd_unmoved_points_of_several_subtrees)
{
    std::mt19937                           rng(1);
    std::uniform_real_distribution<double> coord(-10.0, 10.0);
    CountingCloud                          cloud;
    const uint32_t                         large = 1 << 10;  // points in one sub-tree
    const uint32_t                         small = 1 << 4;  // points in another one
    for (uint32_t i = 0; i < large + small; i++)
    {
        const double x = coord(rng);
        const double y = coord(rng);
        cloud.pts.push_back({{x, y}});
    }
    using index_t =
        KDTreeSingleIndexDynamicAdaptor<L2_Simple_Adaptor<double, CountingCloud>, CountingCloud, 2>;
    index_t index(2, cloud, KDTreeSingleIndexAdaptorParams(1));

    cloud.reads = 0;
    index.addPoints(0, large - 1);
    index.addPoints(large, large + small - 1);
    const size_t separate_reads = cloud.reads;

    cloud.reads = 0;
    index.addPoints(0, large + small - 1);
    EXPECT_EQ(cloud.reads, separate_reads);
}

namespace
{
using counting_index_t =
    KDTreeSingleIndexDynamicAdaptor<L2_Simple_Adaptor<double, CountingCloud>, CountingCloud, 2>;

void check_points_are_found(
    const CountingCloud& cloud, const counting_index_t& index, const uint32_t first)
{
    for (uint32_t i = first; i < cloud.pts.size(); i++)
    {
        uint32_t                       idx  = 0;
        double                         dist = -1.0;
        KNNResultSet<double, uint32_t> knn(1);
        knn.init(&idx, &dist);
        index.findNeighbors(knn, cloud.pts[i].data());
        EXPECT_EQ(idx, i);
        EXPECT_EQ(dist, 0.0);
    }
}
}  // namespace

// Adds one point (a new one, or one that moved), failing at each of the reads of
// the dataset. The next call must recover all the other points, even if it does
// not involve them, and adding the same point again must work.
TEST(kdtree, dynamic_add_points_after_failure)
{
    for (const bool moved : {false, true})
    {
        const uint32_t added    = moved ? 0 : 7;
        size_t         failures = 0;
        for (bool failed = true; failed; failures += failed)
        {
            SCOPED_TRACE(testing::Message() << "moved=" << moved << " reads=" << failures);
            CountingCloud cloud;
            for (int i = 0; i < (moved ? 8 : 7); i++)
            {
                cloud.pts.push_back({{10.0 * i, 0.0}});
            }
            counting_index_t index(2, cloud, KDTreeSingleIndexAdaptorParams(1));
            if (moved)
            {
                index.removePoint(added);
                cloud.pts[added] = {{75.0, 0.0}};
            }
            else
            {
                cloud.pts.push_back({{75.0, 0.0}});
            }

            cloud.reads     = 0;
            cloud.max_reads = failures;
            failed          = false;
            try
            {
                index.addPoints(added, added);
            }
            catch (const std::runtime_error&)
            {
                failed = true;
            }
            cloud.max_reads = std::numeric_limits<size_t>::max();

            cloud.pts.push_back({{200.0, 0.0}});
            index.addPoints(8, 8);
            check_points_are_found(cloud, index, moved ? 1 : 0);

            index.addPoints(added, added);
            check_points_are_found(cloud, index, 0);
        }
        EXPECT_GT(failures, 10u);
    }
}

TEST(kdtree, dynamic_add_empty_range)
{
    dyn_cloud_t cloud;
    cloud.pts     = {{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {20.0, 0.0, 0.0}};
    using index_t = KDTreeSingleIndexDynamicAdaptor<
        L2_Simple_Adaptor<double, dyn_cloud_t>, dyn_cloud_t, 3, int /* signed index */>;
    index_t index(3, cloud, KDTreeSingleIndexAdaptorParams(1));

    index.addPoints(0, -1);
    index.addPoints(2, 1);
    index.removePoint(2);

    const double              query[3] = {19.0, 0.0, 0.0};
    int                       idx      = -1;
    double                    dist     = 0;
    KNNResultSet<double, int> knn(1);
    knn.init(&idx, &dist);
    ASSERT_TRUE(index.findNeighbors(knn, query));
    EXPECT_EQ(idx, 1);
}

// Regression test: saveIndex/loadIndex for an empty dataset.
// saveIndex conditionally skips save_tree when root_node_==nullptr, but
// loadIndex used to call load_tree unconditionally, reading past EOF on the
// stream (setting its failbit) and leaving root_node_ as a non-null pointer to
// garbage memory.
TEST(kdtree, saveload_empty_index)
{
    using num_t    = double;
    using cloud_t  = PointCloud<num_t>;
    using kdtree_t = KDTreeSingleIndexAdaptor<L2_Simple_Adaptor<num_t, cloud_t>, cloud_t, 3>;

    cloud_t emptyCloud;  // 0 points

    std::stringstream ss(std::ios::in | std::ios::out | std::ios::binary);
    {
        const kdtree_t index(3, emptyCloud, KDTreeSingleIndexAdaptorParams(10));
        index.saveIndex(ss);
    }

    {
        kdtree_t index(
            3, emptyCloud,
            KDTreeSingleIndexAdaptorParams(
                10, KDTreeSingleIndexAdaptorFlags::SkipInitialBuildIndex));
        index.loadIndex(ss);

        // Bug: load_tree always ran even for empty indices, reading sizeof(Node)
        // bytes past EOF and setting the stream's failbit.
        EXPECT_FALSE(ss.fail());

        num_t                          query_pt[3] = {0.5, 0.5, 0.5};
        nanoflann::KNNResultSet<num_t> resultSet(1);
        size_t                         ret_index;
        num_t                          out_dist_sqr;
        resultSet.init(&ret_index, &out_dist_sqr);
        EXPECT_FALSE(index.findNeighbors(resultSet, query_pt));
    }
}

// Verify that a non-empty index produces identical search results after a
// save/load round-trip.
TEST(kdtree, saveload_nonempty_index)
{
    srand(42);

    using num_t    = double;
    using cloud_t  = PointCloud<num_t>;
    using kdtree_t = KDTreeSingleIndexAdaptor<L2_Simple_Adaptor<num_t, cloud_t>, cloud_t, 3>;

    cloud_t cloud;
    generateRandomPointCloud(cloud, 10000);

    const num_t query_pt[3] = {0.5, 0.5, 0.5};
    size_t      expected_idx;
    num_t       expected_dist;

    std::stringstream ss(std::ios::in | std::ios::out | std::ios::binary);
    {
        kdtree_t                       index(3, cloud, KDTreeSingleIndexAdaptorParams(10));
        nanoflann::KNNResultSet<num_t> rs(1);
        rs.init(&expected_idx, &expected_dist);
        index.findNeighbors(rs, query_pt);
        index.saveIndex(ss);
    }

    {
        kdtree_t index(
            3, cloud,
            KDTreeSingleIndexAdaptorParams(
                10, KDTreeSingleIndexAdaptorFlags::SkipInitialBuildIndex));
        index.loadIndex(ss);

        size_t                         loaded_idx;
        num_t                          loaded_dist;
        nanoflann::KNNResultSet<num_t> rs(1);
        rs.init(&loaded_idx, &loaded_dist);
        index.findNeighbors(rs, query_pt);

        EXPECT_EQ(loaded_idx, expected_idx);
        EXPECT_NEAR(loaded_dist, expected_dist, 1e-10);
    }
}

// Regression test: a truncated/corrupt stream whose stored vector size passes
// the header check must throw rather than trigger an unbounded resize() (which
// could attempt a multi-GB allocation / bad_alloc). See load_value(vector).
TEST(kdtree, loadindex_corrupt_vector_size_throws)
{
    srand(42);

    using num_t    = double;
    using cloud_t  = PointCloud<num_t>;
    using kdtree_t = KDTreeSingleIndexAdaptor<L2_Simple_Adaptor<num_t, cloud_t>, cloud_t, 3>;

    cloud_t cloud;
    generateRandomPointCloud(cloud, 1000);

    std::string blob;
    {
        std::stringstream ss(std::ios::in | std::ios::out | std::ios::binary);
        kdtree_t          index(3, cloud, KDTreeSingleIndexAdaptorParams(10));
        index.saveIndex(ss);
        blob = ss.str();
    }

    // Truncate the serialized index to half its length: the header still parses,
    // but a vector size read later now claims more elements than bytes remain.
    ASSERT_GT(blob.size(), 64u);
    blob.resize(blob.size() / 2);

    std::stringstream ss(blob, std::ios::in | std::ios::out | std::ios::binary);
    kdtree_t          index(
                 3, cloud,
                 KDTreeSingleIndexAdaptorParams(10, KDTreeSingleIndexAdaptorFlags::SkipInitialBuildIndex));
    EXPECT_ANY_THROW(index.loadIndex(ss));
}

// Regression test: saveIndex/loadIndex on KDTreeSingleIndexDynamicAdaptor_ used
// to recurse infinitely because the 1-arg method name-hid Base::saveIndex and
// called itself instead of Base::saveIndex(*this, stream).
TEST(kdtree, dynamic_saveload_roundtrip)
{
    srand(42);

    using num_t    = double;
    using cloud_t  = PointCloud<num_t>;
    using dist_t   = nanoflann::L2_Simple_Adaptor<num_t, cloud_t>;
    using subidx_t = KDTreeSingleIndexDynamicAdaptor_<dist_t, cloud_t, 3>;

    cloud_t cloud;
    generateRandomPointCloud(cloud, 200);

    // Build a sub-tree directly with all points assigned to tree slot 0.
    std::vector<int> treeIndex(cloud.pts.size(), 0);
    subidx_t         orig(3, cloud, treeIndex);
    for (size_t i = 0; i < cloud.pts.size(); ++i)
    {
        orig.vAcc_.push_back(static_cast<uint32_t>(i));
    }
    orig.buildIndex();

    const num_t query_pt[3] = {0.5, 0.5, 0.5};

    size_t                         expected_idx;
    num_t                          expected_dist;
    nanoflann::KNNResultSet<num_t> rs_orig(1);
    rs_orig.init(&expected_idx, &expected_dist);
    orig.findNeighbors(rs_orig, query_pt, nanoflann::SearchParameters());

    // Save the sub-tree index.
    std::stringstream ss(std::ios::in | std::ios::out | std::ios::binary);
    orig.saveIndex(ss);
    EXPECT_FALSE(ss.fail());

    // Load into a fresh sub-tree and verify the search result matches.
    subidx_t loaded(3, cloud, treeIndex);
    loaded.loadIndex(ss);
    EXPECT_FALSE(ss.fail());

    size_t                         loaded_idx;
    num_t                          loaded_dist;
    nanoflann::KNNResultSet<num_t> rs_loaded(1);
    rs_loaded.init(&loaded_idx, &loaded_dist);
    loaded.findNeighbors(rs_loaded, query_pt, nanoflann::SearchParameters());

    EXPECT_EQ(loaded_idx, expected_idx);
    EXPECT_NEAR(loaded_dist, expected_dist, 1e-10);
}

// loadIndex() must throw when the stream does not start with the nanoflann magic.
TEST(kdtree, saveload_bad_magic)
{
    using num_t    = double;
    using cloud_t  = PointCloud<num_t>;
    using kdtree_t = KDTreeSingleIndexAdaptor<L2_Simple_Adaptor<num_t, cloud_t>, cloud_t, 3>;

    cloud_t cloud;
    generateRandomPointCloud(cloud, 100);

    std::stringstream ss(std::ios::in | std::ios::out | std::ios::binary);
    {
        kdtree_t index(3, cloud, KDTreeSingleIndexAdaptorParams(10));
        index.saveIndex(ss);
    }

    // Overwrite the first four bytes (magic) with garbage.
    ss.seekp(0);
    const uint32_t bad_magic = 0xDEADBEEF;
    ss.write(reinterpret_cast<const char*>(&bad_magic), sizeof(bad_magic));
    ss.seekg(0);

    kdtree_t index(
        3, cloud,
        KDTreeSingleIndexAdaptorParams(10, KDTreeSingleIndexAdaptorFlags::SkipInitialBuildIndex));
    EXPECT_THROW(index.loadIndex(ss), std::runtime_error);
}

// loadIndex() must throw when the nanoflann version in the file differs.
TEST(kdtree, saveload_version_mismatch)
{
    using num_t    = double;
    using cloud_t  = PointCloud<num_t>;
    using kdtree_t = KDTreeSingleIndexAdaptor<L2_Simple_Adaptor<num_t, cloud_t>, cloud_t, 3>;

    cloud_t cloud;
    generateRandomPointCloud(cloud, 100);

    std::stringstream ss(std::ios::in | std::ios::out | std::ios::binary);
    {
        kdtree_t index(3, cloud, KDTreeSingleIndexAdaptorParams(10));
        index.saveIndex(ss);
    }

    // Overwrite the version field (bytes 4-7) with a fake version.
    ss.seekp(4);
    const uint32_t bad_version = 0x000;
    ss.write(reinterpret_cast<const char*>(&bad_version), sizeof(bad_version));
    ss.seekg(0);

    kdtree_t index(
        3, cloud,
        KDTreeSingleIndexAdaptorParams(10, KDTreeSingleIndexAdaptorFlags::SkipInitialBuildIndex));
    EXPECT_THROW(index.loadIndex(ss), std::runtime_error);
}

namespace
{
template <typename T>
struct DynamicBoxCloud
{
    std::vector<std::vector<T>> pts;

    size_t kdtree_get_point_count() const { return pts.size(); }
    T      kdtree_get_pt(size_t idx, size_t dim) const { return pts[idx][dim]; }
    template <class BBOX>
    bool kdtree_get_bbox(BBOX&) const
    {
        return false;
    }
};

template <typename I>
void resizeDynamicBox(std::vector<I>& box, size_t dims, const I& value)
{
    box.assign(dims, value);
}

template <typename I, size_t N>
void resizeDynamicBox(std::array<I, N>& box, size_t, const I& value)
{
    box.fill(value);
}

template <typename Tree, typename T>
typename Tree::BoundingBox makeDynamicBox(
    size_t dims, const std::vector<T>& lo, const std::vector<T>& hi)
{
    typename Tree::BoundingBox box{};
    typename Tree::Interval    interval;
    interval.low  = lo[0];
    interval.high = hi[0];
    resizeDynamicBox(box, dims, interval);
    for (size_t d = 0; d < dims; ++d)
    {
        box[d].low  = lo[d];
        box[d].high = hi[d];
    }
    return box;
}

template <typename Tree, typename Cloud, typename Index>
std::vector<Index> checkDynamicBox(
    const Tree& tree, const Cloud& cloud, const std::vector<bool>& live,
    const typename Tree::BoundingBox& box, size_t dims)
{
    std::vector<Index>             got;
    nanoflann::BoxResultSet<Index> result(got);
    const size_t                   n = tree.findWithinBox(result, box);
    std::vector<Index>             expected;
    for (size_t i = 0; i < live.size(); ++i)
    {
        if (!live[i]) continue;
        bool inside = true;
        for (size_t d = 0; d < dims; ++d)
        {
            const auto v = cloud.kdtree_get_pt(i, d);
            if (v < box[d].low || v > box[d].high) inside = false;
        }
        if (inside) expected.push_back(static_cast<Index>(i));
    }
    std::sort(got.begin(), got.end());
    EXPECT_EQ(n, expected.size());
    EXPECT_EQ(got, expected);
    return got;
}

template <typename Index>
struct LimitedDynamicBoxResult
{
    std::vector<Index> indices;
    size_t             limit = 0;
    size_t             calls = 0;

    bool addPoint(int, Index idx)
    {
        ++calls;
        if (indices.size() < limit) indices.push_back(idx);
        return indices.size() < limit;
    }
    size_t size() const { return indices.size(); }
};

template <typename T, int DIM, typename Index>
void dynamicBoxRandomTest(int dims)
{
    using Cloud  = DynamicBoxCloud<T>;
    using Metric = L2_Simple_Adaptor<T, Cloud>;
    using Tree   = KDTreeSingleIndexDynamicAdaptor<Metric, Cloud, DIM, Index>;

    Cloud             cloud;
    std::vector<bool> live;
    const size_t      dim = static_cast<size_t>(dims);
    Tree              tree(dims, cloud, KDTreeSingleIndexAdaptorParams(4), 2);
    std::mt19937      rng(1234);
    const auto coord = [&rng]() -> T { return static_cast<T>(static_cast<int>(rng() % 21) - 10); };
    const std::vector<T> allLo(dim, static_cast<T>(-100));
    const std::vector<T> allHi(dim, static_cast<T>(100));
    const auto           all = makeDynamicBox<Tree>(dim, allLo, allHi);

    // A new, empty index.
    checkDynamicBox<Tree, Cloud, Index>(tree, cloud, live, all, dim);

    for (int step = 0; step < 180; ++step)
    {
        const unsigned action = step < 5 ? 0u : static_cast<unsigned>(rng() % 10);
        if (action < 5)
        {
            std::vector<T> p(dim);
            for (size_t d = 0; d < dim; ++d) p[d] = coord();
            cloud.pts.push_back(p);
            live.push_back(true);
            const Index i = static_cast<Index>(cloud.pts.size() - 1);
            tree.addPoints(i, i);
        }
        else if (action < 8)
        {
            const size_t i = rng() % cloud.pts.size();
            tree.removePoint(i);
            live[i] = false;
        }
        else
        {
            // Re-add a point, possibly at different coordinates.
            const size_t i = rng() % cloud.pts.size();
            if (action == 9)
                for (size_t d = 0; d < dim; ++d) cloud.pts[i][d] = coord();
            tree.addPoints(static_cast<Index>(i), static_cast<Index>(i));
            live[i] = true;
        }

        checkDynamicBox<Tree, Cloud, Index>(tree, cloud, live, all, dim);

        std::vector<T> lo(dim), hi(dim);
        for (size_t d = 0; d < dim; ++d)
        {
            lo[d] = coord();
            hi[d] = coord();
            if (lo[d] > hi[d]) std::swap(lo[d], hi[d]);
        }
        checkDynamicBox<Tree, Cloud, Index>(
            tree, cloud, live, makeDynamicBox<Tree>(dim, lo, hi), dim);
    }

    // Degenerate box around one existing point, inverted box, and disjoint box.
    checkDynamicBox<Tree, Cloud, Index>(
        tree, cloud, live, makeDynamicBox<Tree>(dim, cloud.pts[3], cloud.pts[3]), dim);
    EXPECT_TRUE((checkDynamicBox<Tree, Cloud, Index>(
                     tree, cloud, live, makeDynamicBox<Tree>(dim, allHi, allLo), dim)
                     .empty()));
    const std::vector<T> farLo(dim, static_cast<T>(50));
    EXPECT_TRUE((checkDynamicBox<Tree, Cloud, Index>(
                     tree, cloud, live, makeDynamicBox<Tree>(dim, farLo, allHi), dim)
                     .empty()));

    const std::vector<Index> expected =
        checkDynamicBox<Tree, Cloud, Index>(tree, cloud, live, all, dim);

    // Early termination must apply across all sub-trees.
    for (size_t limit = 0; limit <= 6; ++limit)
    {
        LimitedDynamicBoxResult<Index> limited;
        limited.limit = limit;
        EXPECT_EQ(tree.findWithinBox(limited, all), limit);
        EXPECT_EQ(limited.calls, limit == 0 ? size_t(1) : limit);
        for (size_t k = 0; k < limited.indices.size(); ++k)
            EXPECT_TRUE(std::binary_search(expected.begin(), expected.end(), limited.indices[k]));
    }

    // A custom result set may already contain results.
    {
        LimitedDynamicBoxResult<Index> accumulated;
        accumulated.limit = 10000;
        accumulated.indices.push_back(static_cast<Index>(999));
        EXPECT_EQ(tree.findWithinBox(accumulated, all), expected.size() + 1);
        EXPECT_EQ(accumulated.indices.front(), static_cast<Index>(999));
    }

    for (size_t i = 0; i < cloud.pts.size(); ++i)
    {
        tree.removePoint(i);
        live[i] = false;
    }
    EXPECT_TRUE((checkDynamicBox<Tree, Cloud, Index>(tree, cloud, live, all, dim).empty()));
    tree.addPoints(0, static_cast<Index>(cloud.pts.size() - 1));
    std::fill(live.begin(), live.end(), true);
    checkDynamicBox<Tree, Cloud, Index>(tree, cloud, live, all, dim);
}
}  // namespace

TEST(kdtree, dynamic_findWithinBox)
{
    dynamicBoxRandomTest<double, 3, uint32_t>(3);
    dynamicBoxRandomTest<float, 1, size_t>(1);
    dynamicBoxRandomTest<double, -1, size_t>(2);
    dynamicBoxRandomTest<float, -1, uint32_t>(5);
    dynamicBoxRandomTest<int, 2, uint32_t>(2);
}

TEST(kdtree, dynamic_findWithinBox_matches_static)
{
    using Cloud   = DynamicBoxCloud<double>;
    using Metric  = L2_Adaptor<double, Cloud>;
    using Dynamic = KDTreeSingleIndexDynamicAdaptor<Metric, Cloud, 2>;
    using Static  = KDTreeSingleIndexAdaptor<Metric, Cloud, 2>;

    Cloud cloud;
    cloud.pts = {{0, 0}, {1, 0}, {0, 1}, {1, 1}, {0.5, 0.5}, {1.5, 0.5}, {-0.5, 0.5}};
    const Dynamic           dyn(2, cloud, KDTreeSingleIndexAdaptorParams(1));
    const std::vector<bool> live(cloud.pts.size(), true);
    const auto              box =
        makeDynamicBox<Dynamic>(2, std::vector<double>{0, 0}, std::vector<double>{1, 1});

    const auto staticBox =
        makeDynamicBox<Static>(2, std::vector<double>{0, 0}, std::vector<double>{1, 1});
    Static                            st(2, cloud, KDTreeSingleIndexAdaptorParams(1));
    std::vector<uint32_t>             staticIndices;
    nanoflann::BoxResultSet<uint32_t> staticResult(staticIndices);
    ASSERT_EQ(st.findWithinBox(staticResult, staticBox), size_t(5));
    std::sort(staticIndices.begin(), staticIndices.end());

    for (int repeat = 0; repeat < 3; ++repeat)
    {
        const auto got = checkDynamicBox<Dynamic, Cloud, uint32_t>(dyn, cloud, live, box, 2);
        EXPECT_EQ(got, staticIndices);
    }

    LimitedDynamicBoxResult<uint32_t> limited;
    limited.limit = 2;
    EXPECT_EQ(st.findWithinBox(limited, staticBox), size_t(2));
    EXPECT_EQ(limited.calls, size_t(2));

    Static unbuilt(
        2, cloud,
        KDTreeSingleIndexAdaptorParams(1, KDTreeSingleIndexAdaptorFlags::SkipInitialBuildIndex));
    EXPECT_THROW((void)unbuilt.findWithinBox(staticResult, staticBox), std::runtime_error);

    Cloud   empty;
    Dynamic emptyDyn(2, empty);
    Static  emptySt(2, empty);
    staticIndices.clear();
    EXPECT_EQ(emptyDyn.findWithinBox(staticResult, box), size_t(0));
    EXPECT_EQ(emptySt.findWithinBox(staticResult, staticBox), size_t(0));
}
