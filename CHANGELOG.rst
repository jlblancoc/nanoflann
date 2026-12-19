^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package nanoflann
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.1.1 (2026-12-19)
------------------
* Merge pull request `#333 <https://github.com/jlblancoc/nanoflann/issues/333>`_ from Boulea7/refresh-subset-membership
  Clear omitted point mappings when rebuilding from a subset
* Incremental MT index: report the slots dropped by a bulk addPoints()
  A batch larger than half the live count makes the active tree bulk-build,
  even with inline rebuilds disabled, which drops its tombstones. Those slots
  were never reported by acquireRemovedPoints(), so a caller recycling slots
  kept growing its dataset. Forward them, held back while a background
  rebuild is in flight since the fresh tree may still use them, and never
  report a slot that the installed tree uses.
  The handoffs reserve room (growing geometrically) before taking the
  reports, and run before an operation changes anything, so an allocation
  failure neither loses nor repeats a report. Also document that the rebuild
  callback must not add nor remove points, and that disabling collection
  drops pending reports.
* Incremental index: never release nor report a slot still in use
  - Test that removing the indices omitted by buildFromIndices() on a
  populated index does not affect the kept points.
  - Dropping a tombstone no longer releases an index that a newer node holds
  (the index was added again), which left a live point that removePoint()
  could not remove and its slot reported as free.
  - buildFromIndices() drops any pending report of an index it selects.
  - Document when a removed index may be reused: with reports enabled, only
  once acquireRemovedPoints() reports it; otherwise, once referencesIndex()
  is false. Also document the buildFromIndices() preconditions.
  - Add pendingRemovedCount(), for the multi-threaded wrapper.
* Document why a removal call rebuilds a single deletion scapegoat
  Rebuilding every scapegoat found in the same call reclaims tombstones
  sooner, but benchmarks on sliding-window maps show it costs more update and
  query time, so keep the current behavior and say why.
* Clear omitted point mappings when rebuilding from a subset
* release.py: parse package.xml as XML; keep "<" in release notes
  - The package version (and name) are read from the XML elements, so a
  <version> inside a comment is never taken.
  - "<" in changelog entries is escaped outside code spans, so Markdown
  does not hide text like "<map>" as an HTML tag.
  - Release workflow: actions/checkout pinned to v7.0.1 (was v4.4.0), as in
  the other repositories.
* Contributors: Boulea7, Jose Luis Blanco-Claraco

2.1.0 (2026-12-15)
------------------
* README: remove the EOL Kilted row from the badges table
* Merge pull request `#332 <https://github.com/jlblancoc/nanoflann/issues/332>`_ from jlblancoc/dedupe-findneighbors-search
  Share the findNeighbors() search body of the static and dynamic indices
* Share the findNeighbors() search body of the static and dynamic indices
  KDTreeSingleIndexAdaptor and the dynamic sub-trees had two copies of the
  same code (initial distances, then the Euclidean or the manifold search),
  and the dynamic copy had missed the manifold case. Move it to a single
  KDTreeBaseClass::searchFromRoot() helper so they cannot drift apart again.
  Also check radius searches in the dynamic-index manifold test, document
  manifold metric support in KDTreeSingleIndexDynamicAdaptor, and fix a
  test comment: the sub-tree layout depends only on the point count, the
  chunked insertion just adds rebuilds.
* Merge pull request `#328 <https://github.com/jlblancoc/nanoflann/issues/328>`_ from physicalfleet-dev-team/linf-chebyshev-metric
  Add Chebyshev (L-infinity) metric: Linf_Adaptor / metric_Linf
* Merge pull request `#331 <https://github.com/jlblancoc/nanoflann/issues/331>`_ from jlblancoc/ci-fix-macos-and-hpp-lint
  CI: replace the retired macos-14 runner and lint .hpp files
* CI: replace the retired macos-14 runner and lint .hpp files
  GitHub no longer supports the macos-14 runner image, so that job was
  cancelled on every run. Build on macos-15 (C++11) and macos-26 (C++17)
  instead, so the C++17 manifold tests also run with Apple clang: until
  now the macOS jobs used the compiler's default standard and skipped them.
  The clang-format check did not include the .hpp extension, so
  include/nanoflann.hpp was never checked. Add it, and fix the one
  misaligned line that the check now reports.
* Merge pull request `#330 <https://github.com/jlblancoc/nanoflann/issues/330>`_ from thomas0829/fix-dynamic-index-manifold-search
  Use the manifold search in KDTreeSingleIndexDynamicAdaptor
* Use the manifold search in KDTreeSingleIndexDynamicAdaptor
  The sub-trees of the dynamic index always ran the Euclidean
  searchLevel(), even with a Manifold_Adaptor metric. That pruning is
  wrong across the +/-pi seam of SO(2) and ignores the quaternion double
  cover, so kNN and radius searches could miss the true neighbors.
  Use searchLevelManifold() for manifold metrics, as the static index
  already does, and add brute-force tests for the dynamic index.
* Test Linf on the incremental index with a fixed DIM
  The incremental test used DIM=-1, which keeps no per-node coordinate
  cache, so the NANOFLANN_INCREMENTAL_INNODE_DISTANCE path that combines
  per-axis distances by their maximum was never reached. Run the same
  brute-force check with DIM=2/3/6 as well.
* Add Chebyshev (L-infinity) metric: Linf_Adaptor / metric_Linf
  The KD-tree search combined the per-dimension accum_dist() values of a
  metric by summing them, which over-estimates the distance to a node for a
  max-based metric and prunes branches holding the true neighbors (`#265 <https://github.com/jlblancoc/nanoflann/issues/265>`_).
  Add an is_max_metric<> trait, false by default, and route the three places
  that combine per-dimension contributions (computeInitialDistances(),
  searchLevel() and the incremental searchLevelInc()) through small helpers
  selected by overloading on it: they sum for the existing metrics and keep
  the maximum for max metrics. Replacing a contribution with the maximum is
  exact because the cut distance along a dimension never decreases on the
  way down the tree. The generated code for L1, L2, L2_Simple and custom
  metrics is unchanged.
  Linf_Adaptor specializes the trait to true; its distances and radii are
  plain (not squared) values. Covered by brute-force tests on the static,
  dynamic and incremental indices.
* Merge pull request `#327 <https://github.com/jlblancoc/nanoflann/issues/327>`_ from Sorg-plusplus/master
  Rename local PI constant to prevent GLM macro name collision
* Rename local PI constant to prevent GLM macro name collision
* Contributors: Jose Luis Blanco-Claraco, PhysicalFleet, Sorg-plusplus, Ying-Chun Lee

2.0.2 (2026-11-14)
------------------
* Incremental index: faster searches by putting the fields they read first in INode.
* CMake: use a target for Eigen.
* COPYING: standard BSD-2-Clause wording.
* Docs: conda-forge installation, updated citation and arXiv link.
* Contributors: David Wells, Jose Luis Blanco-Claraco

2.0.1 (2026-10-12)
------------------
* Merge pull request `#322 <https://github.com/jlblancoc/nanoflann/issues/322>`_ from jlblancoc/fix/planesplit-build-regression
  Fix single-thread build regression: restore two-pass partition in planeSplit()
* Restore two-pass Hoare partition in planeSplit()
  The one-pass three-way partition introduced in 1.9.0 swaps almost every
  element it visits, while the previous two-pass scheme only swaps misplaced
  pairs (about 7x fewer swaps on LiDAR data). This made the single-thread
  KD-tree build 9-12% slower than in 1.8.0.
  The two-pass version is restored over half-open ranges, so it stays safe
  for unsigned Offset types, and keeps comparing coordinates in DistanceType.
  Results are unchanged. A new test exercises heavy ties on the split planes,
  where all three partition regions are populated.
* fix test warnings for ignored return values
* Contributors: Jose Luis Blanco Claraco, Jose Luis Blanco-Claraco

2.0.0 (2026-10-11)
------------------
* Add compile-time product-manifold metrics (SO2, SO3, SE2, SE3, S^N, tori and products) for exact non-Euclidean nearest-neighbor search (C++17, opt out with ``NANOFLANN_NO_MANIFOLDS``). Supported by the static and the incremental KD-trees.
* Tighter block-level pruning bound for SO(3), up to ~28x faster queries on rotation-heavy data.
* Add ``NANOFLANN_INCREMENTAL_NO_FREELIST`` (ablation-only) switch.
* **Breaking:** remove the legacy ``SO2_Adaptor`` / ``SO3_Adaptor`` metrics, superseded by ``Manifold_Adaptor``. SO(2) and SO(3) now require C++17; C++11 users needing the old metrics should stay on nanoflann 1.x.
* Honor ``NANOFLANN_NODE_ALIGNMENT`` > 16 in the node array before C++17 and in ``PooledAllocator`` (`#321 <https://github.com/jlblancoc/nanoflann/issues/321>`_).
* Robustness and performance: reject corrupt vector sizes in ``load_value()``, cheaper post-deletion rebalancing in the incremental index, radius results sorted once in the dynamic adaptor.
* ``KDTreeEigenMatrixAdaptor`` now owns its index via ``std::unique_ptr``.
* New examples (SE3, S2, incremental Euclidean and manifold) and tests (Eigen adaptor, radius boundary, incremental manifolds); CI matrix for the compile-time macros.
* Docs: README and Doxygen refresh, clarify that ``chord_sq_to_angle`` returns an arc angle.
* Remove dead Travis CI files; add a release helper script.
* Contributors: Jose Luis Blanco-Claraco

1.14.0 (2026-09-25)
-------------------
* Store kd-tree nodes in one contiguous std::vector instead of pointer-linked
  allocations, shrinking Node and speeding up kNN queries and builds
  (`#319 <https://github.com/jlblancoc/nanoflann/issues/319>`_).
* Gather split coordinates once into a scratch array reused across builds,
  avoiding a second pass over the dataset in middleSplit_().
* Release node memory in freeIndex() and cap the node reservation at 2N.
* loadIndex() now validates the loaded node array and rejects corrupt files.
* Concurrent build: splice only the subtrees actually built by a task,
  avoiding unnecessary memmoves.
* Prefetch the right child while descending the tree, improving kNN
  query speed.
* CI Linux: do not upgrade runner packages before installing build tools
  (`#320 <https://github.com/jlblancoc/nanoflann/issues/320>`_).
* Contributors: Jose Luis Blanco-Claraco, Luca Bartoli

1.13.0 (2026-09-17)
-------------------
* Merge pull request `#318 <https://github.com/jlblancoc/nanoflann/issues/318>`_ from spyridon97/improve-build-multithreading
  Rewrite nanoflann's concurrent index build
  At 16 threads, index build time drops ~3.5x on uniform data
  (79ms -> 23ms) and ~3.8x on clustered data (108ms -> 29ms).
* Merge pull request `#317 <https://github.com/jlblancoc/nanoflann/issues/317>`_ from jschueller/mtune
  CMake: Check for mtune=native flag
  For some archs like ppc64 this is not always available
* Merge pull request `#315 <https://github.com/jlblancoc/nanoflann/issues/315>`_ from jlblancoc/fix/unsigned-elementtype-crash
  Fix crash and wrong results with unsigned ElementType (alternative to `#314 <https://github.com/jlblancoc/nanoflann/issues/314>`_)
* fix: compute all coordinate differences in DistanceType
* Contributors: Jose Luis Blanco-Claraco, Julien Schueller, Spiros Tsalikis

1.12.1 (2026-08-08)
-------------------
* docs: badges updates to use nanoflann_vendor
* Merge pull request `#313 <https://github.com/jlblancoc/nanoflann/issues/313>`_ from jlblancoc/chore/rename-ros-package-to-nanoflann-vendor
  chore(ros): rename the ROS package to nanoflann_vendor
  Only the ROS package name changes. The CMake package name comes from the
  CMake project, so find_package(nanoflann) keeps working unchanged.
* Contributors: Jose Luis Blanco-Claraco

1.12.0 (2026-08-06)
-------------------
* Merge pull request `#312 <https://github.com/jlblancoc/nanoflann/issues/312>`_ from jlblancoc/feat/automate-release-script
  automate release to ensure consistency
* automate release to ensure consistency
* fix: stop asserting exact NN index in bruteforce comparison tests
  Two points can be equidistant (or within float rounding) from a query;
  nanoflann does not guarantee a tie-break order unless
  NANOFLANN_FIRST_MATCH is defined, so comparing indices makes these
  tests flaky whenever a near-tie occurs. Checking the returned distance
  against the brute-force minimum already fully validates correctness.
* Merge pull request `#311 <https://github.com/jlblancoc/nanoflann/issues/311>`_ from jlblancoc/fix-potential-ram-run
  fix: ensure background rebuild spans one single thread
* address review
* fix: ensure background rebuild spans one single thread
* Merge pull request `#310 <https://github.com/jlblancoc/nanoflann/issues/310>`_ from jlblancoc/feat/install-examples-option
  Add opt-in NANOFLANN_INSTALL_EXAMPLES option
* Add opt-in NANOFLANN_INSTALL_EXAMPLES option
  Lets users who need the example binaries installed opt in via CMake,
  without changing default behavior for the header-only library.
* Contributors: Jose Luis Blanco-Claraco

1.11.0 (2026-07-31)
-------------------
* Merge pull request `#309 <https://github.com/jlblancoc/nanoflann/issues/309>`_ from jlblancoc/feat/incremental-index-save-load
  Add saveIndex()/loadIndex() to the incremental k-d tree index
* Tests: cover loadIndex()'s remaining validation branches
  Version mismatch, type-size mismatch, dimensionality mismatch, and
  truncated/EOF node data, each isolated by corrupting exactly the field the
  corresponding check inspects. Addresses the patch-coverage gaps left by the
  previous commit.
* Add saveIndex()/loadIndex() to the incremental k-d tree index
  KDTreeSingleIndexIncrementalAdaptor could not previously be persisted:
  it never populates the base class's root_node\_/vAcc\_, so the inherited
  saveIndex()/loadIndex() were silent no-ops for it.
  Serialize the tree topology explicitly, field by field, instead of a
  raw struct byte-dump (safe regardless of DIM being compile-time fixed
  or runtime): per node, only ptIdx, divfeat, deleted, treeDeleted and
  child-presence bits are written. Bounding box, subtree_size,
  invalid_count, the coordinate cache and parent links are all
  structural invariants, so they are recomputed on load instead of
  trusted from the file. Uses a magic number distinct from the static
  index's SAVE_MAGIC so loading the wrong kind of file fails fast.
  The multithreaded KDTreeSingleIndexIncrementalAdaptorMT variant gets
  forwarding saveIndex()/loadIndex() that block on any in-flight
  background rebuild first.
* Merge pull request `#308 <https://github.com/jlblancoc/nanoflann/issues/308>`_ from icyveins7/master
  Fix: correct SearchParams->SearchParameters and other data types in examples/example_with_cmake
* Apply clang-format-14 to example_with_cmake fix
  Co-Authored-By: Claude Sonnet 5 <noreply@anthropic.com>
* fix: correct SearchParams->SearchParameters and other data types in examples/example_with_cmake
  was probably missed when they changed type names in a4fac39
* Update README with new build status badges
* Fix arm64 badge link for ROS 2 Lyrical
* docs: fix rolling URIs
* docs: extend badge tables
* Contributors: Jose Luis Blanco-Claraco, icyveins7

1.10.1 (2026-06-09)
-------------------
* Merge pull request `#303 <https://github.com/jlblancoc/nanoflann/issues/303>`_ from jlblancoc/refactor/tests-smaller-files
  refactor: unit tests into smaller files
* refactor: unit tests into smaller files
* CHANGELOG: ported to rst format for ROS tools compatibility
* doc: update outdated COPYING dates
* docs: add readme build badges
* docs: add ROS build farm badge table to README
* Add ROS package.xml and integrate BUILD_TESTING for ROS build farm
  - package.xml: plain cmake build_type, BSD-2-Clause, libgtest-dev test_depend
  - CMakeLists.txt: include(CTest), use BUILD_TESTING guard, auto-select
  system GTest when ROS_VERSION env is set
  - tests/CMakeLists.txt: remove redundant project(), rename test target to
  nanoflann_unit_tests to avoid collisions in workspaces
* Contributors: Jose Luis Blanco-Claraco

1.10.0 (2026-06-06)
--------------------
* New: Incremental self-balancing dynamic k-d tree index (``KDTreeSingleIndexIncrementalAdaptor``), both single-threaded and multithreaded variants (`#302 <https://github.com/jlblancoc/nanoflann/pull/302>`_).
* Performance: Hoist point-length computation out of search inner loops (`#301 <https://github.com/jlblancoc/nanoflann/pull/301>`_).
* Refactor: Deduplicate tree builders, harden Eigen adaptor ownership, centralize DIM dispatch with ``if constexpr`` (`#297 <https://github.com/jlblancoc/nanoflann/pull/297>`_, `#299 <https://github.com/jlblancoc/nanoflann/pull/299>`_, `#300 <https://github.com/jlblancoc/nanoflann/pull/300>`_).
* Fix: ``SO2_Adaptor`` now returns absolute angular distance instead of signed (`#298 <https://github.com/jlblancoc/nanoflann/pull/298>`_).
* Fix: ``saveIndex``/``loadIndex`` now include a magic+version+type-size header and throw on mismatch (`#295 <https://github.com/jlblancoc/nanoflann/pull/295>`_).
* Fix: ``KDTreeSingleIndexDynamicAdaptor_`` saveIndex/loadIndex infinite recursion (`#290 <https://github.com/jlblancoc/nanoflann/pull/290>`_).
* Fix: loadIndex reading past EOF for empty indices (`#287 <https://github.com/jlblancoc/nanoflann/pull/287>`_).
* Fix: duplicate-entry growth on removePoint/addPoints re-add cycles (`#285 <https://github.com/jlblancoc/nanoflann/pull/285>`_).
* Fix: divideTree assertion failure with dynamic adaptor removePoint/addPoints (`#283 <https://github.com/jlblancoc/nanoflann/pull/283>`_).
* CI: Added Windows (MSVC + clang-cl) and macOS (14+15) workflows; extended tested C++ standards.
* Docs: Consolidated macro list and documented threading guarantees.
* Contributors: Jose Luis Blanco-Claraco

1.8.0 (2025-11-16)
-------------------
* Performance: Minor performance optimization changes (`#271 <https://github.com/jlblancoc/nanoflann/issues/271>`_).
* New API: ``findWithinBox()`` (`#272 <https://github.com/jlblancoc/nanoflann/pull/272>`_).
* Contributors: Jose Luis Blanco-Claraco

1.7.1 (2025-03-15)
-------------------
* Fix: ``ResultSets::worstDist()``: fix a potential access to negative index in array (did not happen in practice, but static analysis tools correctly detected this possibility).
* Contributors: Jose Luis Blanco-Claraco

1.7.0 (2025-02-03)
-------------------
* API: ``ResultSets::worstDist()``: clarified the meaning of its return value; now returns the actual worst distance in the found set (only if set is full).
* Contributors: Jose Luis Blanco-Claraco

1.6.3 (2025-01-07)
-------------------
* cmake_required_version bumped to 3.10.
* clang-format version bumped to 14.
* Contributors: Jose Luis Blanco-Claraco

1.6.2 (2024-11-04)
-------------------
* Fix: ``middleSplit_`` for same points (`#250 <https://github.com/jlblancoc/nanoflann/pull/250>`_).
* Fix: Build warnings.
* Contributors: Jose Luis Blanco-Claraco, yzabalotski

1.6.1 (2024-08-24)
-------------------
* Add conan install instructions.
* Add multiple thread kdtree build support for ``KDTreeEigenMatrixAdaptor`` (`#246 <https://github.com/jlblancoc/nanoflann/pull/246>`_).
* Contributors: Jose Luis Blanco-Claraco

1.6.0 (2024-07-11)
-------------------
* Fix: ``nanoflann::SearchParameters::sorted`` was ignored for ``RadiusResultSet``.
* API: ``ResultSet`` classes now must implement a ``sort()`` method.
* API: Added type ``IndexType`` to ``nanoflann::KDTreeBaseClass``.
* Contributors: Jose Luis Blanco-Claraco

1.5.5 (2024-03-12)
-------------------
* Performance: Potentially more efficient scheduling of multi-thread index building (`#236 <https://github.com/jlblancoc/nanoflann/pull/236>`_).
* Bump minimum required cmake version to 3.5 (`#230 <https://github.com/jlblancoc/nanoflann/pull/230>`_).
* Contributors: Jose Luis Blanco-Claraco

1.5.4 (2024-01-10)
-------------------
* Fix outdated ``NANOFLANN_VERSION`` macro in header file.
* Fix pool-allocator alignment problems.
* Add ``NANOFLANN_USE_SYSTEM_GTEST`` option.
* Look for Threads dependency in CMake config script.
* Contributors: Jose Luis Blanco-Claraco

1.5.3 (2023-12-07)
-------------------
* Performance: Save one redundant call to ``computeMinMax()`` in ``middleSplit_`` (`#220 <https://github.com/jlblancoc/nanoflann/pull/220>`_). Saves up to 20% build time in benchmarks with small (thousands) point clouds.
* Contributors: Jose Luis Blanco-Claraco, qq422216549

1.5.2 (2023-11-29)
-------------------
* Performance: Improve RKNN search efficiency (`#219 <https://github.com/jlblancoc/nanoflann/pull/219>`_).
* Contributors: Jose Luis Blanco-Claraco, kya8

1.5.1 (2023-11-27)
-------------------
* New API: ``rknnSearch()`` for knn searches with a maximum radius.
* Fix: Add missing ``SearchParameters`` argument to ``KDTreeSingleIndexDynamicAdaptor_::knnSearch()`` (`#213 <https://github.com/jlblancoc/nanoflann/pull/213>`_).
* Fix: Add missing method ``KNNResultSet::empty()`` for consistency with other result sets.
* Add GUI examples for each search type: ``nanoflann_gui_example_R3_knn``, ``nanoflann_gui_example_R3_radius``, ``nanoflann_gui_example_R3_rknn``.
* Contributors: Jose Luis Blanco-Claraco, ManosPapadakis95

1.5.0 (2023-06-16)
-------------------
* API: Users of radius search should update result placeholder type from ``std::vector<std::pair<IndexType, DistanceType>>`` to ``std::vector<nanoflann::ResultItem<IndexType, DistanceType>>``.
* API: More concise auxiliary type name: ``array_or_vector_selector`` -> ``array_or_vector``.
* API: Remove obsolete parameter ``nChecks_IGNORED``; ``SearchParams`` renamed to ``SearchParameters``.
* API: Added method ``RadiusResultSet::empty()``.
* API: Template argument rename: ``AccesorType`` => ``IndexType``.
* API: Added concurrent tree building support via ``KDTreeSingleIndexAdaptorParams::n_thread_build``.
* Macros to avoid conflicts with X11 symbols.
* Inline auxiliary example function to support inclusion in multiple translation units.
* Move all benchmarking code and scripts to a `separate repository <https://github.com/MRPT/nanoflann-benchmark>`_.
* Fix: Potential uninitialized variable GCC warning.
* Docs: Clarified that L2 distances are squared distances.
* Add GUI examples: ``nanoflann_gui_example_R3`` and ``nanoflann_gui_example_bearings``.
* Fix: Avoid segfault when saving an empty index.
* Contributors: Jose Luis Blanco-Claraco

1.4.3 (2022-07-24)
-------------------
* Add flag ``SkipInitialBuildIndex`` to skip tree building when the index will be loaded from a file (`#171 <https://github.com/jlblancoc/nanoflann/pull/171>`_).
* Mark all constructors explicit to avoid unintended creation of temporary objects.
* Fix: Potential index out of bounds in ``KDTreeSingleIndexDynamicAdaptor`` (`#173 <https://github.com/jlblancoc/nanoflann/pull/173>`_).
* Contributors: Jose Luis Blanco-Claraco

1.4.2 (2022-01-11)
-------------------
* Install pkg-config ``.pc`` file under lib directory.
* Integrate AppVeyor CI.
* Contributors: Jose Luis Blanco-Claraco

1.4.1 (2022-01-06)
-------------------
* Fix incorrect install directory for cmake target & config files.
* Do not install example binaries with ``make install``.
* Provide working examples for cmake and pkgconfig under ``examples/example_*`` directories.
* Contributors: Jose Luis Blanco-Claraco

1.4.0 (2022-01-02)
-------------------
* API: ``nanoflann::KDTreeSingleIndexAdaptor()`` ctor now forwards additional parameters to the metric class, enabling custom dynamic metrics.
* Add and apply a ``.clang-format`` file.
* Examples: Clean up and code modernization.
* CMake variables now prefixed with ``NANOFLANN_`` for easier Git submodule integration.
* Fix: ``IndexType`` for non-integral types (`#154 <https://github.com/jlblancoc/nanoflann/pull/154>`_).
* API: save/load upgraded from C ``FILE*`` to C++ file streams (`#157 <https://github.com/jlblancoc/nanoflann/pull/157>`_).
* Contributors: Jose Luis Blanco-Claraco, Dominic Kempf

1.3.2 (2020-11-05)
-------------------
* Add optional argument for Eigen matrix layout.
* Throw exception on malloc failure (`#126 <https://github.com/jlblancoc/nanoflann/pull/126>`_).
* Respect GNUInstallDirs in CMake install rules (`#131 <https://github.com/jlblancoc/nanoflann/pull/131>`_).
* Contributors: Jose Luis Blanco-Claraco

1.3.1 (2019-10-11)
-------------------
* Fix bug in ``KDTreeSingleIndexDynamicAdaptor``.
* Fix build in XCode.
* Simplify CMakeLists for Eigen example (requires Eigen3Config.cmake now).
* Avoid setting cmake global executable build path.
* Contributors: Jose Luis Blanco-Claraco

1.3.0 (2018-08-28)
-------------------
* Add ``make install`` instructions for Linux and Windows.
* Fix all MSVC conversion warnings.
* Avoid need for ``_USE_MATH_DEFINES`` in MSVC.
* Eigen::Matrix datasets: now uses ``std::cref()`` to store a reference to matrix.
* GSOC2017: Support for dynamic datasets.
* GSOC2017: Support for non-Euclidean spaces: SO(2), SO(3).
* Contributors: Jose Luis Blanco-Claraco, Pranjal Kumar Rai

1.2.3 (2016-12-20)
-------------------
* Fix: Split plane now correctly chooses the dimension with the largest span, leading to more optimal trees.
* Contributors: Jose Luis Blanco-Claraco

1.2.2 (2016-11-10)
-------------------
* ``knnSearch()`` now also returns the number of valid points found.
* Contributors: Jose Luis Blanco-Claraco

1.2.1 (2016-06-01)
-------------------
* Fix potential compiler warnings if ``IndexType`` is signed.
* New unit tests comparing results against brute-force search.
* Contributors: Jose Luis Blanco-Claraco

1.2.0 (2016-05-05)
-------------------
* Fix: Many class constructors were accepting const ref arguments but storing const values.
* Contributors: Jose Luis Blanco-Claraco

1.1.9 (2015-10-02)
-------------------
* New: ``KDTreeSingleIndexAdaptor::radiusSearchCustomCallback()``.
* Better documentation in class headers.
* Cleanup of unused code.
* Remove redundant parameter ``KDTreeSingleIndexAdaptorParams::dim``.
* Contributors: Jose Luis Blanco-Claraco

1.1.8 (2014-05-02)
-------------------
* Create hidden constructors in nanoflann class to disallow unintentional copies that corrupt internal pointers.
* Fix crash when building an index from an empty dataset.
* Contributors: Jose Luis Blanco-Claraco

1.1.7 (2013-08-24)
-------------------
* Two internal containers now automatically use fixed-size arrays when problem dimension is known at compile time, improving efficiency (``KDTreeSingleIndexAdaptor::BoundingBox``, ``KDTreeSingleIndexAdaptor::distance_vector_t``).
* Fix compilation with GCC 4.8 and C++11 enabled.
* Contributors: Jose Luis Blanco-Claraco, Simon Praetorius

1.1.6 (2013-05-14)
-------------------
* Fix warnings about unused parameters.
* Fix ``L1_adaptor.accum_dist()``, which was implementing L2 instead of L1.
* Fix wrong typedef in ``KDTreeEigenMatrixAdaptor<>`` for ``IndexType!=size_t``.
* Contributors: Jose Luis Blanco-Claraco

1.1.5 (2013-03-25)
-------------------
* Fix: Memory pool was not freed after each call to ``buildIndex()``.
* GCC: Added ``-isystem`` flag to gtest headers to avoid pedantic warnings.
* Contributors: Jose Luis Blanco-Claraco

1.1.4 (2013-01-11)
-------------------
* Fix compilation with Visual Studio 11 (MSVC 2012).
* Fix compilation of gtest with VS11 and its ``_VARIADIC_MAX`` bug.
* Add security check: throw exception if searches are attempted before ``buildIndex()``.
* New example demonstrating save/load of the index to files.
* Expose save/load methods as public.
* Contributors: Jose Luis Blanco-Claraco

1.1.3 (2012-06-06)
-------------------
* Embed GTest sources due to changes in newer Ubuntu packages.
* Add asserts to detect NULL query points passed by the user.
* New method ``RadiusResultSet::worst_item()``.
* New method ``RadiusResultSet::set_radius_and_clear()``.
* Avoid potential collision of min/max macros with ``<windows.h>``.
* Remove unneeded ``#include`` of std headers.
* New sample code for vectors of vectors.
* Fix building of tests for MSVC on Windows.
* Allow manually setting path to Eigen3 (mainly for Windows example builds).
* Contributors: Jose Luis Blanco-Claraco

1.1.2 (2012-05-02)
-------------------
* Better documentation and benchmark graphs for choosing ``leaf_max_size``.
* ``KDTreeSingleIndexAdaptor::buildIndex()`` can now be called multiple times even when the dataset size changes.
* Contributors: Jose Luis Blanco-Claraco

1.1.1 (2012-02-01)
-------------------
* Fix kd-tree index and L1/L2 metrics to allow distinct types for data elements and distances (e.g. integer data with floating-point distances).
* Fix examples and unit tests to use template arguments instead of hard-coded ``float`` types.
* Contributors: Jose Luis Blanco-Claraco, Thomas Vincent

1.1.0 (2011-12-15)
-------------------
* Fix warnings for MSVC and GCC with ``-Wall -pedantic``.
* Update performance tests for current nanoflann code.
* All main classes now have a new template argument for index type, defaulting to ``size_t`` instead of ``int``.
* Contributors: Jose Luis Blanco-Claraco

1.0.0 (2011-08-30)
-------------------
* Initial release.
* Contributors: Jose Luis Blanco-Claraco
