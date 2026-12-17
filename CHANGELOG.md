# Changelog

The library version is defined in `maple_tree.h` (`MAPLE_TREE_VERSION_*`).
While the major version is 0, a minor release may change the API or ABI;
the shared library's SONAME carries the major and minor version.

## 0.1.0 (2026-12-17)

First release of the userspace port, based on Linux v7.3
(commit `c03c1a14507dfaf8b856c2608f9ac216021fc222`) plus the upstream maple
tree fixes merged after v7.3.

### Added

- `maple_tree.h` and `maple_tree.c`: the kernel maple tree with a userspace
  allocator, a `pthread_mutex_t` tree lock and liburcu for RCU.
- The kernel test-suite (`tests/maple.c`, `tests/test_maple_tree.c`), a
  public-header test (`tests/api_test.c`) and a randomised test checked
  against a model (`tests/stress_test.c`).
- CMake: static or shared library (`BUILD_SHARED_LIBS`), install rules, a
  CMake package (`find_package(maple_tree)`) and a pkg-config file.
- `extern "C"` guards: the header can be included from C++.
- Version macros `MAPLE_TREE_VERSION_*` and `MAPLE_TREE_LINUX_VERSION`.

### Fixed

Upstream fixes merged after v7.3, applied unchanged, with the tests added
alongside them:

- `baed735a956f` "maple_tree: fix maple_range_64 crashes in RCU mode"
  (test: `0fd271230891`). In trees with `MT_FLAGS_USE_RCU` and without
  `MT_FLAGS_ALLOC_RANGE`, freeing the nodes of a removed subtree through
  `call_rcu()` corrupted memory: `mt_destroy_walk()` cleared the low bytes of
  the last child pointer of a full node, and `mt_free_walk()` followed the
  metadata in the last slot as a child pointer.
- `e8a71f284ba7` "maple_tree: fix rcu reader NULL dereference after the tree
  is emptied" (test: `d46ba9f99dba`). An RCU reader that restarted from a
  dead node dereferenced NULL if the tree had been emptied or held a single
  entry at index 0.

An earlier commit in this repository (`00d62aa`) fixed the two defects of
`baed735a956f` with its own changes and described them as unfixed upstream.
That description was wrong; the own changes are replaced by the upstream
commit.
