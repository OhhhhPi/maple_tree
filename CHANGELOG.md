# Changelog

The library version is defined in `maple_tree.h` (`MAPLE_TREE_VERSION_*`).
While the major version is 0, a minor release may change the API or ABI;
the shared library's SONAME carries the major and minor version.

## 0.1.0 (unreleased)

First release of the userspace port, based on Linux v7.3
(commit `c03c1a14507dfaf8b856c2608f9ac216021fc222`).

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

### Fixed (not fixed upstream as of Linux 7.4-rc7)

Both defects corrupt memory when nodes of a tree in RCU mode are freed through
`call_rcu()`. Trees without `MT_FLAGS_USE_RCU` free nodes directly, and trees
with `MT_FLAGS_ALLOC_RANGE` keep their metadata outside the slot array, so
neither kind is affected. Both defects reproduce with the kernel's own
userspace test harness built from unmodified v7.3 sources.

- `mt_destroy_walk()` called `mt_clear_meta()` on the root of a dead subtree
  after `mte_dead_leaves()` had replaced its encoded slots with plain node
  pointers. For a full `maple_range_64` node, `mt_clear_meta()` then read
  the last child pointer as metadata and cleared its low two bytes; the RCU
  callback later freed the resulting address (invalid free, double free or
  heap corruption). Metadata is now cleared only when the node has fewer
  children than slots.
- `mt_free_walk()` treated any non-NULL slot after the last child as a
  further child. A `maple_range_64` node with 15 children keeps its
  metadata in the 16th slot, so the walk dereferenced the metadata value
  as a node pointer. The walk now stops at `slot_len`, the number of
  children recorded by the destroy walk.
