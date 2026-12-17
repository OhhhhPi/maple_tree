# maple_tree

**English** | [简体中文](README.zh-CN.md)

A userspace port of the Linux kernel **maple tree**: an RCU-safe B-tree that
maps ranges of `unsigned long` indices to pointers. The port tracks
**Linux v7.3**, consists of one header and one source file, and ships the
kernel's complete maple tree test-suite. It includes the two maple tree
fixes merged upstream after v7.3: memory corruption when nodes of an RCU-mode
tree are freed, and a NULL dereference in RCU readers when the tree is emptied
(see [Upstream tracking](#upstream-tracking)).

- **Range map.** `store(100, 199, p)` maps every index in `[100, 199]` to `p`;
  storing over part of an existing range splits it.
- **Lock-free reads.** In RCU mode, readers run concurrently with a writer
  without taking a lock; removed nodes are freed after an RCU grace period.
- **Gap search.** Trees created with `MT_FLAGS_ALLOC_RANGE` find the lowest or
  highest free range of a given size, as the kernel does for `mmap()`.
- **Cursor API.** Forward and reverse iteration, range lookups and
  preallocated stores through `struct ma_state`.
- **Kernel API.** Function names, semantics and return values are those of
  `include/linux/maple_tree.h`, so kernel documentation applies directly.

## Contents

- [Requirements](#requirements)
- [Quick start](#quick-start)
- [Integration](#integration)
- [Usage](#usage)
- [API overview](#api-overview)
- [Concurrency model](#concurrency-model)
- [Differences from the kernel](#differences-from-the-kernel)
- [Building and testing](#building-and-testing)
- [Repository layout](#repository-layout)
- [Versioning](#versioning)
- [Upstream tracking](#upstream-tracking)
- [Limitations](#limitations)
- [License](#license)

## Requirements

| Component | Version | Notes |
| --- | --- | --- |
| C compiler | GCC or Clang with GNU C extensions | The implementation uses statement expressions and `typeof`. Tested with GCC 13.3 and Clang 18.1. |
| [liburcu](https://liburcu.org/) | 0.14.0 tested | Userspace RCU (`liburcu-dev` on Debian and Ubuntu). For development builds CMake can download and build it. |
| POSIX threads | | |
| CMake | ≥ 3.16 | For the CMake integration, installation and the tests. |

The header can also be included from C++ (tested with g++ 13.3 in C++17 and
C++20 and clang++ 18.1 in C++20). Tested platform: Linux x86-64 (Ubuntu
24.04). 32-bit builds are supported by the code (node layouts are selected by
`ULONG_MAX`) but have not been tested.

## Quick start

```sh
git clone https://github.com/OhhhhPi/maple_tree.git
cmake -S maple_tree -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## Integration

### Install, then `find_package` or pkg-config

```sh
cmake -S maple_tree -B build -DBUILD_SHARED_LIBS=ON -DCMAKE_INSTALL_PREFIX=/usr/local
cmake --build build -j
cmake --install build
```

This installs `maple_tree.h`, the library (`libmaple_tree.so.0.1` or
`libmaple_tree.a`), a CMake package and `maple_tree.pc`.

```cmake
find_package(maple_tree 0.1 REQUIRED)
target_link_libraries(app PRIVATE maple_tree::maple_tree)
```

```sh
cc app.c $(pkg-config --cflags --libs maple_tree)
```

Installation requires an installed liburcu (a system package or `URCU_ROOT`),
because the installed package refers to it. A build that downloaded liburcu
through `MAPLE_TREE_FETCH_URCU` refuses `MAPLE_TREE_INSTALL=ON`.

### `add_subdirectory` or `FetchContent`

```cmake
add_subdirectory(maple_tree)          # or FetchContent_Declare + FetchContent_MakeAvailable
target_link_libraries(app PRIVATE maple_tree::maple_tree)
```

The target carries the include path and the liburcu link flags. Tests and
install rules are off by default in this mode.

### Copy the two files

```sh
cp maple_tree/maple_tree.h maple_tree/maple_tree.c src/
cc -std=gnu11 -O2 -c src/maple_tree.c
cc ... -lurcu -lurcu-common -lpthread
```

### CMake options

| Option | Default | Effect |
| --- | --- | --- |
| `BUILD_SHARED_LIBS` | `OFF` | Build a shared library instead of a static one. The static library is position-independent, so it can be linked into shared objects. |
| `MAPLE_TREE_DEBUG` | `OFF` | Compile with `CONFIG_DEBUG_MAPLE_TREE`: provides `mt_dump()` and `mt_validate()`; `MT_BUG_ON()` checks abort on failure. |
| `MAPLE_TREE_TESTS` | `ON` at top level | Build `maple_test`, `api_test` and `stress_test`. |
| `MAPLE_TREE_SANITIZE` | `ON` | Build the tests with AddressSanitizer and UndefinedBehaviorSanitizer. |
| `MAPLE_TREE_INSTALL` | `ON` at top level with an installed liburcu | Generate the install rules. |
| `MAPLE_TREE_FETCH_URCU` | `ON` | If liburcu is not found, download userspace-rcu 0.14.0 (SHA-256 verified) and build it statically. Turn it off to make a missing liburcu a configuration error. |
| `URCU_ROOT` | empty | Install prefix of an existing liburcu. |

## Usage

```c
#include <stdio.h>
#include "maple_tree.h"

int main(void)
{
	DEFINE_MTREE(mt);
	unsigned long index = 0;
	void *entry;

	rcu_register_thread();		/* every thread that uses a tree */

	mtree_store_range(&mt, 100, 199, xa_mk_value(1), GFP_KERNEL);
	mtree_store_range(&mt, 300, 399, xa_mk_value(2), GFP_KERNEL);

	entry = mtree_load(&mt, 150);
	printf("150 -> %lu\n", xa_to_value(entry));		/* 1 */

	mt_for_each(&mt, entry, index, ULONG_MAX)
		printf("range ending at %lu -> %lu\n", index - 1,
		       xa_to_value(entry));			/* 199, 399 */

	mtree_destroy(&mt);
	rcu_unregister_thread();
	rcu_barrier();			/* wait for RCU-deferred frees */
	return 0;
}
```

### Entries

- Entries are `void *`. `NULL` means "no entry"; storing `NULL` erases.
- Integers are stored with `xa_mk_value(n)` and read back with
  `xa_to_value()`; `n` must be at most `LONG_MAX`.
- Pointers returned by `malloc()` and any value made by `xa_mk_value()` can
  be stored. Values below 4096 whose two low bits are `10` are internal
  entries:
  - `mtree_store*()` and `mtree_insert*()` reject the values up to 1026
    with `-EINVAL` and print a warning to stderr. Larger internal values,
    such as `XA_ZERO_ENTRY` (1030), are accepted.
  - `mtree_alloc_range()`, `mtree_alloc_rrange()` and `mtree_alloc_cyclic()`
    reject every internal value below 4096.
- `XA_ZERO_ENTRY` reserves a range: loads return `NULL`, but the range is not
  free for `mtree_insert()` or the gap search.

### Return values

| Value | Meaning |
| --- | --- |
| `0` | Success. |
| `-EINVAL` | Invalid argument: `first > last`, a reserved entry, a gap search on a tree without `MT_FLAGS_ALLOC_RANGE`, or a gap search whose `[min, max]` is shorter than the requested size. |
| `-EEXIST` | `mtree_insert*()`: part of the range is already occupied. |
| `-ENOMEM` | A node could not be allocated. |
| `-EBUSY` | Gap search: no free range of the requested size. |
| `1` | `mtree_alloc_cyclic()`: success after wrapping around. |

## API overview

All functions are declared in `maple_tree.h`; the kernel documentation
[Maple Tree](https://docs.kernel.org/core-api/maple_tree.html) describes
them in detail.

**Normal API.** Write functions take the tree's lock. Read functions take
only the RCU read lock; see [Concurrency model](#concurrency-model) for when
that is enough.

| Group | Functions |
| --- | --- |
| Setup | `DEFINE_MTREE()`, `mt_init()`, `mt_init_flags()`, `mtree_destroy()`, `mtree_empty()` |
| Read | `mtree_load()`, `mt_find()`, `mt_find_after()`, `mt_next()`, `mt_prev()`, `mt_for_each()` |
| Write | `mtree_store()`, `mtree_store_range()`, `mtree_insert()`, `mtree_insert_range()`, `mtree_erase()` |
| Gap search | `mtree_alloc_range()`, `mtree_alloc_rrange()`, `mtree_alloc_cyclic()` |
| Other | `mtree_dup()`, `mt_set_in_rcu()`, `mt_clear_in_rcu()`, `mt_height()` |

**Advanced API.** Operates on a cursor (`MA_STATE()`); the caller is
responsible for locking.

| Group | Functions |
| --- | --- |
| Cursor | `MA_STATE()`, `mas_set()`, `mas_set_range()`, `mas_reset()`, `mas_pause()` |
| Read | `mas_walk()`, `mas_find()`, `mas_find_rev()`, `mas_find_range()`, `mas_next()`, `mas_prev()`, `mas_for_each()`, `mas_for_each_rev()` |
| Write | `mas_store()`, `mas_store_gfp()`, `mas_erase()`, `mas_preallocate()` + `mas_store_prealloc()`, `mas_nomem()`, `mas_destroy()` |
| Gap search | `mas_empty_area()`, `mas_empty_area_rev()`, `mas_alloc_cyclic()` |
| Locking | `mtree_lock()` / `mtree_unlock()`, `mas_lock()` / `mas_unlock()` |

**Tree flags** (`mt_init_flags()`):

| Flag | Effect |
| --- | --- |
| `MT_FLAGS_ALLOC_RANGE` | Track the largest gap in each subtree; required for gap search. Internal nodes hold 10 children instead of 16. |
| `MT_FLAGS_USE_RCU` | RCU mode: readers may run concurrently with a writer. |
| `MT_FLAGS_LOCK_EXTERN` | The caller protects the tree with its own lock; the internal lock is not used. |

## Concurrency model

- **RCU registration.** The read functions call `rcu_read_lock()`, which
  liburcu allows only in registered threads, and nodes of every tree are
  freed through `call_rcu()`. Every thread that calls the maple tree must
  call `rcu_register_thread()` first and `rcu_unregister_thread()` before it
  exits.
- **RCU flavour.** The library uses liburcu's default flavour (memb), which
  `maple_tree.h` selects by including `<urcu.h>`. Threads must register
  through that header. An application that uses another flavour
  (`<urcu-qsbr.h>`, `<urcu-mb.h>`, ...) must also register its threads with
  the memb flavour (`urcu_memb_register_thread()`).
- **Writers.** Writes are serialised by the tree's lock (a `pthread_mutex_t`).
  The normal API takes it. With the advanced API, hold `mas_lock()` or your
  external lock.
- **Readers.**
  - Without `MT_FLAGS_USE_RCU`, writes modify nodes in place. A reader that
    runs concurrently with a writer must hold the tree's lock
    (`mtree_lock()`), including around `mtree_load()`.
  - With `MT_FLAGS_USE_RCU`, the normal read functions need no lock and may
    run concurrently with a writer. Advanced-API readers must hold
    `rcu_read_lock()`.
- **Memory reclamation.** Removed nodes are freed with `call_rcu()` after a
  grace period, in every tree. Call `rcu_barrier()` before process exit so
  that these frees complete.
- **fork().** A process that calls `fork()` without an immediate `exec()`
  must follow liburcu's rules: `call_rcu_before_fork()` before the fork,
  `call_rcu_after_fork_parent()` in the parent and
  `call_rcu_after_fork_child()` in the child. See liburcu's README,
  "Interaction with fork()".
- **mtree_dup().** It locks the new tree, then the source tree. Two
  concurrent calls `mtree_dup(a, b)` and `mtree_dup(b, a)` can deadlock.
- **Allocation under the lock.** When a write needs memory and the flags allow
  blocking (`GFP_KERNEL`), the tree releases its lock, allocates, and retries.
  To store without allocating while holding a lock, preallocate with
  `mas_preallocate()` and store with `mas_store_prealloc()`.

## Differences from the kernel

| Aspect | Userspace behaviour |
| --- | --- |
| Initialisation | Nothing to initialise. `maple_tree_init()` exists and does nothing. |
| Tree lock | `pthread_mutex_t`. A sleeping lock is needed because the tree drops it to allocate with `GFP_KERNEL`. |
| RCU | liburcu, default flavour (memb). |
| Node memory | 256-byte nodes allocated with `posix_memalign()` at 256-byte alignment; the low 8 bits of a node pointer encode the node type. A static assertion checks the node size. |
| GFP flags | `GFP_KERNEL`, `GFP_NOWAIT` and `GFP_ATOMIC` are all served by `posix_memalign()`. An allocation with `__GFP_NOFAIL` that fails terminates the process. |
| lockdep | Not available. Internal "is the lock held" checks pass, as in a kernel without `CONFIG_LOCKDEP`. `mt_set_external_lock()` does nothing. |
| Tracepoints, `EXPORT_SYMBOL` | Removed. |
| Header namespace | `maple_tree.h` includes `<urcu.h>`, so including it also defines liburcu's macros and everything `<urcu.h>` pulls in, including the `SYS_*` system call numbers. The maple tree's own names keep their kernel spelling, without a common prefix: `mt_*`, `mtree_*`, `mas_*`, `ma_*` and `MT_*`, enumerators such as `maple_dense` and `wr_append`, `gfp_t`, `GFP_*` and `__GFP_*`, and the value-entry helpers `xa_mk_value()`, `xa_to_value()`, `xa_is_value()`, `XA_ZERO_ENTRY`, `xa_is_zero()`. Kernel helper macros (`likely`, `min`, `WARN_ON`, ...) stay inside `maple_tree.c`. |

## Building and testing

```sh
cmake -S . -B build [-DURCU_ROOT=/opt/urcu]
cmake --build build -j
ctest --test-dir build --output-on-failure
```

| Test | Contents |
| --- | --- |
| `maple_test` | The kernel test-suite (`tools/testing/radix-tree/maple.c` and `lib/test_maple_tree.c`): API tests, structural checks with `mt_validate()`, replay of 43 recorded operation sequences, multithreaded RCU readers, and allocation-failure injection (non-blocking allocations fail unless a budget is granted with `mt_set_non_kernel()`, exercising the retry paths). It is built with the debug code enabled. It fails on any failed check and on any node still allocated at exit. |
| `api_test` | The library used only through `maple_tree.h`: basic operations, ranges, iteration, gap search, `mtree_dup()`, preallocation, an external lock, and 4 RCU readers running against 1 writer. Leaks are checked by LeakSanitizer. |
| `stress_test` | The library in its shipped configuration, for all four combinations of `MT_FLAGS_USE_RCU` and `MT_FLAGS_ALLOC_RANGE`. It builds and destroys trees of 29 sizes (100 to 19700 entries) at 2 index strides. It also runs 20000 random stores, inserts, erases and gap allocations per seed, compares them with an array model, and switches RCU mode on and off with 2 concurrent readers. Run against the v7.3 code, it reproduces both node-freeing defects fixed upstream after v7.3. |

`maple_test` runs between roughly 110 and 140 million checks. The number
varies between runs because RCU reader threads keep checking until the writer
finishes. The test machine is shared, and the run time of the whole `ctest`
run with sanitizers has varied between about 30 s and 110 s; the cause of the
variation has not been investigated.

Verified configurations:
- GCC 13.3 and Clang 18.1;
- sanitizer and Release builds, and `MAPLE_TREE_DEBUG=ON`;
- system liburcu and the downloaded one;
- static and shared libraries, and installation consumed through
  `find_package` (C++) and pkg-config (C).

`.github/workflows/ci.yml` runs the same configurations on GitHub Actions
(Ubuntu 24.04) for every push and pull request.

With `-Wall -Wextra`, the library reports 7 `-Wunused-parameter` warnings and
no others. All of them are on parameters that kernel function signatures keep.

## Repository layout

| Path | Lines | Contents | Upstream source |
| --- | --- | --- | --- |
| `maple_tree.h` | ~990 | Data structures, API, inline helpers | `include/linux/maple_tree.h` |
| `maple_tree.c` | ~7330 | Implementation. Starts with file-private kernel helpers and the node allocator; the rest matches the kernel | `lib/maple_tree.c` |
| `tests/maple.c` | ~3760 | Kernel userspace tests; includes `../maple_tree.c` to reach internal functions | `tools/testing/radix-tree/maple.c` |
| `tests/maple_vma_traces.h` | ~32780 | 43 operation sequences replayed by `check_erase2_sets()` (upstream: "pulled from KVM tree modifications which failed") | moved out of `tools/testing/radix-tree/maple.c` |
| `tests/test_maple_tree.c` | ~3990 | Kernel API tests, included by `tests/maple.c` | `lib/test_maple_tree.c` |
| `tests/api_test.c` | ~280 | Tests through the public header | new |
| `tests/stress_test.c` | ~310 | Randomised tests against a model | new |
| `cmake/` | | Templates for the CMake package and the pkg-config file | new |

## Versioning

The library version is defined in `maple_tree.h`
(`MAPLE_TREE_VERSION_MAJOR`, `_MINOR`, `_PATCH`, `_STRING`); CMake reads it
from there. `MAPLE_TREE_LINUX_VERSION` names the kernel release the code comes
from.

While the major version is 0, a minor release may change the API or ABI:
the shared library's SONAME is `libmaple_tree.so.<major>.<minor>`, and
`find_package(maple_tree 0.1)` accepts only 0.1.x. Each release is tagged
`v<major>.<minor>.<patch>` and published on the GitHub releases page. Changes
are listed in [CHANGELOG.md](CHANGELOG.md).

## Upstream tracking

Based on Linux **v7.3** (commit `c03c1a14507dfaf8b856c2608f9ac216021fc222`),
plus the upstream maple tree fixes merged after v7.3 and their tests (see
below). Changes relative to the kernel sources:

- `maple_tree.c`: `EXPORT_SYMBOL`, tracepoints and lockdep code removed;
  `kmem_cache` and the slab sheaf API replaced by an allocator in the same
  file; `kfree()` and `kfree_rcu()` replaced by the node free function and
  `call_rcu()`.
- `maple_tree.h`: the spinlock becomes `pthread_mutex_t`; kernel headers are
  replaced by the C library and `<urcu.h>`; `gfp_t` and the value-entry helpers
  are defined locally; version macros and `extern "C"` guards are added; the
  `new` parameter of `mtree_dup()` is renamed and the `MA_STATE()`
  initialisers follow declaration order, so that C++ accepts the header.
- Tests: kernel module macros removed, `rw_semaphore` replaced by
  `pthread_rwlock_t`, the trace arrays moved to `tests/maple_vma_traces.h`.

**Upstream fixes after v7.3.** As of 7.4-rc7 (2026-12-16), upstream has two
commits to `lib/maple_tree.c` after v7.3. Both are applied unchanged, and the
two tests added with them are ported to `tests/test_maple_tree.c`. Apart from
the userspace changes listed above, `maple_tree.c` matches upstream master.

| Commit | Fix | Test added upstream |
| --- | --- | --- |
| `baed735a956f` "maple_tree: fix maple_range_64 crashes in RCU mode" | Two defects in freeing the nodes of a removed subtree through `call_rcu()` (table below) | `check_range64_in_rcu()` (`0fd271230891`) |
| `e8a71f284ba7` "maple_tree: fix rcu reader NULL dereference after the tree is emptied" | An RCU reader that restarts from a dead node dereferences NULL if the tree has meanwhile been emptied or holds a single entry at index 0 | `check_restart_no_node()` (`d46ba9f99dba`) |

The defects fixed by `baed735a956f` occur only in trees with
`MT_FLAGS_USE_RCU` and without `MT_FLAGS_ALLOC_RANGE`. The commit message
states that, when the fix was written, no in-tree kernel user created such a
tree: all of them also set `MT_FLAGS_ALLOC_RANGE`, whose internal nodes keep
metadata outside the slot array.

| Function | Defect | Effect |
| --- | --- | --- |
| `mt_destroy_walk()` | Clears the metadata of the subtree root after its slots were converted to plain node pointers. On a full node this clears the low two bytes of the last child pointer. | The RCU callback frees a wrong address: invalid free, double free or heap corruption. |
| `mt_free_walk()` | Treats any non-NULL slot after the last child as a child. A node with 15 children keeps its metadata in the 16th slot. | The RCU callback dereferences the metadata value as a node pointer. |

Measured on the v7.3 code, both defects together:

| Workload | Runs that crashed |
| --- | --- |
| Building trees of 400 sizes and destroying them | 313 of 400 |
| 20000 random writes, 40 seeds | 17 of 40, without any destroy call |

With the fix, every flag combination runs without crashes.

To move to a newer kernel, take the diff of `lib/maple_tree.c`,
`include/linux/maple_tree.h`, `lib/test_maple_tree.c` and
`tools/testing/radix-tree/maple.c` between the two kernel versions and apply
it by hand. Most of the implementation is unchanged from the kernel, so most
hunks apply directly.

## Limitations

- **No lock validation.** Without lockdep, using the advanced API without the
  required lock is not detected.
- **One RCU flavour.** The library is built for liburcu's memb flavour; see
  [Concurrency model](#concurrency-model).
- **Header namespace.** Including `maple_tree.h` also includes `<urcu.h>`, and
  the API names have no common prefix.
- **GNU C only.** MSVC is not supported.
- **Manual upstream merges.** The files are adapted, so a newer kernel version
  cannot be copied over them.
- **Upstream test warnings.** A Release (`-O3`) GCC build reports
  `-Wmaybe-uninitialized` in `tests/maple.c`. The code is unchanged from the
  kernel: `mas_tree_walk()` leaves the range bounds unset on an empty tree.

## License

GPL-2.0-or-later, the license of the kernel maple tree; see [LICENSE](LICENSE).
A program that links this library and is distributed must be distributed under
GPL-compatible terms.

Per the source file headers, the maple tree was written by Liam R. Howlett
and Matthew Wilcox (Copyright Oracle Corporation), with work by Peng Zhang
(Copyright ByteDance), and is maintained in the Linux kernel.
