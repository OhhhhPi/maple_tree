# maple_tree

[English](README.md) | **简体中文**

Linux 内核 **maple tree** 的用户态移植。maple tree 是一种支持 RCU 的 B 树，把 `unsigned long` 索引的区间映射到指针。本移植跟随 **Linux v7.3**，由一个头文件和一个源文件组成，附带内核的完整 maple tree 测试套件，并包含上游在 v7.3 之后合入的两个 maple tree 修复：RCU 模式的树释放节点时破坏内存，以及树被清空后 RCU 读线程访问空指针（见[上游版本](#上游版本)）。

- **区间映射**：`store(100, 199, p)` 使 `[100, 199]` 内每个索引都映射到 `p`；写入已有区间的一部分时，原区间被拆分。
- **无锁读**：RCU 模式下，读线程不加锁，可以与写线程并发执行；被删除的节点在 RCU 宽限期结束后释放。
- **空闲区间搜索**：以 `MT_FLAGS_ALLOC_RANGE` 创建的树可以查找指定大小的最低或最高空闲区间，内核的 `mmap()` 用的就是这一功能。
- **游标 API**：通过 `struct ma_state` 进行正向和反向迭代、区间查询和预分配写入。
- **内核 API**：函数名、语义和返回值与 `include/linux/maple_tree.h` 一致，内核文档可以直接参考。

## 目录

- [依赖](#依赖)
- [快速开始](#快速开始)
- [集成方式](#集成方式)
- [使用](#使用)
- [API 概览](#api-概览)
- [并发模型](#并发模型)
- [与内核环境的差异](#与内核环境的差异)
- [构建与测试](#构建与测试)
- [仓库结构](#仓库结构)
- [版本](#版本)
- [上游版本](#上游版本)
- [已知限制](#已知限制)
- [许可证](#许可证)

## 依赖

| 组件 | 版本 | 说明 |
| --- | --- | --- |
| C 编译器 | 支持 GNU C 扩展的 GCC 或 Clang | 实现中使用了语句表达式和 `typeof`。已用 GCC 13.3 和 Clang 18.1 测试。 |
| [liburcu](https://liburcu.org/) | 已测试 0.14.0 | 用户态 RCU 库（Debian 和 Ubuntu 上的包名是 `liburcu-dev`）。开发构建时 CMake 可以自动下载并编译。 |
| POSIX 线程 | | |
| CMake | ≥ 3.16 | CMake 集成、安装和测试需要。 |

头文件也可以在 C++ 中使用，已测试 g++ 13.3（C++17、C++20）和 clang++ 18.1（C++20）。测试平台：Linux x86-64（Ubuntu 24.04）。代码支持 32 位（节点布局按 `ULONG_MAX` 选择），但未经测试。

## 快速开始

```sh
git clone https://github.com/OhhhhPi/maple_tree.git
cmake -S maple_tree -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## 集成方式

### 安装后通过 `find_package` 或 pkg-config 使用

```sh
cmake -S maple_tree -B build -DBUILD_SHARED_LIBS=ON -DCMAKE_INSTALL_PREFIX=/usr/local
cmake --build build -j
cmake --install build
```

安装内容包括 `maple_tree.h`、库文件（`libmaple_tree.so.0.1` 或 `libmaple_tree.a`）、CMake 包配置和 `maple_tree.pc`。

```cmake
find_package(maple_tree 0.1 REQUIRED)
target_link_libraries(app PRIVATE maple_tree::maple_tree)
```

```sh
cc app.c $(pkg-config --cflags --libs maple_tree)
```

安装要求 liburcu 已经安装在系统中（系统包或 `URCU_ROOT`），原因是安装后的包配置引用了 liburcu 的路径。如果构建时通过 `MAPLE_TREE_FETCH_URCU` 下载了 liburcu，设置 `MAPLE_TREE_INSTALL=ON` 会报配置错误。

### `add_subdirectory` 或 `FetchContent`

```cmake
add_subdirectory(maple_tree)          # 或 FetchContent_Declare + FetchContent_MakeAvailable
target_link_libraries(app PRIVATE maple_tree::maple_tree)
```

该目标自带头文件路径和 liburcu 的链接参数。以这种方式引入时，默认不编译测试，也不生成安装规则。

### 直接复制两个文件

```sh
cp maple_tree/maple_tree.h maple_tree/maple_tree.c src/
cc -std=gnu11 -O2 -c src/maple_tree.c
cc ... -lurcu -lurcu-common -lpthread
```

### CMake 选项

| 选项 | 默认值 | 作用 |
| --- | --- | --- |
| `BUILD_SHARED_LIBS` | `OFF` | 编译动态库，默认编译静态库。静态库以位置无关代码编译，可以链接进动态库。 |
| `MAPLE_TREE_DEBUG` | `OFF` | 按 `CONFIG_DEBUG_MAPLE_TREE` 编译：提供 `mt_dump()` 和 `mt_validate()`；`MT_BUG_ON()` 检查失败时终止进程。 |
| `MAPLE_TREE_TESTS` | 顶层构建时为 `ON` | 编译 `maple_test`、`api_test` 和 `stress_test`。 |
| `MAPLE_TREE_SANITIZE` | `ON` | 测试使用 AddressSanitizer 和 UndefinedBehaviorSanitizer 编译。 |
| `MAPLE_TREE_INSTALL` | 顶层构建且 liburcu 已安装时为 `ON` | 生成安装规则。 |
| `MAPLE_TREE_FETCH_URCU` | `ON` | 找不到 liburcu 时，下载 userspace-rcu 0.14.0（校验 SHA-256）并静态编译。关闭后，找不到 liburcu 即报配置错误。 |
| `URCU_ROOT` | 空 | 已安装 liburcu 的前缀路径。 |

## 使用

```c
#include <stdio.h>
#include "maple_tree.h"

int main(void)
{
	DEFINE_MTREE(mt);
	unsigned long index = 0;
	void *entry;

	rcu_register_thread();		/* 每个使用树的线程都要注册 */

	mtree_store_range(&mt, 100, 199, xa_mk_value(1), GFP_KERNEL);
	mtree_store_range(&mt, 300, 399, xa_mk_value(2), GFP_KERNEL);

	entry = mtree_load(&mt, 150);
	printf("150 -> %lu\n", xa_to_value(entry));		/* 1 */

	mt_for_each(&mt, entry, index, ULONG_MAX)
		printf("range ending at %lu -> %lu\n", index - 1,
		       xa_to_value(entry));			/* 199, 399 */

	mtree_destroy(&mt);
	rcu_unregister_thread();
	rcu_barrier();			/* 等待经 RCU 延迟的释放完成 */
	return 0;
}
```

### 条目

- 条目类型为 `void *`。`NULL` 表示没有条目；写入 `NULL` 等于删除。
- 整数用 `xa_mk_value(n)` 存入，用 `xa_to_value()` 取出；`n` 不能超过 `LONG_MAX`。
- `malloc()` 返回的指针和 `xa_mk_value()` 生成的值都可以存入。小于 4096 且低两位为 `10` 的值是内部条目：
  - `mtree_store*()` 和 `mtree_insert*()` 拒绝不超过 1026 的这类值，返回 `-EINVAL`，并向 stderr 打印警告。更大的内部条目可以写入，例如 `XA_ZERO_ENTRY`（1030）。
  - `mtree_alloc_range()`、`mtree_alloc_rrange()`、`mtree_alloc_cyclic()` 拒绝所有小于 4096 的内部条目。
- `XA_ZERO_ENTRY` 用于占位：读取时返回 `NULL`，但该区间对 `mtree_insert()` 和空闲区间搜索不算空闲。

### 返回值

| 值 | 含义 |
| --- | --- |
| `0` | 成功。 |
| `-EINVAL` | 参数无效：`first > last`；使用了保留值；对没有 `MT_FLAGS_ALLOC_RANGE` 的树调用空闲区间搜索函数；空闲区间搜索的 `[min, max]` 比请求的大小还短。 |
| `-EEXIST` | `mtree_insert*()`：区间的一部分已被占用。 |
| `-ENOMEM` | 无法分配节点。 |
| `-EBUSY` | 空闲区间搜索：没有满足大小要求的空闲区间。 |
| `1` | `mtree_alloc_cyclic()`：回绕后分配成功。 |

## API 概览

所有函数在 `maple_tree.h` 中声明，详细说明见内核文档 [Maple Tree](https://docs.kernel.org/core-api/maple_tree.html)。

**普通 API**：写函数获取树的锁；读函数只获取 RCU 读锁，在什么条件下这就足够，见[并发模型](#并发模型)。

| 类别 | 函数 |
| --- | --- |
| 创建与销毁 | `DEFINE_MTREE()`、`mt_init()`、`mt_init_flags()`、`mtree_destroy()`、`mtree_empty()` |
| 读 | `mtree_load()`、`mt_find()`、`mt_find_after()`、`mt_next()`、`mt_prev()`、`mt_for_each()` |
| 写 | `mtree_store()`、`mtree_store_range()`、`mtree_insert()`、`mtree_insert_range()`、`mtree_erase()` |
| 空闲区间搜索 | `mtree_alloc_range()`、`mtree_alloc_rrange()`、`mtree_alloc_cyclic()` |
| 其他 | `mtree_dup()`、`mt_set_in_rcu()`、`mt_clear_in_rcu()`、`mt_height()` |

**高级 API**：通过游标（`MA_STATE()`）操作，由调用者负责加锁。

| 类别 | 函数 |
| --- | --- |
| 游标 | `MA_STATE()`、`mas_set()`、`mas_set_range()`、`mas_reset()`、`mas_pause()` |
| 读 | `mas_walk()`、`mas_find()`、`mas_find_rev()`、`mas_find_range()`、`mas_next()`、`mas_prev()`、`mas_for_each()`、`mas_for_each_rev()` |
| 写 | `mas_store()`、`mas_store_gfp()`、`mas_erase()`、`mas_preallocate()` + `mas_store_prealloc()`、`mas_nomem()`、`mas_destroy()` |
| 空闲区间搜索 | `mas_empty_area()`、`mas_empty_area_rev()`、`mas_alloc_cyclic()` |
| 加锁 | `mtree_lock()` / `mtree_unlock()`、`mas_lock()` / `mas_unlock()` |

**树的标志**（`mt_init_flags()`）：

| 标志 | 作用 |
| --- | --- |
| `MT_FLAGS_ALLOC_RANGE` | 记录每个子树中最大的空闲区间，空闲区间搜索需要此标志。内部节点的子节点数由 16 变为 10。 |
| `MT_FLAGS_USE_RCU` | RCU 模式：读线程可以与写线程并发执行。 |
| `MT_FLAGS_LOCK_EXTERN` | 由调用者用自己的锁保护这棵树，不使用内部锁。 |

## 并发模型

- **RCU 线程注册**：读函数内部调用 `rcu_read_lock()`，而 liburcu 只允许已注册的线程调用它；所有树的节点都通过 `call_rcu()` 释放。因此每个调用 maple tree 的线程都必须先调用 `rcu_register_thread()`，退出前调用 `rcu_unregister_thread()`。
- **RCU flavor**：库使用 liburcu 的默认 flavor（memb），`maple_tree.h` 通过包含 `<urcu.h>` 选定它。线程必须通过这个头文件注册。应用如果自己使用其他 flavor（`<urcu-qsbr.h>`、`<urcu-mb.h>` 等），还必须用 memb flavor 注册线程（`urcu_memb_register_thread()`）。
- **写线程**：写操作由树的锁（`pthread_mutex_t`）串行化。普通 API 自行加锁；使用高级 API 时需持有 `mas_lock()` 或调用者自己的外部锁。
- **读线程**：
  - 没有 `MT_FLAGS_USE_RCU` 时，写操作会原地修改节点。与写线程并发执行的读线程必须持有树的锁（`mtree_lock()`），调用 `mtree_load()` 时也一样。
  - 设置 `MT_FLAGS_USE_RCU` 后，普通 API 的读函数不需要加锁，可以与写线程并发执行。使用高级 API 读取时需持有 `rcu_read_lock()`。
- **内存回收**：所有树中被删除的节点都通过 `call_rcu()` 在宽限期结束后释放。进程退出前调用 `rcu_barrier()`，等待这些释放完成。
- **fork()**：进程调用 `fork()` 后如果不立即 `exec()`，必须遵守 liburcu 的规则：fork 前调用 `call_rcu_before_fork()`，父进程中调用 `call_rcu_after_fork_parent()`，子进程中调用 `call_rcu_after_fork_child()`。详见 liburcu README 的 "Interaction with fork()" 一节。
- **mtree_dup()**：先锁新树，再锁源树。`mtree_dup(a, b)` 和 `mtree_dup(b, a)` 并发执行时可能死锁。
- **持锁期间的分配**：写操作需要内存且分配标志允许阻塞（`GFP_KERNEL`）时，树会释放锁、分配内存，然后重试。如果需要在持锁期间写入且不分配内存，先用 `mas_preallocate()` 预分配，再用 `mas_store_prealloc()` 写入。

## 与内核环境的差异

| 项目 | 用户态行为 |
| --- | --- |
| 初始化 | 不需要。`maple_tree_init()` 保留为空函数。 |
| 树的锁 | `pthread_mutex_t`。树会释放锁后用 `GFP_KERNEL` 分配内存，因此需要可睡眠的锁。 |
| RCU | liburcu 的默认 flavor（memb）。 |
| 节点内存 | 节点 256 字节，用 `posix_memalign()` 按 256 字节对齐分配；节点指针的低 8 位用于编码节点类型。节点大小由编译期断言检查。 |
| 分配标志 | `GFP_KERNEL`、`GFP_NOWAIT`、`GFP_ATOMIC` 都由 `posix_memalign()` 满足。带 `__GFP_NOFAIL` 的分配失败时进程终止。 |
| lockdep | 不可用。内部的持锁检查恒为真，与内核关闭 `CONFIG_LOCKDEP` 时一致。`mt_set_external_lock()` 为空操作。 |
| tracepoint、`EXPORT_SYMBOL` | 已删除。 |
| 头文件命名空间 | `maple_tree.h` 包含 `<urcu.h>`，因此包含它也会引入 liburcu 的宏以及 `<urcu.h>` 间接包含的全部内容，其中有 `SYS_*` 系统调用号。maple tree 自身的名字沿用内核拼写，没有统一前缀：`mt_*`、`mtree_*`、`mas_*`、`ma_*`、`MT_*`，`maple_dense`、`wr_append` 这类枚举值，`gfp_t`、`GFP_*`、`__GFP_*`，以及值条目函数 `xa_mk_value()`、`xa_to_value()`、`xa_is_value()`、`XA_ZERO_ENTRY`、`xa_is_zero()`。内核辅助宏（`likely`、`min`、`WARN_ON` 等）只在 `maple_tree.c` 内部可见。 |

## 构建与测试

```sh
cmake -S . -B build [-DURCU_ROOT=/opt/urcu]
cmake --build build -j
ctest --test-dir build --output-on-failure
```

| 测试 | 内容 |
| --- | --- |
| `maple_test` | 内核测试套件（`tools/testing/radix-tree/maple.c` 和 `lib/test_maple_tree.c`）：API 测试、用 `mt_validate()` 做的结构检查、43 组操作序列重放、多线程 RCU 读，以及分配失败注入（不可阻塞的分配默认失败，只有 `mt_set_non_kernel()` 给出的次数可以成功，用来覆盖重试路径）。该测试开启调试代码编译。任一检查失败或退出时仍有未释放的节点，测试即失败。 |
| `api_test` | 只通过 `maple_tree.h` 使用库：基本操作、区间、迭代、空闲区间搜索、`mtree_dup()`、预分配、外部锁，以及 4 个 RCU 读线程与 1 个写线程并发。内存泄漏由 LeakSanitizer 检查。 |
| `stress_test` | 以实际发布的配置使用库，覆盖 `MT_FLAGS_USE_RCU` 与 `MT_FLAGS_ALLOC_RANGE` 的全部 4 种组合：构建并销毁 29 种规模（100 至 19700 个条目）、2 种索引间隔的树；每个随机种子执行 20000 次随机的写入、插入、删除和空闲区间分配，结果与一个数组模型逐项对比；期间开关 RCU 模式，并有 2 个读线程并发读取。用 v7.3 的代码运行时，该测试能复现上游在 v7.3 之后修复的两个节点释放缺陷。 |

`maple_test` 每次运行约 1.1 亿至 1.4 亿项检查。数量在每次运行之间会变化，原因是 RCU 读线程在写线程结束前循环执行检查。测试机器是多人共用的，开启 sanitizer 时整个 `ctest` 的用时在约 30 秒到 110 秒之间变化，原因未查明。

已验证的配置：
- GCC 13.3 和 Clang 18.1；
- sanitizer 构建、Release 构建和 `MAPLE_TREE_DEBUG=ON`；
- 系统 liburcu 和自动下载的 liburcu；
- 静态库和动态库；安装后通过 `find_package`（C++）和 pkg-config（C）使用。

`.github/workflows/ci.yml` 在每次推送和每个 pull request 时，在 GitHub Actions（Ubuntu 24.04）上运行同样的配置。

库本身在 `-Wall -Wextra` 下有 7 个 `-Wunused-parameter` 警告，没有其他警告。这 7 个都来自内核函数签名中保留的参数。

## 仓库结构

| 路径 | 行数 | 内容 | 上游来源 |
| --- | --- | --- | --- |
| `maple_tree.h` | 约 990 | 数据结构、API、内联函数 | `include/linux/maple_tree.h` |
| `maple_tree.c` | 约 7330 | 实现。开头是只在本文件内可见的内核辅助宏和节点分配器，其余部分与内核相同 | `lib/maple_tree.c` |
| `tests/maple.c` | 约 3760 | 内核的用户态测试，包含 `../maple_tree.c` 以调用内部函数 | `tools/testing/radix-tree/maple.c` |
| `tests/maple_vma_traces.h` | 约 32780 | 43 组操作序列，由 `check_erase2_sets()` 重放（上游注释：取自 KVM 场景下出错的树修改） | 从 `tools/testing/radix-tree/maple.c` 中移出 |
| `tests/test_maple_tree.c` | 约 3990 | 内核的 API 测试，被 `tests/maple.c` 包含 | `lib/test_maple_tree.c` |
| `tests/api_test.c` | 约 280 | 通过公共头文件进行的测试 | 新写 |
| `tests/stress_test.c` | 约 310 | 与模型对比的随机测试 | 新写 |
| `cmake/` | | CMake 包配置和 pkg-config 文件的模板 | 新写 |

## 版本

库的版本号在 `maple_tree.h` 中定义（`MAPLE_TREE_VERSION_MAJOR`、`_MINOR`、`_PATCH`、`_STRING`），CMake 从这里读取。`MAPLE_TREE_LINUX_VERSION` 记录代码来自哪个内核版本。

主版本号为 0 期间，每个次版本都可能改变 API 或 ABI。因此动态库的 SONAME 是 `libmaple_tree.so.<主版本>.<次版本>`，`find_package(maple_tree 0.1)` 只接受 0.1.x。每个版本都打上 `v<主版本>.<次版本>.<修订号>` 形式的 tag，并在 GitHub 的 Releases 页面发布。变更记录见 [CHANGELOG.md](CHANGELOG.md)。

## 上游版本

基于 Linux **v7.3**（commit `c03c1a14507dfaf8b856c2608f9ac216021fc222`），并加入上游在 v7.3 之后合入的 maple tree 修复及其测试（见下文）。相对内核源码的改动：

- `maple_tree.c`：删除 `EXPORT_SYMBOL`、tracepoint 和 lockdep 代码；`kmem_cache` 和 slab sheaf 接口改为同一文件内的分配器；`kfree()` 和 `kfree_rcu()` 改为节点释放函数和 `call_rcu()`。
- `maple_tree.h`：spinlock 改为 `pthread_mutex_t`；内核头文件改为 C 标准库头文件和 `<urcu.h>`；在本文件内定义 `gfp_t` 和值条目函数；增加版本宏和 `extern "C"`；为了让 C++ 能编译，`mtree_dup()` 的参数 `new` 改名，`MA_STATE()` 的初始化顺序改为与字段声明顺序一致。
- 测试：删除内核模块相关的宏，`rw_semaphore` 改为 `pthread_rwlock_t`，操作序列数组移到 `tests/maple_vma_traces.h`。

**v7.3 之后的上游修复**：截至 7.4-rc7（2026-12-16），上游在 v7.3 之后对 `lib/maple_tree.c` 有两个提交。两者都原样应用，随它们新增的两个测试移植到了 `tests/test_maple_tree.c`。除上面列出的用户态改动外，`maple_tree.c` 与上游 master 相同。

| 提交 | 修复内容 | 上游新增的测试 |
| --- | --- | --- |
| `baed735a956f` "maple_tree: fix maple_range_64 crashes in RCU mode" | 通过 `call_rcu()` 释放被移除子树的节点时的两个缺陷（见下表） | `check_range64_in_rcu()`（`0fd271230891`） |
| `e8a71f284ba7` "maple_tree: fix rcu reader NULL dereference after the tree is emptied" | RCU 读线程从已失效的节点重新开始遍历时，如果树在此期间被清空，或只剩索引 0 处的一个条目，会访问空指针 | `check_restart_no_node()`（`d46ba9f99dba`） |

`baed735a956f` 修复的缺陷只发生在设置了 `MT_FLAGS_USE_RCU`、没有设置 `MT_FLAGS_ALLOC_RANGE` 的树上。上游提交说明指出，编写该修复时，内核中没有创建这种树的使用者：所有使用 RCU 模式的地方都同时设置了 `MT_FLAGS_ALLOC_RANGE`，这种树的内部节点把元数据存放在槽位数组之外。

| 函数 | 缺陷 | 后果 |
| --- | --- | --- |
| `mt_destroy_walk()` | 子树根节点的槽位已被改写为不带类型位的节点指针之后，才清除它的元数据。节点满时，最后一个子节点指针的低 2 字节被清零。 | RCU 回调释放错误的地址，表现为无效释放、重复释放或堆损坏。 |
| `mt_free_walk()` | 把最后一个子节点之后的任何非空槽位都当成子节点。有 15 个子节点的节点在第 16 个槽位存放元数据。 | RCU 回调把元数据当作节点指针访问。 |

在 v7.3 的代码上测量，两个缺陷同时存在：

| 负载 | 崩溃次数 |
| --- | --- |
| 构建 400 种规模的树后销毁 | 400 次中 313 次 |
| 20000 次随机写入，40 个随机种子 | 40 次中 17 次，期间没有调用销毁函数 |

应用修复后，所有标志组合下都没有崩溃。

升级到新的内核版本时，对两个内核版本之间的 `lib/maple_tree.c`、`include/linux/maple_tree.h`、`lib/test_maple_tree.c`、`tools/testing/radix-tree/maple.c` 生成 diff，再手工合并。实现部分的代码大多与内核相同，因此大部分补丁可以直接应用。

## 已知限制

- **没有锁检查**：没有 lockdep，使用高级 API 时未持有所需的锁不会被检测出来。
- **只支持一种 RCU flavor**：库按 liburcu 的 memb flavor 编译，见[并发模型](#并发模型)。
- **头文件命名空间**：包含 `maple_tree.h` 会同时包含 `<urcu.h>`，API 名字没有统一前缀。
- **只支持 GNU C**：不支持 MSVC。
- **需要手工合并上游**：文件已按用户态改写，不能直接用新版内核文件覆盖。
- **上游测试代码的警告**：GCC Release（`-O3`）构建时，`tests/maple.c` 中有 `-Wmaybe-uninitialized` 警告。这段代码与内核相同：树为空时 `mas_tree_walk()` 不给区间上下界赋值。

## 许可证

GPL-2.0-or-later，与内核 maple tree 相同，全文见 [LICENSE](LICENSE)。链接本库的程序在分发时须采用与 GPL 兼容的条款。

根据源文件头部的信息，maple tree 由 Liam R. Howlett 和 Matthew Wilcox 编写（版权归 Oracle Corporation），Peng Zhang 参与了开发（版权归 ByteDance），目前在 Linux 内核中维护。
