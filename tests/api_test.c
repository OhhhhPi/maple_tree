// SPDX-License-Identifier: GPL-2.0+
/*
 * Tests of the library through maple_tree.h only, as an application uses
 * it: normal (non failure-injecting) allocation, the tree's own lock, an
 * external lock, and concurrent RCU readers.
 */
#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>

#include "maple_tree.h"

#define CHECK(cond) do {						\
	if (!(cond)) {							\
		fprintf(stderr, "%s:%d: check failed: %s\n",		\
			__FILE__, __LINE__, #cond);			\
		abort();						\
	}								\
} while (0)

static void test_basic(void)
{
	DEFINE_MTREE(mt);
	unsigned long i;

	CHECK(mtree_empty(&mt));
	for (i = 0; i < 10000; i++)
		CHECK(mtree_insert(&mt, i * 10, xa_mk_value(i), GFP_KERNEL) == 0);
	CHECK(mtree_insert(&mt, 50, xa_mk_value(0), GFP_KERNEL) == -EEXIST);

	for (i = 0; i < 10000; i++) {
		CHECK(mtree_load(&mt, i * 10) == xa_mk_value(i));
		CHECK(mtree_load(&mt, i * 10 + 1) == NULL);
	}

	/* Ranges overwrite whatever they cover. */
	CHECK(mtree_store_range(&mt, 100, 199, xa_mk_value(7), GFP_KERNEL) == 0);
	for (i = 100; i <= 199; i++)
		CHECK(mtree_load(&mt, i) == xa_mk_value(7));
	CHECK(mtree_load(&mt, 200) == xa_mk_value(20));
	CHECK(mtree_insert_range(&mt, 150, 160, xa_mk_value(1), GFP_KERNEL) == -EEXIST);

	/* Erasing any index of a range erases the whole range. */
	CHECK(mtree_erase(&mt, 150) == xa_mk_value(7));
	CHECK(mtree_load(&mt, 100) == NULL);
	CHECK(mtree_load(&mt, 199) == NULL);

	/* GFP_NOWAIT succeeds in a normal program. */
	CHECK(mtree_store(&mt, 5, xa_mk_value(5), GFP_NOWAIT) == 0);
	CHECK(mtree_load(&mt, 5) == xa_mk_value(5));

	mtree_destroy(&mt);
	CHECK(mtree_empty(&mt));
}

static void test_iterate(void)
{
	DEFINE_MTREE(mt);
	unsigned long index, count, last;
	void *entry;
	MA_STATE(mas, &mt, 0, 0);

	for (index = 1; index <= 1000; index++)
		CHECK(mtree_store_range(&mt, index * 100, index * 100 + 9,
					xa_mk_value(index), GFP_KERNEL) == 0);

	/* mt_for_each() visits every range once, in order. */
	count = 0;
	last = 0;
	index = 0;
	mt_for_each(&mt, entry, index, ULONG_MAX) {
		CHECK(xa_to_value(entry) == count + 1);
		CHECK(index > last);
		last = index;
		count++;
	}
	CHECK(count == 1000);

	/* Advanced API: forward and reverse walks report each range's bounds. */
	count = 0;
	rcu_read_lock();
	mas_for_each(&mas, entry, ULONG_MAX) {
		count++;
		CHECK(mas.index == xa_to_value(entry) * 100);
		CHECK(mas.last == mas.index + 9);
	}
	rcu_read_unlock();
	CHECK(count == 1000);

	count = 0;
	mas_set(&mas, ULONG_MAX);
	rcu_read_lock();
	while ((entry = mas_find_rev(&mas, 0)) != NULL) {
		CHECK(xa_to_value(entry) == 1000 - count);
		count++;
	}
	rcu_read_unlock();
	CHECK(count == 1000);

	/* mt_find() returns the next entry at or after an index. */
	index = 151;
	CHECK(mt_find(&mt, &index, ULONG_MAX) == xa_mk_value(2));
	CHECK(index == 210);	/* one past the end of 200-209 */

	mtree_destroy(&mt);
}

static void test_alloc_range(void)
{
	struct maple_tree mt;
	unsigned long start;

	mt_init_flags(&mt, MT_FLAGS_ALLOC_RANGE);
	CHECK(mtree_store_range(&mt, 0, 99, xa_mk_value(1), GFP_KERNEL) == 0);
	CHECK(mtree_store_range(&mt, 200, 299, xa_mk_value(2), GFP_KERNEL) == 0);

	/* Lowest gap of size 50 in [0, 1000] starts at 100. */
	CHECK(mtree_alloc_range(&mt, &start, xa_mk_value(3), 50, 0, 1000,
				GFP_KERNEL) == 0);
	CHECK(start == 100);
	/* The next one only fits after the second range. */
	CHECK(mtree_alloc_range(&mt, &start, xa_mk_value(4), 60, 0, 1000,
				GFP_KERNEL) == 0);
	CHECK(start == 300);
	/* Highest gap of size 10 below 1000. */
	CHECK(mtree_alloc_rrange(&mt, &start, xa_mk_value(5), 10, 0, 1000,
				 GFP_KERNEL) == 0);
	CHECK(start == 991);
	/* No gap of that size left. */
	CHECK(mtree_alloc_range(&mt, &start, xa_mk_value(6), 900, 0, 1000,
				GFP_KERNEL) == -EBUSY);

	mtree_destroy(&mt);
}

static void test_dup(void)
{
	DEFINE_MTREE(mt);
	DEFINE_MTREE(copy);
	unsigned long i;

	for (i = 0; i < 5000; i++)
		CHECK(mtree_store(&mt, i * 3, xa_mk_value(i), GFP_KERNEL) == 0);
	CHECK(mtree_dup(&mt, &copy, GFP_KERNEL) == 0);
	mtree_destroy(&mt);
	for (i = 0; i < 5000; i++)
		CHECK(mtree_load(&copy, i * 3) == xa_mk_value(i));
	mtree_destroy(&copy);
}

/*
 * Preallocate outside the lock, store inside it: the pattern the kernel uses
 * where it must not fail while holding a lock.
 */
static void test_prealloc(void)
{
	DEFINE_MTREE(mt);
	unsigned long i;
	MA_STATE(mas, &mt, 0, 0);

	for (i = 0; i < 1000; i++) {
		mas_set_range(&mas, i * 4, i * 4 + 1);
		CHECK(mas_preallocate(&mas, xa_mk_value(i), GFP_KERNEL) == 0);
		mtree_lock(&mt);
		mas_store_prealloc(&mas, xa_mk_value(i));
		mtree_unlock(&mt);
	}
	for (i = 0; i < 1000; i++)
		CHECK(mtree_load(&mt, i * 4 + 1) == xa_mk_value(i));
	mtree_destroy(&mt);
}

/* A tree protected by the caller's own lock (MT_FLAGS_LOCK_EXTERN). */
static void test_external_lock(void)
{
	struct maple_tree mt;
	pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
	unsigned long i;
	MA_STATE(mas, &mt, 0, 0);

	mt_init_flags(&mt, MT_FLAGS_LOCK_EXTERN);
	pthread_mutex_lock(&lock);
	for (i = 0; i < 1000; i++) {
		mas_set(&mas, i);
		CHECK(mas_store_gfp(&mas, xa_mk_value(i), GFP_KERNEL) == 0);
	}
	pthread_mutex_unlock(&lock);
	for (i = 0; i < 1000; i++)
		CHECK(mtree_load(&mt, i) == xa_mk_value(i));
	pthread_mutex_lock(&lock);
	__mt_destroy(&mt);
	pthread_mutex_unlock(&lock);
}

/*
 * RCU mode: readers walk the tree without the lock while a writer keeps
 * replacing entries.  Every index always holds one of two values; a reader
 * must never see anything else.
 */
#define RCU_RANGE	4096
#define RCU_READERS	4
#define RCU_ROUNDS	200

struct rcu_ctx {
	struct maple_tree mt;
	int stop;
	unsigned long reads;
};

static void *reader_thread(void *arg)
{
	struct rcu_ctx *ctx = arg;
	unsigned long reads = 0;

	rcu_register_thread();
	while (!__atomic_load_n(&ctx->stop, __ATOMIC_ACQUIRE)) {
		unsigned long i;

		rcu_read_lock();
		for (i = 0; i < RCU_RANGE; i++) {
			void *entry = mtree_load(&ctx->mt, i);

			CHECK(entry == xa_mk_value(i) ||
			      entry == xa_mk_value(i + RCU_RANGE));
		}
		rcu_read_unlock();
		reads++;
	}
	rcu_unregister_thread();
	__atomic_fetch_add(&ctx->reads, reads, __ATOMIC_RELAXED);
	return NULL;
}

static void test_rcu_readers(void)
{
	struct rcu_ctx ctx = { .stop = 0, .reads = 0 };
	pthread_t readers[RCU_READERS];
	unsigned long i, round;

	mt_init_flags(&ctx.mt, MT_FLAGS_USE_RCU);
	for (i = 0; i < RCU_RANGE; i++)
		CHECK(mtree_store(&ctx.mt, i, xa_mk_value(i), GFP_KERNEL) == 0);

	for (i = 0; i < RCU_READERS; i++)
		CHECK(pthread_create(&readers[i], NULL, reader_thread, &ctx) == 0);

	for (round = 0; round < RCU_ROUNDS; round++) {
		unsigned long off = (round & 1) ? 0 : RCU_RANGE;

		for (i = 0; i < RCU_RANGE; i++)
			CHECK(mtree_store(&ctx.mt, i, xa_mk_value(i + off),
					  GFP_KERNEL) == 0);
	}

	__atomic_store_n(&ctx.stop, 1, __ATOMIC_RELEASE);
	for (i = 0; i < RCU_READERS; i++)
		pthread_join(readers[i], NULL);
	CHECK(ctx.reads > 0);
	mtree_destroy(&ctx.mt);
}

int main(void)
{
	rcu_register_thread();
	maple_tree_init();

	test_basic();
	test_iterate();
	test_alloc_range();
	test_dup();
	test_prealloc();
	test_external_lock();
	test_rcu_readers();

	rcu_unregister_thread();
	/* Wait for RCU-deferred node frees; LeakSanitizer checks the rest. */
	rcu_barrier();
	printf("api_test: all tests passed\n");
	return 0;
}
