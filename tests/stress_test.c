// SPDX-License-Identifier: GPL-2.0+
/*
 * Randomised tests of the maple tree through its public header, in the
 * configuration the library is shipped in (no debug code, no allocation
 * failure injection).
 *
 * - destroy_sweep: build trees of many sizes and destroy them.  Covers the
 *   RCU-deferred destroy walk for every combination of tree flags.
 * - random_ops: random stores, inserts, erases and gap allocations, checked
 *   against a flat array that holds the expected entry of every index.
 *   RCU mode is switched on and off during the run; while it is on, reader
 *   threads load and iterate concurrently with the writer.
 *
 * Every failed check prints a message and aborts.
 */
#include "maple_tree.h"

#include <stdatomic.h>

#define CHECK(cond, ...)						\
	do {								\
		if (!(cond)) {						\
			fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__,	\
				__LINE__, #cond);			\
			fprintf(stderr, __VA_ARGS__);			\
			fprintf(stderr, "\n");				\
			abort();					\
		}							\
	} while (0)

static const unsigned int flag_sets[] = {
	0,
	MT_FLAGS_USE_RCU,
	MT_FLAGS_ALLOC_RANGE,
	MT_FLAGS_ALLOC_RANGE | MT_FLAGS_USE_RCU,
};
#define NR_FLAG_SETS (sizeof(flag_sets) / sizeof(flag_sets[0]))

static unsigned long long rng_state;

static unsigned long rnd(void)
{
	rng_state ^= rng_state << 13;
	rng_state ^= rng_state >> 7;
	rng_state ^= rng_state << 17;
	return (unsigned long)rng_state;
}

/* Sizes chosen so that the root and inner nodes end up in every fill state. */
static void destroy_sweep(void)
{
	unsigned long n, i, stride;
	unsigned int f;

	for (f = 0; f < NR_FLAG_SETS; f++) {
		for (stride = 1; stride <= 2; stride++) {
			for (n = 100; n <= 20000; n += 700) {
				struct maple_tree mt;

				mt_init_flags(&mt, flag_sets[f]);
				for (i = 0; i < n; i++)
					CHECK(mtree_store(&mt, i * stride,
							  xa_mk_value(i),
							  GFP_KERNEL) == 0,
					      "store %lu", i);
				CHECK(mtree_load(&mt, (n - 1) * stride) ==
				      xa_mk_value(n - 1), "load");
				mtree_destroy(&mt);
				/* Run the deferred frees of this tree now. */
				rcu_barrier();
			}
		}
	}
}

#define SPACE		65536UL		/* indices 0 .. SPACE - 1 are modelled */
#define ITERATIONS	20000
#define NR_READERS	2

static void *model[SPACE];
static struct maple_tree tree;
static atomic_bool readers_stop;
static atomic_bool readers_active;

static void *reader_thread(void *arg)
{
	unsigned long long seed = (unsigned long)arg * 0x9e3779b97f4a7c15ULL + 1;

	rcu_register_thread();
	while (!atomic_load(&readers_stop)) {
		unsigned long index, count;
		void *entry;

		/*
		 * The flag is checked inside the read-side critical section,
		 * so the synchronize_rcu() that follows clearing it waits for
		 * every reader that saw it set.
		 */
		rcu_read_lock();
		if (!atomic_load(&readers_active)) {
			rcu_read_unlock();
			sched_yield();
			continue;
		}
		seed ^= seed << 13;
		seed ^= seed >> 7;
		seed ^= seed << 17;
		index = seed % (SPACE + 1000);
		entry = mtree_load(&tree, index);
		CHECK(!entry || xa_is_value(entry), "load %lu returned %p",
		      index, entry);

		count = 0;
		mt_for_each(&tree, entry, index, index + 4096) {
			CHECK(xa_is_value(entry), "iteration returned %p",
			      entry);
			if (++count == 64)
				break;
		}
		rcu_read_unlock();
	}
	rcu_unregister_thread();
	return NULL;
}

static void model_store(unsigned long first, unsigned long last, void *entry)
{
	unsigned long i;

	for (i = first; i <= last && i < SPACE; i++)
		model[i] = entry;
}

static bool model_range_empty(unsigned long first, unsigned long last)
{
	unsigned long i;

	for (i = first; i <= last; i++)
		if (model[i])
			return false;
	return true;
}

/* Lowest start in [min, max] with [start, start + size - 1] empty. */
static bool model_find_gap(unsigned long size, unsigned long min,
			   unsigned long max, unsigned long *start)
{
	unsigned long i, run = 0;

	for (i = min; i <= max; i++) {
		run = model[i] ? 0 : run + 1;
		if (run == size) {
			*start = i + 1 - size;
			return true;
		}
	}
	return false;
}

static void check_against_model(void)
{
	unsigned long index = 0, i;
	void *entry;

	for (i = 0; i < SPACE; i++)
		CHECK(mtree_load(&tree, i) == model[i],
		      "index %lu: tree %p model %p", i, mtree_load(&tree, i),
		      model[i]);

	/* Iteration must report exactly the non-empty indices. */
	i = 0;
	mt_for_each(&tree, entry, index, ULONG_MAX) {
		for (; i < SPACE && !model[i]; i++)
			;
		CHECK(i < SPACE, "iteration found %p beyond the model", entry);
		CHECK(entry == model[i], "iteration at %lu: %p, model %p", i,
		      entry, model[i]);
		/* Skip the rest of this range. */
		while (i < SPACE && model[i] == entry)
			i++;
		CHECK(index == i, "range end %lu, model %lu", index, i);
	}
	for (; i < SPACE; i++)
		CHECK(!model[i], "index %lu missing from iteration", i);
}

static void random_ops(unsigned int flags, unsigned long seed)
{
	pthread_t readers[NR_READERS];
	unsigned long op, i;

	rng_state = 88172645463325252ULL + seed;
	memset(model, 0, sizeof(model));
	mt_init_flags(&tree, flags);

	/* Start from a tree of height 3. */
	for (i = 0; i < 20000; i++) {
		CHECK(mtree_store(&tree, i * 3, xa_mk_value(i), GFP_KERNEL) == 0,
		      "initial store");
		model[i * 3] = xa_mk_value(i);
	}

	atomic_store(&readers_stop, false);
	atomic_store(&readers_active, mt_in_rcu(&tree));
	for (i = 0; i < NR_READERS; i++)
		CHECK(pthread_create(&readers[i], NULL, reader_thread,
				     (void *)(i + 1)) == 0, "pthread_create");

	for (op = 1; op <= ITERATIONS; op++) {
		void *entry = xa_mk_value(op + 100000);
		unsigned long a = rnd() % SPACE, b, kind = rnd() % 100;
		int ret;

		b = a + (rnd() % 8 == 0 ? rnd() % 4000 : rnd() % 20);
		if (b >= SPACE)
			b = SPACE - 1;

		if (kind < 45) {			/* store a range */
			CHECK(mtree_store_range(&tree, a, b, entry,
						GFP_KERNEL) == 0, "store");
			model_store(a, b, entry);
		} else if (kind < 70) {			/* erase a range */
			CHECK(mtree_store_range(&tree, a, b, NULL,
						GFP_KERNEL) == 0, "store NULL");
			model_store(a, b, NULL);
		} else if (kind < 85) {			/* insert */
			ret = mtree_insert_range(&tree, a, b, entry,
						 GFP_KERNEL);
			if (model_range_empty(a, b)) {
				CHECK(ret == 0, "insert [%lu, %lu]: %d", a, b,
				      ret);
				model_store(a, b, entry);
			} else {
				CHECK(ret == -EEXIST, "insert [%lu, %lu]: %d",
				      a, b, ret);
			}
		} else if (kind < 95) {			/* erase one entry */
			void *old = model[a];

			CHECK(mtree_erase(&tree, a) == old, "erase %lu", a);
			if (old) {
				/* The whole range holding the entry goes. */
				for (i = a; i < SPACE && model[i] == old; i++)
					model[i] = NULL;
				for (i = a; i-- > 0 && model[i] == old;)
					model[i] = NULL;
			}
		} else if (flags & MT_FLAGS_ALLOC_RANGE) { /* gap search */
			unsigned long size = 1 + rnd() % 64, start = 0;
			unsigned long expect;
			bool found = model_find_gap(size, a, SPACE - 1, &expect);

			ret = mtree_alloc_range(&tree, &start, entry, size, a,
						SPACE - 1, GFP_KERNEL);
			if (SPACE - 1 - a < size - 1) {
				/* [min, max] is shorter than size. */
				CHECK(ret == -EINVAL, "alloc: %d", ret);
			} else if (found) {
				CHECK(ret == 0 && start == expect,
				      "alloc size %lu from %lu: ret %d start %lu, model %lu",
				      size, a, ret, start, expect);
				model_store(start, start + size - 1, entry);
			} else {
				CHECK(ret == -EBUSY, "alloc: %d", ret);
			}
		} else {				/* toggle RCU mode */
			if (mt_in_rcu(&tree)) {
				atomic_store(&readers_active, false);
				mt_clear_in_rcu(&tree);
				/* Wait for readers that saw the flag set. */
				synchronize_rcu();
			} else {
				mt_set_in_rcu(&tree);
				atomic_store(&readers_active, true);
			}
		}

		if (op % 2000 == 0)
			check_against_model();
	}

	check_against_model();
	atomic_store(&readers_stop, true);
	for (i = 0; i < NR_READERS; i++)
		pthread_join(readers[i], NULL);
	mtree_destroy(&tree);
	rcu_barrier();
}

int main(void)
{
	unsigned long seed;
	unsigned int f;

	rcu_register_thread();

	destroy_sweep();
	printf("stress_test: destroy_sweep passed\n");

	for (f = 0; f < NR_FLAG_SETS; f++)
		for (seed = 1; seed <= 3; seed++)
			random_ops(flag_sets[f], seed);
	printf("stress_test: random_ops passed\n");

	rcu_unregister_thread();
	rcu_barrier();
	printf("stress_test: all tests passed\n");
	return 0;
}
