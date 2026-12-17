// SPDX-License-Identifier: GPL-2.0+
/*
 * maple_tree.c: Userspace testing for maple tree test-suite
 * Copyright (c) 2018-2022 Oracle Corporation
 * Author: Liam R. Howlett <liam@infradead.org>
 *
 * Any tests that require internal knowledge of the tree or threads and other
 * difficult to handle in kernel tests.
 */

/*
 * Userspace port of tools/testing/radix-tree/maple.c from Linux v7.3.
 * Includes the implementation so that tests can reach internal functions.
 */
#define CONFIG_DEBUG_MAPLE_TREE	/* MT_BUG_ON() counts checks, aborts on failure */
#define MAPLE_TREE_TEST		/* allocation-failure injection */

#include <assert.h>
#include <pthread.h>
#include <time.h>
#include <unistd.h>

#include "../maple_tree.c"

#define noinline		__attribute__((__noinline__))
#define ARRAY_SIZE(arr)		(sizeof(arr) / sizeof((arr)[0]))
#define printk			printf

#include "test_maple_tree.c"

#define RCU_RANGE_COUNT 1000
#define RCU_MT_BUG_ON(test, y) {if (y) { test->stop = true; } MT_BUG_ON(test->mt, y); }

struct rcu_test_struct2 {
	struct maple_tree *mt;

	bool start;
	bool stop;
	unsigned int thread_count;

	unsigned int seen_toggle;
	unsigned int seen_added;
	unsigned int seen_modified;
	unsigned int seen_deleted;
	int pause;

	unsigned long index[RCU_RANGE_COUNT];
	unsigned long last[RCU_RANGE_COUNT];
	pthread_mutex_t dump;
};

struct rcu_test_struct3 {
	struct maple_tree *mt;
	unsigned long index;
	unsigned long last;
	bool stop;
};

struct rcu_reader_struct {
	unsigned int id;
	int mod;
	int del;
	int flip;
	int add;
	int next;
	struct rcu_test_struct2 *test;
};

/*
 * Check erasing including RCU.
 */
static noinline void check_erase(struct maple_tree *mt, unsigned long index,
		void *ptr)
{
	MT_BUG_ON(mt, mtree_test_erase(mt, index) != ptr);
}

#define erase_check_load(mt, i) check_load(mt, set[i], entry[i%2])
#define erase_check_insert(mt, i) check_insert(mt, set[i], entry[i%2])
#define erase_check_erase(mt, i) check_erase(mt, set[i], entry[i%2])

static noinline void check_erase_testset(struct maple_tree *mt)
{
	static const unsigned long set[] = { 5015, 5014, 5017, 25, 1000,
					     1001, 1002, 1003, 1005, 0,
					     6003, 6002, 6008, 6012, 6015,
					     7003, 7002, 7008, 7012, 7015,
					     8003, 8002, 8008, 8012, 8015,
					     9003, 9002, 9008, 9012, 9015,
					     10003, 10002, 10008, 10012, 10015,
					     11003, 11002, 11008, 11012, 11015,
					     12003, 12002, 12008, 12012, 12015,
					     13003, 13002, 13008, 13012, 13015,
					     14003, 14002, 14008, 14012, 14015,
					     15003, 15002, 15008, 15012, 15015,
					   };


	void *ptr = &check_erase_testset;
	void *entry[2] = { ptr, mt };
	void *root_node;


	rcu_register_thread();
	mt_set_in_rcu(mt);
	for (int i = 0; i < 4; i++)
		erase_check_insert(mt, i);
	for (int i = 0; i < 4; i++)
		erase_check_load(mt, i);

	mt_set_non_kernel(2);
	erase_check_erase(mt, 1);
	erase_check_load(mt, 0);
	check_load(mt, set[1], NULL);
	for (int i = 2; i < 4; i++)
		erase_check_load(mt, i);


	erase_check_erase(mt, 2);
	erase_check_load(mt, 0);
	check_load(mt, set[1], NULL);
	check_load(mt, set[2], NULL);

	erase_check_insert(mt, 1);
	erase_check_insert(mt, 2);

	for (int i = 0; i < 4; i++)
		erase_check_load(mt, i);

	/* Check erase and load without an allocation. */
	erase_check_load(mt, 3);
	erase_check_erase(mt, 1);
	erase_check_load(mt, 0);
	check_load(mt, set[1], NULL);
	for (int i = 2; i < 4; i++)
		erase_check_load(mt, i);

	/*
	 * Set the newly erased node.  This will produce a different allocated
	 * node to avoid busy slots.
	 */
	root_node = mt->ma_root;
	erase_check_insert(mt, 1);

	erase_check_load(mt, 0);
	check_load(mt, 5016, NULL);
	erase_check_load(mt, 1);
	check_load(mt, 5013, NULL);
	erase_check_load(mt, 2);
	check_load(mt, 5018, NULL);
	erase_check_load(mt, 3);

	erase_check_erase(mt, 2); /* erase 5017 to check append */
	erase_check_load(mt, 0);
	check_load(mt, 5016, NULL);
	erase_check_load(mt, 1);
	check_load(mt, 5013, NULL);
	check_load(mt, set[2], NULL);
	check_load(mt, 5018, NULL);

	erase_check_load(mt, 3);

	root_node = mt->ma_root;
	erase_check_insert(mt, 2);

	erase_check_load(mt, 0);
	check_load(mt, 5016, NULL);
	erase_check_load(mt, 1);
	check_load(mt, 5013, NULL);
	erase_check_load(mt, 2);
	check_load(mt, 5018, NULL);
	erase_check_load(mt, 3);

	mt_set_non_kernel(1);
	erase_check_erase(mt, 2); /* erase 5017 to check append */
	erase_check_load(mt, 0);
	check_load(mt, 5016, NULL);
	check_load(mt, set[2], NULL);
	erase_check_erase(mt, 0); /* erase 5015 to check append */
	check_load(mt, set[0], NULL);
	check_load(mt, 5016, NULL);
	erase_check_insert(mt, 4); /* 1000 < Should not split. */
	check_load(mt, set[0], NULL);
	check_load(mt, 5016, NULL);
	erase_check_load(mt, 1);
	check_load(mt, 5013, NULL);
	check_load(mt, set[2], NULL);
	check_load(mt, 5018, NULL);
	erase_check_load(mt, 4);
	check_load(mt, 999, NULL);
	check_load(mt, 1001, NULL);
	erase_check_load(mt, 4);
	if (mt_in_rcu(mt))
		MT_BUG_ON(mt, root_node == mt->ma_root);
	else
		MT_BUG_ON(mt, root_node != mt->ma_root);

	/* Should not have split. */
	MT_BUG_ON(mt, !mte_is_leaf(mt->ma_root));


	/* Coalesce testing */
	erase_check_insert(mt, 0);
	erase_check_insert(mt, 2);

	for (int i = 5; i < 25; i++) {
		erase_check_insert(mt, i);
		for (int j = i; j >= 0; j--)
			erase_check_load(mt, j);
	}

	erase_check_erase(mt, 14); /*6015 */
	for (int i = 0; i < 25; i++) {
		if (i == 14)
			check_load(mt, set[i], NULL);
		else
			erase_check_load(mt, i);
	}
	erase_check_erase(mt, 16); /*7002 */
	for (int i = 0; i < 25; i++) {
		if (i == 16 || i == 14)
			check_load(mt, set[i], NULL);
		else
			erase_check_load(mt, i);
	}


	mt_set_non_kernel(1);
	erase_check_erase(mt, 13); /*6012 */
	for (int i = 0; i < 25; i++) {
		if (i == 16 || i == 14 || i == 13)
			check_load(mt, set[i], NULL);
		else
			erase_check_load(mt, i);
	}

	erase_check_erase(mt, 15); /*7003 */
	for (int i = 0; i < 25; i++) {
		if (i <= 16 && i >= 13)
			check_load(mt, set[i], NULL);
		else
			erase_check_load(mt, i);
	}

	mt_set_non_kernel(2);
	erase_check_erase(mt, 17); /*7008 *should* cause coalesce. */
	for (int i = 0; i < 25; i++) {
		if (i <= 17 && i >= 13)
			check_load(mt, set[i], NULL);
		else
			erase_check_load(mt, i);
	}

	erase_check_erase(mt, 18); /*7012 */
	for (int i = 0; i < 25; i++) {
		if (i <= 18 && i >= 13)
			check_load(mt, set[i], NULL);
		else
			erase_check_load(mt, i);
	}

	mt_set_non_kernel(2);
	erase_check_erase(mt, 19); /*7015 */
	for (int i = 0; i < 25; i++) {
		if (i <= 19 && i >= 13)
			check_load(mt, set[i], NULL);
		else
			erase_check_load(mt, i);
	}

	erase_check_erase(mt, 20); /*8003 */
	for (int i = 0; i < 25; i++) {
		if (i <= 20 && i >= 13)
			check_load(mt, set[i], NULL);
		else
			erase_check_load(mt, i);
	}

	erase_check_erase(mt, 21); /*8002 */
	for (int i = 0; i < 25; i++) {
		if (i <= 21 && i >= 13)
			check_load(mt, set[i], NULL);
		else
			erase_check_load(mt, i);
	}

	mt_set_non_kernel(2);
	erase_check_erase(mt, 22); /*8008 */
	for (int i = 0; i < 25; i++) {
		if (i <= 22 && i >= 13)
			check_load(mt, set[i], NULL);
		else
			erase_check_load(mt, i);
	}
	for (int i = 23; i < 25; i++)
		erase_check_erase(mt, i);

	for (int i = 0; i < 25; i++) {
		if (i <= 25 && i >= 13)
			check_load(mt, set[i], NULL);
		else
			erase_check_load(mt, i);
	}

	/* Shrinking tree test. */

	for (int i = 13; i < ARRAY_SIZE(set); i++)
		erase_check_insert(mt, i);

	mt_set_non_kernel(99);
	for (int i = 18; i < ARRAY_SIZE(set); i++) {
		erase_check_erase(mt, i);
		for (int j = 0; j < ARRAY_SIZE(set); j++) {
			if (j < 18 || j > i)
				erase_check_load(mt, j);
			else
				check_load(mt, set[j], NULL);
		}
	}
	mt_set_non_kernel(35);
	for (int i = 0; i < 18; i++) {
		erase_check_erase(mt, i);
		for (int j = 0; j < ARRAY_SIZE(set); j++) {
			if (j < 18 && j > i)
				erase_check_load(mt, j);
			else
				check_load(mt, set[j], NULL);
		}
	}
	erase_check_insert(mt, 8);
	erase_check_insert(mt, 9);
	erase_check_erase(mt, 8);
	rcu_unregister_thread();
}

/* End of erase testing */

/* VM Generated Crashes - uses its own tree walk for verification */
#define erase_check_store_range(mt, a, i, ptr) mtree_test_store_range(mt, \
						a[(i)], a[(i + 1)], ptr)
#define STORE 1
#define SNULL 2
#define ERASE 3
#define ec_type_str(x) \
	(((x) == STORE) ? \
	  "STORE" : \
		  (((x) == SNULL) ? \
		  "SNULL" : "ERASE") \
	)
#define check_erase2_debug 0

/* Calculate the overwritten entries. */
int mas_ce2_over_count(struct ma_state *mas_start, struct ma_state *mas_end,
		      void *s_entry, unsigned long s_min,
		      void *e_entry, unsigned long e_max,
		      const unsigned long *set, int i, bool null_entry)
{
	int count = 0, span = 0;
	unsigned long retry = 0;
	void *entry;
	struct ma_state tmp;


	/* count slots */
	memcpy(&tmp, mas_start, sizeof(tmp));
	entry = mas_next(&tmp, mas_end->last);
	while (entry) {
		BUG_ON(retry > 50); /* stop infinite retry on testing. */
		if (xa_is_zero(s_entry)) {
			retry++;
			continue;
		}
		count++;
		span++;
		entry = mas_next(&tmp, mas_end->last);
	}

	if (null_entry) {
		/* Check splitting end. */
		if (e_entry && (e_max > mas_end->last))
			count--;

		/* check overwrite of entire start */
		if (s_entry && (s_min == mas_start->index))
			count++;
	} else { /* !null_entry (store) */
		bool esplit = e_max > mas_end->last;
		bool ssplit = s_min != mas_start->index;

		if (s_entry && e_entry) {
			if (esplit && ssplit)
				count--;
			else if (ssplit)
				count--;
			else if (esplit) {
				if (span)
					count--;
			}
		} else if (s_entry && !e_entry) {
			if (ssplit)
				count--;
		} else if (!s_entry && e_entry) {
			if (esplit)
				count--;
			count--;
		} else {
			count--;
		}
	}
	return count;
}

/*
 * mas_node_walk() - Walk a maple node to offset of the index.
 * @mas: The maple state
 * @type: The maple node type
 * @*range_min: Pointer to store the minimum range of the offset
 * @*range_max: Pointer to store the maximum range of the offset
 *
 * The offset will be stored in the maple state.
 *
 */
static inline void mas_node_walk(struct ma_state *mas, struct maple_node *node,
			 enum maple_type type, unsigned long *range_min,
			 unsigned long *range_max)

{
	unsigned long *pivots;
	unsigned char count;
	unsigned long prev, max;
	unsigned char offset;
	unsigned long index;

	if (unlikely(ma_is_dense(type))) {
		(*range_max) = (*range_min) = mas->index;
		if (unlikely(ma_dead_node(node)))
			return;

		mas->offset = mas->index = mas->min;
		return;
	}

	pivots = ma_pivots(node, type);
	max = pivots[0];
	if (unlikely(ma_dead_node(node)))
		return;

	offset = 0;
	prev = mas->min;
	index = mas->index;
	if (unlikely(index <= max))
		goto offset_zero;

	count = mt_pivots[type];
	while (++offset < count) {
		prev = max;
		max = pivots[offset];
		if (unlikely(ma_dead_node(node)))
			return;

		if (index <= max)
			goto offset_found;
		else if (unlikely(!max))
			goto mas_max;
	}

	prev = max;
mas_max:
	max = mas->max;
offset_found:
	prev++;
offset_zero:
	mas->offset = offset;
	if (ma_is_leaf(type)) {
		*range_max = max;
		*range_min = prev;
	} else {
		mas->max = max;
		mas->min = prev;
	}
}

/*
 * mas_descend_walk(): Locates a value and sets the mas->node and slot
 * accordingly.  range_min and range_max are set to the range which the entry is
 * valid.
 * @mas: The maple state
 * @*range_min: A pointer to store the minimum of the range
 * @*range_max: A pointer to store the maximum of the range
 *
 * Check mas->node is still valid on return of any value.
 *
 * Return: true if pointing to a valid node and offset.  False otherwise.
 */
static inline bool mas_descend_walk(struct ma_state *mas,
			unsigned long *range_min, unsigned long *range_max)
{
	struct maple_enode *next;
	struct maple_node *node;
	enum maple_type type;

	next = mas->node;
	while (true) {
		node = mte_to_node(next);
		type = mte_node_type(next);
		mas_node_walk(mas, node, type, range_min, range_max);
		next = mas_slot(mas, ma_slots(node, type), mas->offset);
		if (unlikely(ma_dead_node(node)))
			return false;

		if (unlikely(ma_is_leaf(type)))
			return true;

		/* Descend. */
		mas->node = next;
	}
	return false;
}

/*
 * mas_tree_walk() - Walk to @mas->index and set the range values.
 * @mas: The maple state.
 * @*range_min: The minimum range to be set.
 * @*range_max: The maximum range to be set.
 *
 * Ranges are only valid if there is a valid entry at @mas->index.
 *
 * Return: True if a value exists, false otherwise.
 */
static inline bool mas_tree_walk(struct ma_state *mas, unsigned long *range_min,
				 unsigned long *range_max)
{
	bool ret;

retry:
	ret = false;
	mas_start(mas);
	if (mas_is_none(mas))
		goto not_found;

	if (mas_is_ptr(mas)) {
		*range_min = *range_max = 0;
		if (!mas->index)
			return true;

		goto not_found;
	}

	ret = mas_descend_walk(mas, range_min, range_max);
	if (unlikely(mte_dead_node(mas->node))) {
		mas->status = ma_start;
		goto retry;
	}

	mas->end = mas_data_end(mas);
	return ret;

not_found:
	mas->offset = MAPLE_NODE_SLOTS;
	return false;
}

static inline void *mas_range_load(struct ma_state *mas,
	   unsigned long *range_min, unsigned long *range_max)

{
	void *entry = NULL;
	unsigned long index = mas->index;

	if (mas_is_none(mas) || mas_is_paused(mas))
		mas->status = ma_start;
retry:
	if (mas_tree_walk(mas, range_min, range_max))
		if (unlikely(mas->status == ma_root))
			return mas_root(mas);

	if (likely(mas->offset != MAPLE_NODE_SLOTS))
		entry = mas_get_slot(mas, mas->offset);

	if (mas_is_active(mas) && mte_dead_node(mas->node)) {
		mas_set(mas, index);
		goto retry;
	}

	return entry;
}

#if (ULONG_MAX > 0xffffffffUL)
static noinline void check_erase2_testset(struct maple_tree *mt,
		const unsigned long *set, unsigned long size)
{
	int entry_count = 0;
	int check = 0;
	void *foo;
	unsigned long addr = 0;
	void *s_entry = NULL, *e_entry = NULL;

	MA_STATE(mas, mt, 0, 0);

	for (int i = 0; i < size; i += 3) {
		unsigned long s_min, s_max;
		unsigned long e_min, e_max;
		void *value = NULL;

		MA_STATE(mas_start, mt, set[i+1], set[i+1]);
		MA_STATE(mas_end, mt, set[i+2], set[i+2]);
		mt_set_non_kernel(127);
#if check_erase2_debug
		pr_err("%s: %d %s %lu - %lu\n", __func__, i,
				ec_type_str(set[i]),
				set[i+1], set[i+2]);
#endif
		s_entry = mas_range_load(&mas_start, &s_min, &s_max);
		e_entry = mas_range_load(&mas_end, &e_min, &e_max);

		switch (set[i]) {
		case SNULL:
			if ((s_min == set[i+1]) && (s_max == set[i+2])) {
				if (s_entry)
					entry_count--;
			} else if ((s_min != set[i+1]) && (s_max != set[i+2])) {
				entry_count++;
			} else if ((mas_start.node != mas_end.node) ||
			   (mas_start.offset != mas_end.offset)) {
				entry_count -=
				   mas_ce2_over_count(&mas_start, &mas_end,
						    s_entry, s_min,
						    e_entry, e_max, set, i,
						    true);
			}


			erase_check_store_range(mt, set, i + 1, value);
			break;
		case STORE:
			value = xa_mk_value(set[i + 1]);
			if (mas_start.offset > mt_slot_count(mas_start.node)) {
				entry_count++; /* appending an entry. */
			} else if ((s_min == e_min) && (s_max == e_max)) {
				if (!entry_count)
					entry_count++;

				else if (s_entry) {
					if (e_max > mas_end.last)
						entry_count++;

					if (s_min < mas_start.index)
						entry_count++;

				} else {
					entry_count++;
				}
			} else {
				entry_count -=
				   mas_ce2_over_count(&mas_start, &mas_end,
						    s_entry, s_min,
						    e_entry, e_max, set, i,
						    false);
			}

			erase_check_store_range(mt, set, i + 1, value);
			break;
		case ERASE:
			if (!s_entry)
				break;
			check_erase(mt, set[i+1], xa_mk_value(set[i+1]));
			entry_count--;
			break;
		}
		mt_validate(mt);
		if (entry_count)
			MT_BUG_ON(mt, !mt_height(mt));
#if check_erase2_debug > 1
		mt_dump(mt, mt_dump_hex);
#endif
#if check_erase2_debug
		pr_err("Done\n");
#endif

		check = 0;
		addr = 0;
		mt_for_each(mt, foo, addr, ULONG_MAX) {
			check++;
#if check_erase2_debug > 2
			pr_err("mt: %lu -> %p (%d)\n", addr+1, foo, check);
#endif
			if (check > entry_count)
				break;
		}

#if check_erase2_debug > 2
		pr_err("mt_for_each %d and  count %d\n", check, entry_count);
#endif

		MT_BUG_ON(mt, check != entry_count);

		check = 0;
		addr = 0;
		mas_reset(&mas);
		mas.index = 0;
		rcu_read_lock();
		mas_for_each(&mas, foo, ULONG_MAX) {
			if (xa_is_zero(foo)) {
				if (addr == mas.index) {
					mt_dump(mas.tree, mt_dump_hex);
					pr_err("retry failed %lu - %lu\n",
						mas.index, mas.last);
					MT_BUG_ON(mt, 1);
				}
				addr = mas.index;
				continue;
			}
#if check_erase2_debug > 2
			pr_err("mas: %lu -> %p\n", mas.index, foo);
#endif
			check++;
			if (check > entry_count)
				break;
		}
		rcu_read_unlock();
#if check_erase2_debug > 2
		pr_err("mas_for_each %d and count %d\n", check, entry_count);
		mt_validate(mt);
#endif

		MT_BUG_ON(mt, check != entry_count);

		MT_BUG_ON(mt, mtree_load(mas.tree, 0) != NULL);
	}
}


/* These tests were pulled from KVM tree modifications which failed. */
#include "maple_vma_traces.h"

static noinline void check_erase2_sets(struct maple_tree *mt)
{
	void *entry;
	unsigned long start = 0;

	int count = 0;
	void *ptr = NULL;

	MA_STATE(mas, mt, 0, 0);

	mt_set_non_kernel(3);
	check_erase2_testset(mt, erase2_set, ARRAY_SIZE(erase2_set));
	mt_set_non_kernel(0);
	mtree_destroy(mt);

	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set2, ARRAY_SIZE(erase2_set2));
	start = 140735933894656;
	MT_BUG_ON(mt, !!mt_find(mt, &start, 140735933906943UL));
	mtree_destroy(mt);

	mt_set_non_kernel(2);
	mt_init_flags(mt, 0);
	check_erase2_testset(mt, erase2_set3, ARRAY_SIZE(erase2_set3));
	mt_set_non_kernel(0);
	mtree_destroy(mt);

	mt_init_flags(mt, 0);
	check_erase2_testset(mt, erase2_set4, ARRAY_SIZE(erase2_set4));
	rcu_read_lock();
	mas_for_each(&mas, entry, ULONG_MAX) {
		if (xa_is_zero(entry))
			continue;
	}
	rcu_read_unlock();
	rcu_barrier();
	mtree_destroy(mt);

	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	mt_set_non_kernel(100);
	check_erase2_testset(mt, erase2_set5, ARRAY_SIZE(erase2_set5));
	rcu_barrier();
	mt_set_non_kernel(0);
	mtree_destroy(mt);

	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set6, ARRAY_SIZE(erase2_set6));
	rcu_barrier();
	mtree_destroy(mt);

	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set7, ARRAY_SIZE(erase2_set7));
	rcu_barrier();
	mtree_destroy(mt);

	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set8, ARRAY_SIZE(erase2_set8));
	rcu_barrier();
	mtree_destroy(mt);

	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set9, ARRAY_SIZE(erase2_set9));
	rcu_barrier();
	mtree_destroy(mt);

	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set10, ARRAY_SIZE(erase2_set10));
	rcu_barrier();
	mtree_destroy(mt);

	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set11, ARRAY_SIZE(erase2_set11));
	rcu_barrier();
	mas_empty_area_rev(&mas, 12288, 140014592737280, 0x2000);
	MT_BUG_ON(mt, mas.last != 140014592573439);
	mtree_destroy(mt);

	mas_reset(&mas);
	mas.tree = mt;
	count = 0;
	mas.index = 0;
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set12, ARRAY_SIZE(erase2_set12));
	rcu_barrier();
	mas_for_each(&mas, entry, ULONG_MAX) {
		if (xa_is_zero(entry))
			continue;
		BUG_ON(count > 12);
		count++;
	}
	mtree_destroy(mt);

	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set13, ARRAY_SIZE(erase2_set13));
	mtree_erase(mt, 140373516443648);
	rcu_read_lock();
	mas_empty_area_rev(&mas, 0, 140373518663680, 4096);
	rcu_read_unlock();
	mtree_destroy(mt);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set14, ARRAY_SIZE(erase2_set14));
	rcu_barrier();
	mtree_destroy(mt);

	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set15, ARRAY_SIZE(erase2_set15));
	rcu_barrier();
	mtree_destroy(mt);

	/* erase2_set16 was to find a bug on limit updating at slot 0. */
	mt_set_non_kernel(99);
	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set16, ARRAY_SIZE(erase2_set16));
	rcu_barrier();
	mas_empty_area_rev(&mas, 4096, 139921865637888, 0x6000);
	MT_BUG_ON(mt, mas.last != 139921865547775);
	mt_set_non_kernel(0);
	mtree_destroy(mt);

	/*
	 * erase2_set17 found a bug in walking backwards and not counting nulls at
	 * the end.  This could cause a gap to be missed if the null had any
	 * size.
	 */
	mt_set_non_kernel(99);
	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set17, ARRAY_SIZE(erase2_set17));
	rcu_barrier();
	mas_empty_area_rev(&mas, 4096, 139953197334528, 0x1000);
	MT_BUG_ON(mt, mas.last != 139953197322239);
/*	MT_BUG_ON(mt, mas.index != 139953197318144); */
	mt_set_non_kernel(0);
	mtree_destroy(mt);

	/*
	 * erase2_set18 found a bug in walking backwards and not setting the max from
	 * the node, but using the parent node.  This was only an issue if the
	 * next slot in the parent had what we needed.
	 */
	mt_set_non_kernel(99);
	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set18, ARRAY_SIZE(erase2_set18));
	rcu_barrier();
	mas_empty_area_rev(&mas, 4096, 140222972858368, 2215936);
	MT_BUG_ON(mt, mas.last != 140222968475647);
	/*MT_BUG_ON(mt, mas.index != 140222966259712); */
	mt_set_non_kernel(0);
	mtree_destroy(mt);

	/*
	 * erase2_set19 found 2 bugs in prev.
	 * 1. If we hit root without finding anything, then there was an
	 *    infinite loop.
	 * 2. The first ascending wasn't using the correct slot which may have
	 *    caused missed entries.
	 */
	mt_set_non_kernel(99);
	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set19, ARRAY_SIZE(erase2_set19));
	rcu_barrier();
	mas.index = 140656779083776;
	entry = mas_find(&mas, ULONG_MAX);
	MT_BUG_ON(mt, entry != xa_mk_value(140656779083776));
	entry = mas_prev(&mas, 0);
	MT_BUG_ON(mt, entry != xa_mk_value(140656766251008));
	mt_set_non_kernel(0);
	mtree_destroy(mt);

	/*
	 * erase2_set20 found a bug in mas_may_move_gap due to the slot being
	 * overwritten during the __mas_add operation and setting it to zero.
	 */
	mt_set_non_kernel(99);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set20, ARRAY_SIZE(erase2_set20));
	rcu_barrier();
	check_load(mt, 94849009414144, NULL);
	mt_set_non_kernel(0);
	mtree_destroy(mt);

	mt_set_non_kernel(99);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set21, ARRAY_SIZE(erase2_set21));
	rcu_barrier();
	mt_validate(mt);
	mt_set_non_kernel(0);
	mtree_destroy(mt);

	mt_set_non_kernel(999);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set22, ARRAY_SIZE(erase2_set22));
	rcu_barrier();
	mt_validate(mt);
	ptr = mtree_load(mt, 140551363362816);
	MT_BUG_ON(mt, ptr == mtree_load(mt, 140551363420159));
	mt_set_non_kernel(0);
	mtree_destroy(mt);

	mt_set_non_kernel(99);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set23, ARRAY_SIZE(erase2_set23));
	rcu_barrier();
	mt_set_non_kernel(0);
	mt_validate(mt);
	mtree_destroy(mt);


	mt_set_non_kernel(99);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set24, ARRAY_SIZE(erase2_set24));
	rcu_barrier();
	mt_set_non_kernel(0);
	mt_validate(mt);
	mtree_destroy(mt);

	mt_set_non_kernel(99);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set25, ARRAY_SIZE(erase2_set25));
	rcu_barrier();
	mt_set_non_kernel(0);
	mt_validate(mt);
	mtree_destroy(mt);

	/* Split on NULL followed by delete - causes gap issues. */
	mt_set_non_kernel(99);
	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set26, ARRAY_SIZE(erase2_set26));
	rcu_barrier();
	mas_empty_area_rev(&mas, 4096, 140109042671616, 409600);
	MT_BUG_ON(mt, mas.last != 140109040959487);
	mt_set_non_kernel(0);
	mt_validate(mt);
	mtree_destroy(mt);

	/* Split on NULL followed by delete - causes gap issues. */
	mt_set_non_kernel(99);
	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set27, ARRAY_SIZE(erase2_set27));
	rcu_barrier();
	MT_BUG_ON(mt, NULL != mtree_load(mt, 140415537422336));
	mt_set_non_kernel(0);
	mt_validate(mt);
	mtree_destroy(mt);

	mt_set_non_kernel(99);
	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set28, ARRAY_SIZE(erase2_set28));
	rcu_barrier();
	mas_empty_area_rev(&mas, 4096, 139918413357056, 2097152);
	/* Search for the size of gap then align it (offset 0) */
	mas.index = (mas.last  + 1 - 2097152 - 0) & (~2093056);
	MT_BUG_ON(mt, mas.index != 139918401601536);
	mt_set_non_kernel(0);
	mt_validate(mt);
	mtree_destroy(mt);

	/* This test found issues with retry moving rebalanced nodes so the
	 * incorrect parent pivot was updated.
	 */
	mt_set_non_kernel(999);
	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set29, ARRAY_SIZE(erase2_set29));
	rcu_barrier();
	mt_set_non_kernel(0);
	mt_validate(mt);
	mtree_destroy(mt);

	/* This test found issues with deleting all entries in a node when
	 * surrounded by entries in the next nodes, then deleting the entries
	 * surrounding the node filled with deleted entries.
	 */
	mt_set_non_kernel(999);
	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set30, ARRAY_SIZE(erase2_set30));
	rcu_barrier();
	mt_set_non_kernel(0);
	mt_validate(mt);
	mtree_destroy(mt);

	/* This test found an issue with deleting all entries in a node that was
	 * the end node and mas_gap incorrectly erase2_set next = curr, and curr = prev
	 * then moved next to the left, losing data.
	 */
	mt_set_non_kernel(99);
	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set31, ARRAY_SIZE(erase2_set31));
	rcu_barrier();
	mt_set_non_kernel(0);
	mt_validate(mt);
	mtree_destroy(mt);

	mt_set_non_kernel(99);
	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set32, ARRAY_SIZE(erase2_set32));
	rcu_barrier();
	mt_set_non_kernel(0);
	mt_validate(mt);
	mtree_destroy(mt);

/*
 * mmap: empty_area_topdown: ffff88821c9cb600 Gap was found:
 *       mt 140582827569152 gap_end 140582869532672
 * mmap: window was 140583656296448 - 4096 size 134217728
 * mmap: mas.min 94133881868288 max 140582961786879 mas.last 140582961786879
 * mmap: mas.index 140582827569152 align mask 0 offset 0
 * mmap: rb_find_vma find on
 *	140582827569152 => ffff88821c5bad00 (ffff88821c5bad00)
 */

	/* move gap failed due to an entirely empty node */
	mt_set_non_kernel(99);
	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set33, ARRAY_SIZE(erase2_set33));
	rcu_barrier();
	mas_empty_area_rev(&mas, 4096, 140583656296448, 134217728);
	MT_BUG_ON(mt, mas.last != 140583003750399);
	mt_set_non_kernel(0);
	mt_validate(mt);
	mtree_destroy(mt);

	/*
	 * Incorrect gap in tree caused by mas_prev not setting the limits
	 * correctly while walking down.
	 */
	mt_set_non_kernel(99);
	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set34, ARRAY_SIZE(erase2_set34));
	rcu_barrier();
	mt_set_non_kernel(0);
	mt_validate(mt);
	mtree_destroy(mt);

	/* Empty leaf at the end of a parent caused incorrect gap. */
	mt_set_non_kernel(99);
	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set35, ARRAY_SIZE(erase2_set35));
	rcu_barrier();
	mt_set_non_kernel(0);
	mt_validate(mt);
	mtree_destroy(mt);

	mt_set_non_kernel(99);
	/* Empty leaf at the end of a parent caused incorrect gap. */
	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set36, ARRAY_SIZE(erase2_set36));
	rcu_barrier();
	mt_set_non_kernel(0);
	mt_validate(mt);
	mtree_destroy(mt);

	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set37, ARRAY_SIZE(erase2_set37));
	rcu_barrier();
	MT_BUG_ON(mt, NULL != mtree_load(mt, 94637033459712));
	mt_validate(mt);
	mtree_destroy(mt);

	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set38, ARRAY_SIZE(erase2_set38));
	rcu_barrier();
	MT_BUG_ON(mt, NULL != mtree_load(mt, 94637033459712));
	mt_validate(mt);
	mtree_destroy(mt);

	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set39, ARRAY_SIZE(erase2_set39));
	rcu_barrier();
	mt_validate(mt);
	mtree_destroy(mt);

	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set40, ARRAY_SIZE(erase2_set40));
	rcu_barrier();
	mt_validate(mt);
	mtree_destroy(mt);

	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set41, ARRAY_SIZE(erase2_set41));
	rcu_barrier();
	mt_validate(mt);
	mtree_destroy(mt);

	/* move gap failed due to an entirely empty node. */
	mt_set_non_kernel(99);
	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set42, ARRAY_SIZE(erase2_set42));
	rcu_barrier();
	mas_empty_area_rev(&mas, 4096, 4052029440, 28672);
	MT_BUG_ON(mt, mas.last != 4041211903);
	mt_set_non_kernel(0);
	mt_validate(mt);
	mtree_destroy(mt);

	/* gap calc off by one */
	mt_set_non_kernel(99);
	mas_reset(&mas);
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	check_erase2_testset(mt, erase2_set43, ARRAY_SIZE(erase2_set43));
	rcu_barrier();
	mt_set_non_kernel(0);
	mt_validate(mt);
	mtree_destroy(mt);
}
#endif

/* End of VM testcases */

/* RCU stress testing */

/* RCU reader helper function */
static void rcu_reader_register(struct rcu_test_struct2 *test)
{
	rcu_register_thread();
	uatomic_inc(&test->thread_count);

	while (!test->start)
		usleep(test->pause * 100);
}

static void rcu_reader_setup(struct rcu_reader_struct *reader,
			     unsigned int id, struct rcu_test_struct2 *test)
{
	reader->id = id;
	reader->test = test;
	reader->mod = reader->id % 10;
	reader->del = (reader->mod + 1) % 10;
	reader->flip = (reader->mod + 2) % 10;
	reader->add = (reader->mod + 3) % 10;
	reader->next = (reader->mod + 4) % 10;
}
/* RCU reader in increasing index */
static void *rcu_reader_fwd(void *ptr)

{
	struct rcu_reader_struct *reader = (struct rcu_reader_struct *)ptr;
	struct rcu_test_struct2 *test = reader->test;
	unsigned long index = reader->id;
	bool toggled, modified, deleted, added;
	int i;
	void *entry, *prev = NULL;
	MA_STATE(mas, test->mt, 0, 0);

	rcu_reader_register(test);
	toggled = modified = deleted = added = false;

	while (!test->stop) {
		i = 0;
		/* mas_for_each ?*/
		rcu_read_lock();
		mas_set(&mas, test->index[index]);
		mas_for_each(&mas, entry, test->last[index + 9]) {
			unsigned long r_start, r_end, alt_start;
			void *expected, *alt;

			r_start = test->index[index + i];
			r_end = test->last[index + i];
			expected = xa_mk_value(r_start);

			if (i == reader->del) {
				if (!deleted) {
					alt_start = test->index[index + reader->flip];
					/* delete occurred. */
					if (mas.index == alt_start) {
						uatomic_inc(&test->seen_deleted);
						deleted = true;
					}
				}
				if (deleted) {
					i = reader->flip;
					r_start = test->index[index + i];
					r_end = test->last[index + i];
					expected = xa_mk_value(r_start);
				}
			}

			if (!added && (i == reader->add)) {
				alt_start = test->index[index + reader->next];
				if (mas.index == r_start) {
					uatomic_inc(&test->seen_added);
					added = true;
				} else if (mas.index == alt_start) {
					i = reader->next;
					r_start = test->index[index + i];
					r_end = test->last[index + i];
					expected = xa_mk_value(r_start);
				}
			}

			if (mas.index != r_start) {
				if (pthread_mutex_trylock(&test->dump) != 0) {
					rcu_read_unlock();
					goto quit;
				}
				printk("start is wrong: %lx (%lu) vs expected %lx (%lu)\n",
				       mas.index, mas.index, r_start, r_start);
				RCU_MT_BUG_ON(test, mas.index != r_start);
			}

			if (mas.last != r_end) {
				if (pthread_mutex_trylock(&test->dump) != 0) {
					rcu_read_unlock();
					goto quit;
				}
				printk("last is wrong: %lx (%lu) vs expected %lx (%lu)\n",
				       mas.last, mas.last, r_end, r_end);
				RCU_MT_BUG_ON(test, mas.last != r_end);
			}

			if (i == reader->flip) {
				alt = xa_mk_value(index + i + RCU_RANGE_COUNT);
				if (prev) {
					if (toggled && entry == expected)
						uatomic_inc(&test->seen_toggle);
					else if (!toggled && entry  == alt)
						uatomic_inc(&test->seen_toggle);
				}

				if (entry == expected)
					toggled = false;
				else if (entry == alt)
					toggled  = true;
				else {
					printk("!!%lu-%lu -> %p not %p or %p\n",
					       mas.index, mas.last, entry, expected, alt);
					RCU_MT_BUG_ON(test, 1);
				}

				prev = entry;
			} else if (i == reader->mod) {
				alt = xa_mk_value(index + i * 2 + 1 +
						  RCU_RANGE_COUNT);
				if (entry != expected) {
					if (!modified)
						uatomic_inc(&test->seen_modified);
					modified = true;
				} else {
					if (modified)
						uatomic_inc(&test->seen_modified);
					modified = false;
				}

				if (modified)
					RCU_MT_BUG_ON(test, entry != alt);

			} else {
				if (entry != expected)
					printk("!!%lu-%lu -> %p not %p\n", mas.index, mas.last, entry, expected);
				RCU_MT_BUG_ON(test, entry != expected);
			}

			i++;
		}
		rcu_read_unlock();
		usleep(test->pause);
	}

quit:
	rcu_unregister_thread();
	return NULL;
}

/* RCU reader in decreasing index */
static void *rcu_reader_rev(void *ptr)
{
	struct rcu_reader_struct *reader = (struct rcu_reader_struct *)ptr;
	struct rcu_test_struct2 *test = reader->test;
	unsigned long index = reader->id;
	bool toggled, modified, deleted, added;
	int i;
	void *prev = NULL;
	MA_STATE(mas, test->mt, 0, 0);

	rcu_reader_register(test);
	toggled = modified = deleted = added = false;


	while (!test->stop) {
		void *entry;

		i = 9;
		mas_set(&mas, test->index[index + i]);

		rcu_read_lock();
		while (i--) {
			unsigned long r_start, r_end, alt_start;
			void *expected, *alt;
			int line = __LINE__;

			entry = mas_prev(&mas, test->index[index]);
			r_start = test->index[index + i];
			r_end = test->last[index + i];
			expected = xa_mk_value(r_start);

			if (i == reader->del) {
				alt_start = test->index[index + reader->mod];
				if (mas.index == alt_start) {
					line = __LINE__;
					if (!deleted)
						uatomic_inc(&test->seen_deleted);
					deleted = true;
				}
				if (deleted) {
					line = __LINE__;
					i = reader->mod;
					r_start = test->index[index + i];
					r_end = test->last[index + i];
					expected = xa_mk_value(r_start);
				}
			}
			if (!added && (i == reader->add)) {
				alt_start = test->index[index + reader->flip];
				if (mas.index == r_start) {
					line = __LINE__;
					uatomic_inc(&test->seen_added);
					added = true;
				} else if (mas.index == alt_start) {
					line = __LINE__;
					i = reader->flip;
					r_start = test->index[index + i];
					r_end = test->last[index + i];
					expected = xa_mk_value(r_start);
				}
			}

			if (i == reader->mod)
				line = __LINE__;
			else if (i == reader->flip)
				line = __LINE__;

			if (mas.index != r_start) {
				if (pthread_mutex_trylock(&test->dump) != 0) {
					rcu_read_unlock();
					goto quit;
				}

				alt = xa_mk_value(index + i * 2 + 1 +
						  RCU_RANGE_COUNT);
				mt_dump(test->mt, mt_dump_dec);
				printk("Error: %p %lu-%lu %p != %lu-%lu %p %p line %d i %d\n",
				       mas.node, mas.index, mas.last, entry,
				       r_start, r_end, expected, alt, line, i);
			}
			RCU_MT_BUG_ON(test, mas.index != r_start);
			RCU_MT_BUG_ON(test, mas.last != r_end);

			if (i == reader->mod) {
				alt = xa_mk_value(index + i * 2 + 1 +
						  RCU_RANGE_COUNT);

				if (entry != expected) {
					if (!modified)
						uatomic_inc(&test->seen_modified);
					modified = true;
				} else {
					if (modified)
						uatomic_inc(&test->seen_modified);
					modified = false;
				}
				if (modified)
					RCU_MT_BUG_ON(test, entry != alt);


			} else if (i == reader->flip) {
				alt = xa_mk_value(index + i +
						  RCU_RANGE_COUNT);
				if (prev) {
					if (toggled && entry == expected)
						uatomic_inc(&test->seen_toggle);
					else if (!toggled && entry == alt)
						uatomic_inc(&test->seen_toggle);
				}

				if (entry == expected)
					toggled = false;
				else if (entry == alt)
					toggled = true;
				else {
					printk("%lu-%lu %p != %p or %p\n",
					       mas.index, mas.last, entry,
					       expected, alt);
					RCU_MT_BUG_ON(test, 1);
				}

				prev = entry;
			} else {
				if (entry != expected)
					printk("%lu-%lu %p != %p\n", mas.index,
					       mas.last, entry, expected);
				RCU_MT_BUG_ON(test, entry != expected);
			}
		}
		rcu_read_unlock();
		usleep(test->pause);
	}

quit:
	rcu_unregister_thread();
	return NULL;
}

static void rcu_stress_rev(struct maple_tree *mt, struct rcu_test_struct2 *test,
			   int count, struct rcu_reader_struct *test_reader)
{
	int i, j = 10000;
	bool toggle = true;

	test->start = true; /* Release the hounds! */
	usleep(5);

	while (j--) {
		toggle = !toggle;
		i = count;
		while (i--) {
			unsigned long start, end;
			struct rcu_reader_struct *this = &test_reader[i];

			/* Mod offset */
			if (j == 600) {
				start = test->index[this->id + this->mod];
				end = test->last[this->id + this->mod];
				mtree_store_range(mt, start, end,
					  xa_mk_value(this->id + this->mod * 2 +
							1 + RCU_RANGE_COUNT),
					  GFP_KERNEL);
			}

			/* Toggle */
			if (!(j % 5)) {
				start = test->index[this->id + this->flip];
				end = test->last[this->id + this->flip];
				mtree_store_range(mt, start, end,
				  xa_mk_value((toggle ? start :
							this->id + this->flip +
							RCU_RANGE_COUNT)),
					GFP_KERNEL);
			}

			/* delete */
			if (j == 400) {
				start = test->index[this->id + this->del];
				end = test->last[this->id + this->del];
				mtree_store_range(mt, start, end, NULL, GFP_KERNEL);
			}

			/* add */
			if (j == 500) {
				start = test->index[this->id + this->add];
				end = test->last[this->id + this->add];
				mtree_store_range(mt, start, end,
						  xa_mk_value(start), GFP_KERNEL);
			}
		}
		usleep(test->pause);
		/* If a test fails, don't flood the console */
		if (test->stop)
			break;
	}
}

static void rcu_stress_fwd(struct maple_tree *mt, struct rcu_test_struct2 *test,
			   int count, struct rcu_reader_struct *test_reader)
{
	int j, i;
	bool toggle = true;

	test->start = true; /* Release the hounds! */
	usleep(5);
	for (j = 0; j < 10000; j++) {
		toggle = !toggle;
		for (i = 0; i < count; i++) {
			unsigned long start, end;
			struct rcu_reader_struct *this = &test_reader[i];

			/* Mod offset */
			if (j == 600) {
				start = test->index[this->id + this->mod];
				end = test->last[this->id + this->mod];
				mtree_store_range(mt, start, end,
					  xa_mk_value(this->id + this->mod * 2 +
							1 + RCU_RANGE_COUNT),
					  GFP_KERNEL);
			}

			/* Toggle */
			if (!(j % 5)) {
				start = test->index[this->id + this->flip];
				end = test->last[this->id + this->flip];
				mtree_store_range(mt, start, end,
				  xa_mk_value((toggle ? start :
							this->id + this->flip +
							RCU_RANGE_COUNT)),
					GFP_KERNEL);
			}

			/* delete */
			if (j == 400) {
				start = test->index[this->id + this->del];
				end = test->last[this->id + this->del];
				mtree_store_range(mt, start, end, NULL, GFP_KERNEL);
			}

			/* add */
			if (j == 500) {
				start = test->index[this->id + this->add];
				end = test->last[this->id + this->add];
				mtree_store_range(mt, start, end,
						  xa_mk_value(start), GFP_KERNEL);
			}
		}
		usleep(test->pause);
		/* If a test fails, don't flood the console */
		if (test->stop)
			break;
	}
}

/*
 * This is to check:
 * 1. Range that is not ever present
 * 2. Range that is always present
 * 3. Things being added but not removed.
 * 4. Things being removed but not added.
 * 5. Things are being added and removed, searches my succeed or fail
 *
 *  This sets up two readers for every 10 entries; one forward and one reverse
 *  reading.
 */
static void rcu_stress(struct maple_tree *mt, bool forward)
{
	unsigned int count, i;
	unsigned long r, seed;
	pthread_t readers[RCU_RANGE_COUNT / 5];
	struct rcu_test_struct2 test;
	struct rcu_reader_struct test_reader[RCU_RANGE_COUNT / 5];
	void *(*function)(void *);

	/* Test setup */
	test.mt = mt;
	test.pause = 5;
	test.seen_toggle = 0;
	test.seen_deleted = 0;
	test.seen_added = 0;
	test.seen_modified = 0;
	test.thread_count = 0;
	test.start = test.stop = false;
	pthread_mutex_init(&test.dump, NULL);
	seed = time(NULL);
	srand(seed);
	for (i = 0; i < RCU_RANGE_COUNT; i++) {
		r = seed + rand();
		mtree_store_range(mt, seed, r,
				  xa_mk_value(seed), GFP_KERNEL);

		/* Record start and end of entry */
		test.index[i] = seed;
		test.last[i] = r;
		seed = 1 + r + rand() % 10;
	}

	i = count = ARRAY_SIZE(readers);
	while (i--) {
		unsigned long id;

		id = i / 2 * 10;
		if (i % 2)
			function = rcu_reader_fwd;
		else
			function = rcu_reader_rev;

		rcu_reader_setup(&test_reader[i], id, &test);
		if (pthread_create(&readers[i], NULL, *function,
				   &test_reader[i])) {
			perror("creating reader thread");
			exit(1);
		}
	}

	for (i = 0; i < ARRAY_SIZE(readers); i++) {
		struct rcu_reader_struct *this = &test_reader[i];
		int add = this->id + this->add;

		/* Remove add entries from the tree for later addition */
		mtree_store_range(mt, test.index[add], test.last[add],
				  NULL, GFP_KERNEL);
	}

	mt_set_in_rcu(mt);
	do {
		usleep(5);
	} while (test.thread_count > ARRAY_SIZE(readers));

	if (forward)
		rcu_stress_fwd(mt, &test, count, test_reader);
	else
		rcu_stress_rev(mt, &test, count, test_reader);

	test.stop = true;
	while (count--)
		pthread_join(readers[count], NULL);

	mt_validate(mt);
}


struct rcu_test_struct {
	struct maple_tree *mt;		/* the maple tree */
	int count;			/* Number of times to check value(s) */
	unsigned long index;		/* The first index to check */
	void *entry1;			/* The first entry value */
	void *entry2;			/* The second entry value */
	void *entry3;			/* The third entry value */

	bool update_2;
	bool update_3;
	unsigned long range_start;
	unsigned long range_end;
	unsigned int loop_sleep;
	unsigned int val_sleep;

	unsigned int failed;		/* failed detection for other threads */
	unsigned int seen_entry2;	/* Number of threads that have seen the new value */
	unsigned int seen_entry3;	/* Number of threads that have seen the new value */
	unsigned int seen_both;		/* Number of threads that have seen both new values */
	unsigned int seen_toggle;
	unsigned int seen_added;
	unsigned int seen_removed;
	unsigned long last;		/* The end of the range to write. */

	unsigned long removed;		/* The index of the removed entry */
	unsigned long added;		/* The index of the removed entry */
	unsigned long toggle;		/* The index of the removed entry */
	pthread_mutex_t dump;
};

static inline
int eval_rcu_entry(struct rcu_test_struct *test, void *entry, bool *update_2,
		   bool *update_3)
{
	if (entry == test->entry1)
		return 0;

	if (entry == test->entry2) {
		if (!(*update_2)) {
			uatomic_inc(&test->seen_entry2);
			*update_2 = true;
			if (update_3)
				uatomic_inc(&test->seen_both);
		}
		return 0;
	}

	if (entry == test->entry3) {
		if (!(*update_3)) {
			uatomic_inc(&test->seen_entry3);
			*update_3 = true;
			if (update_2)
				uatomic_inc(&test->seen_both);
		}
		return 0;
	}

	return 1;
}

/*
 * rcu_val() - Read a given value in the tree test->count times using the
 * regular API
 *
 * @ptr: The pointer to the rcu_test_struct
 */
static void *rcu_val(void *ptr)
{
	struct rcu_test_struct *test = (struct rcu_test_struct *)ptr;
	unsigned long count = test->count;
	bool update_2 = false;
	bool update_3 = false;
	void *entry;

	rcu_register_thread();
	while (count--) {
		usleep(test->val_sleep);
		/*
		 * No locking required, regular API locking is handled in the
		 * maple tree code
		 */
		entry = mtree_load(test->mt, test->index);
		MT_BUG_ON(test->mt, eval_rcu_entry(test, entry, &update_2,
						   &update_3));
	}
	rcu_unregister_thread();
	return NULL;
}

/*
 * rcu_loop() - Loop over a section of the maple tree, checking for an expected
 * value using the advanced API
 *
 * @ptr - The pointer to the rcu_test_struct
 */
static void *rcu_loop(void *ptr)
{
	struct rcu_test_struct *test = (struct rcu_test_struct *)ptr;
	unsigned long count = test->count;
	void *entry, *expected;
	bool update_2 = false;
	bool update_3 = false;
	MA_STATE(mas, test->mt, test->range_start, test->range_start);

	rcu_register_thread();

	/*
	 * Loop through the test->range_start - test->range_end test->count
	 * times
	 */
	while (count--) {
		usleep(test->loop_sleep);
		rcu_read_lock();
		mas_for_each(&mas, entry, test->range_end) {
			/* The expected value is based on the start range. */
			expected = xa_mk_value(mas.index ? mas.index / 10 : 0);

			/* Out of the interesting range */
			if (mas.index < test->index || mas.index > test->last) {
				if (entry != expected) {
					if (pthread_mutex_trylock(&test->dump) != 0)
						break;
					printk("\nERROR: %lx - %lx = %p not %p\n",
					       mas.index, mas.last, entry, expected);
				}
				MT_BUG_ON(test->mt, entry != expected);
				continue;
			}

			if (entry == expected)
				continue; /* Not seen. */

			/* In the interesting range */
			MT_BUG_ON(test->mt, eval_rcu_entry(test, entry,
							   &update_2,
							   &update_3));
		}
		rcu_read_unlock();
		mas_set(&mas, test->range_start);
	}

	rcu_unregister_thread();
	return NULL;
}

static noinline
void run_check_rcu(struct maple_tree *mt, struct rcu_test_struct *vals)
{

	int i;
	void *(*function)(void *);
	pthread_t readers[20];

	mt_set_in_rcu(mt);
	MT_BUG_ON(mt, !mt_in_rcu(mt));

	for (i = 0; i < ARRAY_SIZE(readers); i++) {
		if (i % 2)
			function = rcu_loop;
		else
			function = rcu_val;

		if (pthread_create(&readers[i], NULL, *function, vals)) {
			perror("creating reader thread");
			exit(1);
		}
	}

	usleep(5); /* small yield to ensure all threads are at least started. */
	mtree_store_range(mt, vals->index, vals->last, vals->entry2,
			  GFP_KERNEL);
	while (i--)
		pthread_join(readers[i], NULL);

	/* Make sure the test caught at least one update. */
	MT_BUG_ON(mt, !vals->seen_entry2);
}

static void *rcu_slot_store_reader(void *ptr)
{
	struct rcu_test_struct3 *test = ptr;
	MA_STATE(mas, test->mt, test->index, test->index);

	rcu_register_thread();

	rcu_read_lock();
	while (!test->stop) {
		mas_walk(&mas);
		/* The length of growth to both sides must be equal. */
		RCU_MT_BUG_ON(test, (test->index - mas.index) !=
				    (mas.last - test->last));
	}
	rcu_read_unlock();

	rcu_unregister_thread();
	return NULL;
}

static noinline void run_check_rcu_slot_store(struct maple_tree *mt)
{
	pthread_t readers[20];
	int range_cnt = 200, i, limit = 10000;
	unsigned long len = ULONG_MAX / range_cnt, start, end;
	struct rcu_test_struct3 test = {.stop = false, .mt = mt};

	start = range_cnt / 2 * len;
	end = start + len - 1;
	test.index = start;
	test.last = end;

	for (i = 0; i < range_cnt; i++) {
		mtree_store_range(mt, i * len, i * len + len - 1,
				  xa_mk_value(i * 100), GFP_KERNEL);
	}

	mt_set_in_rcu(mt);
	MT_BUG_ON(mt, !mt_in_rcu(mt));

	for (i = 0; i < ARRAY_SIZE(readers); i++) {
		if (pthread_create(&readers[i], NULL, rcu_slot_store_reader,
				   &test)) {
			perror("creating reader thread");
			exit(1);
		}
	}

	usleep(5);

	while (limit--) {
		/* Step by step, expand the most middle range to both sides. */
		mtree_store_range(mt, --start, ++end, xa_mk_value(100),
				  GFP_KERNEL);
	}

	test.stop = true;

	while (i--)
		pthread_join(readers[i], NULL);

	mt_validate(mt);
}

static noinline
void run_check_rcu_slowread(struct maple_tree *mt, struct rcu_test_struct *vals)
{

	int i;
	void *(*function)(void *);
	pthread_t readers[30];
	unsigned int index = vals->index;

	mt_set_in_rcu(mt);
	MT_BUG_ON(mt, !mt_in_rcu(mt));

	for (i = 0; i < ARRAY_SIZE(readers); i++) {
		if (i % 2)
			function = rcu_loop;
		else
			function = rcu_val;

		if (pthread_create(&readers[i], NULL, *function, vals)) {
			perror("creating reader thread");
			exit(1);
		}
	}

	usleep(3); /* small yield to ensure all threads are at least started. */

	while (index <= vals->last) {
		mtree_store(mt, index,
			    (index % 2 ? vals->entry2 : vals->entry3),
			    GFP_KERNEL);
		index++;
		usleep(2);
	}

	while (i--)
		pthread_join(readers[i], NULL);

	/* Make sure the test caught at least one update. */
	MT_BUG_ON(mt, !vals->seen_entry2);
	MT_BUG_ON(mt, !vals->seen_entry3);
	MT_BUG_ON(mt, !vals->seen_both);
}

static noinline void check_rcu_simulated(struct maple_tree *mt)
{
	unsigned long i, nr_entries = 1000;
	unsigned long target = 4320;
	unsigned long val = 0xDEAD;

	MA_STATE(mas_writer, mt, 0, 0);
	MA_STATE(mas_reader, mt, target, target);

	rcu_register_thread();

	mt_set_in_rcu(mt);
	mas_lock(&mas_writer);
	for (i = 0; i <= nr_entries; i++) {
		mas_writer.index = i * 10;
		mas_writer.last = i * 10 + 5;
		mas_store_gfp(&mas_writer, xa_mk_value(i), GFP_KERNEL);
	}
	mas_unlock(&mas_writer);

	/* Overwrite one entry with a new value. */
	mas_set_range(&mas_writer, target, target + 5);
	rcu_read_lock();
	MT_BUG_ON(mt, mas_walk(&mas_reader) != xa_mk_value(target/10));
	mas_lock(&mas_writer);
	mas_store_gfp(&mas_writer, xa_mk_value(val), GFP_KERNEL);
	mas_unlock(&mas_writer);
	MT_BUG_ON(mt, mas_walk(&mas_reader) != xa_mk_value(val));
	rcu_read_unlock();

	/* Restore value. */
	mas_lock(&mas_writer);
	mas_store_gfp(&mas_writer, xa_mk_value(target/10), GFP_KERNEL);
	mas_unlock(&mas_writer);
	mas_reset(&mas_reader);


	/* Overwrite 1/2 the entry */
	mas_set_range(&mas_writer, target, target + 2);
	rcu_read_lock();
	MT_BUG_ON(mt, mas_walk(&mas_reader) != xa_mk_value(target/10));
	mas_lock(&mas_writer);
	mas_store_gfp(&mas_writer, xa_mk_value(val), GFP_KERNEL);
	mas_unlock(&mas_writer);
	MT_BUG_ON(mt, mas_walk(&mas_reader) != xa_mk_value(val));
	rcu_read_unlock();


	/* Restore value. */
	mas_lock(&mas_writer);
	mas_store_gfp(&mas_writer, xa_mk_value(target/10), GFP_KERNEL);
	mas_unlock(&mas_writer);
	mas_reset(&mas_reader);

	/* Overwrite last 1/2 the entry */
	mas_set_range(&mas_writer, target + 2, target + 5);
	rcu_read_lock();
	MT_BUG_ON(mt, mas_walk(&mas_reader) != xa_mk_value(target/10));
	mas_lock(&mas_writer);
	mas_store_gfp(&mas_writer, xa_mk_value(val), GFP_KERNEL);
	mas_unlock(&mas_writer);
	MT_BUG_ON(mt, mas_walk(&mas_reader) != xa_mk_value(target/10));
	rcu_read_unlock();


	/* Restore value. */
	mas_lock(&mas_writer);
	mas_store_gfp(&mas_writer, xa_mk_value(target/10), GFP_KERNEL);
	mas_unlock(&mas_writer);
	mas_reset(&mas_reader);

	/* Overwrite more than the entry */
	mas_set_range(&mas_writer, target - 5, target + 15);
	rcu_read_lock();
	MT_BUG_ON(mt, mas_walk(&mas_reader) != xa_mk_value(target/10));
	mas_lock(&mas_writer);
	mas_store_gfp(&mas_writer, xa_mk_value(val), GFP_KERNEL);
	mas_unlock(&mas_writer);
	MT_BUG_ON(mt, mas_walk(&mas_reader) != xa_mk_value(val));
	rcu_read_unlock();

	/* Restore value. */
	mas_lock(&mas_writer);
	mas_store_gfp(&mas_writer, xa_mk_value(target/10), GFP_KERNEL);
	mas_unlock(&mas_writer);
	mas_reset(&mas_reader);

	/* Overwrite more than the node. */
	mas_set_range(&mas_writer, target - 400, target + 400);
	rcu_read_lock();
	MT_BUG_ON(mt, mas_walk(&mas_reader) != xa_mk_value(target/10));
	mas_lock(&mas_writer);
	mas_store_gfp(&mas_writer, xa_mk_value(val), GFP_KERNEL);
	mas_unlock(&mas_writer);
	MT_BUG_ON(mt, mas_walk(&mas_reader) != xa_mk_value(val));
	rcu_read_unlock();

	/* Restore value. */
	mas_lock(&mas_writer);
	mas_store_gfp(&mas_writer, xa_mk_value(target/10), GFP_KERNEL);
	mas_unlock(&mas_writer);
	mas_reset(&mas_reader);

	/* Overwrite the tree */
	mas_set_range(&mas_writer, 0, ULONG_MAX);
	rcu_read_lock();
	MT_BUG_ON(mt, mas_walk(&mas_reader) != xa_mk_value(target/10));
	mas_lock(&mas_writer);
	mas_store_gfp(&mas_writer, xa_mk_value(val), GFP_KERNEL);
	mas_unlock(&mas_writer);
	MT_BUG_ON(mt, mas_walk(&mas_reader) != xa_mk_value(val));
	rcu_read_unlock();

	/* Clear out tree & recreate it */
	mas_lock(&mas_writer);
	mas_set_range(&mas_writer, 0, ULONG_MAX);
	mas_store_gfp(&mas_writer, NULL, GFP_KERNEL);
	mas_set_range(&mas_writer, 0, 0);
	for (i = 0; i <= nr_entries; i++) {
		mas_writer.index = i * 10;
		mas_writer.last = i * 10 + 5;
		mas_store_gfp(&mas_writer, xa_mk_value(i), GFP_KERNEL);
	}
	mas_unlock(&mas_writer);

	/* next check */
	/* Overwrite one entry with a new value. */
	mas_reset(&mas_reader);
	mas_set_range(&mas_writer, target, target + 5);
	mas_set_range(&mas_reader, target, target);
	rcu_read_lock();
	MT_BUG_ON(mt, mas_walk(&mas_reader) != xa_mk_value(target/10));
	mas_prev(&mas_reader, 0);
	mas_lock(&mas_writer);
	mas_store_gfp(&mas_writer, xa_mk_value(val), GFP_KERNEL);
	mas_unlock(&mas_writer);
	MT_BUG_ON(mt, mas_next(&mas_reader, ULONG_MAX) != xa_mk_value(val));
	rcu_read_unlock();

	/* Restore value. */
	mas_lock(&mas_writer);
	mas_store_gfp(&mas_writer, xa_mk_value(target/10), GFP_KERNEL);
	mas_unlock(&mas_writer);

	/* prev check */
	/* Overwrite one entry with a new value. */
	mas_reset(&mas_reader);
	mas_set_range(&mas_writer, target, target + 5);
	mas_set_range(&mas_reader, target, target);
	rcu_read_lock();
	MT_BUG_ON(mt, mas_walk(&mas_reader) != xa_mk_value(target/10));
	mas_next(&mas_reader, ULONG_MAX);
	mas_lock(&mas_writer);
	mas_store_gfp(&mas_writer, xa_mk_value(val), GFP_KERNEL);
	mas_unlock(&mas_writer);
	MT_BUG_ON(mt, mas_prev(&mas_reader, 0) != xa_mk_value(val));
	rcu_read_unlock();

	rcu_unregister_thread();
}

static noinline void check_rcu_threaded(struct maple_tree *mt)
{
	unsigned long i, nr_entries = 1000;
	struct rcu_test_struct vals;

	vals.val_sleep = 200;
	vals.loop_sleep = 110;

	rcu_register_thread();
	for (i = 0; i <= nr_entries; i++)
		mtree_store_range(mt, i*10, i*10 + 5,
				  xa_mk_value(i), GFP_KERNEL);
	/* Store across several slots. */
	vals.count = 1000;
	vals.mt = mt;
	vals.index = 8650;
	vals.last = 8666;
	vals.entry1 = xa_mk_value(865);
	vals.entry2 = xa_mk_value(8650);
	vals.entry3 = xa_mk_value(8650);
	vals.range_start = 0;
	vals.range_end = ULONG_MAX;
	vals.seen_entry2 = 0;
	vals.seen_entry3 = 0;
	pthread_mutex_init(&vals.dump, NULL);

	run_check_rcu(mt, &vals);
	mtree_destroy(mt);

	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	for (i = 0; i <= nr_entries; i++)
		mtree_store_range(mt, i*10, i*10 + 5,
				  xa_mk_value(i), GFP_KERNEL);

	/* 4390-4395: value 439 (0x1b7) [0x36f] */
	/* Store across several slots. */
	/* Spanning store. */
	vals.count = 10000;
	vals.mt = mt;
	vals.index = 4390;
	vals.last = 4398;
	vals.entry1 = xa_mk_value(4390);
	vals.entry2 = xa_mk_value(439);
	vals.entry3 = xa_mk_value(439);
	vals.seen_entry2 = 0;
	vals.range_start = 4316;
	vals.range_end = 5035;
	run_check_rcu(mt, &vals);
	mtree_destroy(mt);

	/* Check expanding range in RCU mode */
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	run_check_rcu_slot_store(mt);
	mtree_destroy(mt);

	/* Forward writer for rcu stress */
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	rcu_stress(mt, true);
	mtree_destroy(mt);

	/* Reverse writer for rcu stress */
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	rcu_stress(mt, false);
	mtree_destroy(mt);

	/* Slow reader test with spanning store. */
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	for (i = 0; i <= nr_entries; i++)
		mtree_store_range(mt, i*10, i*10 + 5,
				  xa_mk_value(i), GFP_KERNEL);

	/* 4390-4395: value 439 (0x1b7) [0x36f] */
	/* Store across several slots. */
	/* Spanning store. */
	vals.count = 15000;
	vals.mt = mt;
	vals.index = 4390;
	vals.last = 4398;
	vals.entry1 = xa_mk_value(4390);
	vals.entry2 = xa_mk_value(439);
	vals.entry3 = xa_mk_value(4391);
	vals.seen_toggle = 0;
	vals.seen_added = 0;
	vals.seen_removed = 0;
	vals.range_start = 4316;
	vals.range_end = 5035;
	vals.removed = 4360;
	vals.added = 4396;
	vals.toggle = 4347;
	vals.val_sleep = 400;
	vals.loop_sleep = 200;
	vals.seen_entry2 = 0;
	vals.seen_entry3 = 0;
	vals.seen_both = 0;
	vals.entry3 = xa_mk_value(438);

	run_check_rcu_slowread(mt, &vals);
	rcu_unregister_thread();
}
/* End of RCU stress testing */

/* Check tree structure by depth first searching */
static void mas_dfs_preorder(struct ma_state *mas)
{

	struct maple_enode *prev;
	unsigned char end, slot = 0;
	unsigned long *pivots;

	if (mas->status == ma_start) {
		mas_start(mas);
		return;
	}

	if (mte_is_leaf(mas->node) && mte_is_root(mas->node))
		goto done;

walk_up:
	end = mas_data_end(mas);
	if (mte_is_leaf(mas->node) ||
	    (slot > end)) {
		if (mte_is_root(mas->node))
			goto done;

		slot = mte_parent_slot(mas->node) + 1;
		mas_ascend(mas);
		goto walk_up;
	}

	prev = mas->node;
	mas->node = mas_get_slot(mas, slot);
	if (!mas->node || slot > end) {
		if (mte_is_root(prev))
			goto done;

		mas->node = prev;
		slot = mte_parent_slot(mas->node) + 1;
		mas_ascend(mas);
		goto walk_up;
	}
	pivots = ma_pivots(mte_to_node(prev), mte_node_type(prev));
	mas->max = mas_safe_pivot(mas, pivots, slot, mte_node_type(prev));
	mas->min = mas_safe_min(mas, pivots, slot);

	return;
done:
	mas->status = ma_none;
}


static void check_dfs_preorder(struct maple_tree *mt)
{
	unsigned long e, count = 0, max = 1000;

	MA_STATE(mas, mt, 0, 0);

	if (MAPLE_32BIT)
		e = 37;
	else
		e = 74;

	check_seq(mt, max, false);
	do {
		count++;
		mas_dfs_preorder(&mas);
	} while (!mas_is_none(&mas));
	MT_BUG_ON(mt, count != e);
	mtree_destroy(mt);

	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	mas_reset(&mas);
	count = 0;
	if (!MAPLE_32BIT)
		e = 77;

	check_seq(mt, max, false);
	do {
		count++;
		mas_dfs_preorder(&mas);
	} while (!mas_is_none(&mas));
	/*printk("count %lu\n", count); */
	MT_BUG_ON(mt, count != e);
	mtree_destroy(mt);

	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	mas_reset(&mas);
	count = 0;
	check_rev_seq(mt, max, false);
	do {
		count++;
		mas_dfs_preorder(&mas);
	} while (!mas_is_none(&mas));
	/*printk("count %lu\n", count); */
	MT_BUG_ON(mt, count != e);
	mtree_destroy(mt);

	rcu_barrier();
	/*
	 * pr_info(" ->seq test of 0-%lu %luK in %d active (%d total)\n",
	 *	max, mt_get_alloc_size()/1024, mt_nr_allocated(),
	 *	mt_nr_tallocated());
	 */

}
/* End of depth first search tests */

/* get height of the lowest non-leaf node with free space */
static unsigned char get_vacant_height(struct ma_wr_state *wr_mas, void *entry)
{
	struct ma_state *mas = wr_mas->mas;
	char vacant_height = 0;
	enum maple_type type;
	unsigned long *pivots;
	unsigned long min = 0;
	unsigned long max = ULONG_MAX;
	unsigned char offset;

	/* start traversal */
	mas_reset(mas);
	mas_start(mas);
	if (!xa_is_node(mas_root(mas)))
		return 0;

	type = mte_node_type(mas->node);
	wr_mas->type = type;
	while (!ma_is_leaf(type)) {
		mas_node_walk(mas, mte_to_node(mas->node), type, &min, &max);
		offset = mas->offset;
		mas->end = mas_data_end(mas);
		pivots = ma_pivots(mte_to_node(mas->node), type);

		if (pivots) {
			if (offset)
				min = pivots[mas->offset - 1];
			if (offset < mas->end)
				max = pivots[mas->offset];
		}
		wr_mas->r_max = offset < mas->end ? pivots[offset] : mas->max;

		/* detect spanning write */
		if (mas_is_span_wr(wr_mas))
			break;

		if (mas->end < mt_slot_count(mas->node) - 1)
			vacant_height = mas->depth + 1;

		mas_descend(mas);
		type = mte_node_type(mas->node);
		mas->depth++;
	}

	return vacant_height;
}

static int mas_allocated(struct ma_state *mas)
{
	int total = 0;

	if (mas->alloc)
		total++;

	if (mas->sheaf)
		total += mt_sheaf_size(mas->sheaf);

	return total;
}
/* Preallocation testing */
static noinline void check_prealloc(struct maple_tree *mt)
{
	unsigned long i, max = 100;
	unsigned long allocated;
	unsigned char height;
	unsigned char vacant_height;
	struct maple_node *mn;
	void *ptr = check_prealloc;
	MA_STATE(mas, mt, 10, 20);
	MA_WR_STATE(wr_mas, &mas, ptr);

	mt_set_non_kernel(1000);
	for (i = 0; i <= max; i++)
		mtree_test_store_range(mt, i * 10, i * 10 + 5, &i);

	/* Spanning store */
	mas_set_range(&mas, 470, 500);

	mas_wr_preallocate(&wr_mas, ptr);
	MT_BUG_ON(mt, mas.store_type != wr_spanning_store);
	MT_BUG_ON(mt, mas_is_err(&mas));
	allocated = mas_allocated(&mas);
	height = mas_mt_height(&mas);
	vacant_height = get_vacant_height(&wr_mas, ptr);
	MT_BUG_ON(mt, allocated == 0);
	MT_BUG_ON(mt, allocated != 1 + (height - vacant_height) * 3);
	mas_destroy(&mas);
	allocated = mas_allocated(&mas);
	MT_BUG_ON(mt, allocated != 0);

	mas_wr_preallocate(&wr_mas, ptr);
	MT_BUG_ON(mt, mas_preallocate(&mas, ptr, GFP_KERNEL) != 0);
	allocated = mas_allocated(&mas);
	height = mas_mt_height(&mas);
	vacant_height = get_vacant_height(&wr_mas, ptr);
	MT_BUG_ON(mt, allocated == 0);
	MT_BUG_ON(mt, allocated != 1 + (height - vacant_height) * 3);
	MT_BUG_ON(mt, mas_preallocate(&mas, ptr, GFP_KERNEL) != 0);
	mas_destroy(&mas);
	allocated = mas_allocated(&mas);
	MT_BUG_ON(mt, allocated != 0);


	MT_BUG_ON(mt, mas_preallocate(&mas, ptr, GFP_KERNEL) != 0);
	allocated = mas_allocated(&mas);
	height = mas_mt_height(&mas);
	vacant_height = get_vacant_height(&wr_mas, ptr);
	MT_BUG_ON(mt, allocated != 1 + (height - vacant_height) * 3);
	mn = mas_pop_node(&mas);
	MT_BUG_ON(mt, mas_allocated(&mas) != allocated - 1);
	mn->parent = ma_parent_ptr(mn);
	ma_free_rcu(mn);
	MT_BUG_ON(mt, mas_preallocate(&mas, ptr, GFP_KERNEL) != 0);
	mas_destroy(&mas);
	allocated = mas_allocated(&mas);
	MT_BUG_ON(mt, allocated != 0);

	MT_BUG_ON(mt, mas_preallocate(&mas, ptr, GFP_KERNEL) != 0);
	allocated = mas_allocated(&mas);
	height = mas_mt_height(&mas);
	vacant_height = get_vacant_height(&wr_mas, ptr);
	MT_BUG_ON(mt, allocated != 1 + (height - vacant_height) * 3);
	mn = mas_pop_node(&mas);
	MT_BUG_ON(mt, mas_allocated(&mas) != allocated - 1);
	MT_BUG_ON(mt, mas_preallocate(&mas, ptr, GFP_KERNEL) != 0);
	mas_destroy(&mas);
	allocated = mas_allocated(&mas);
	MT_BUG_ON(mt, allocated != 0);
	mn->parent = ma_parent_ptr(mn);
	ma_free_rcu(mn);

	MT_BUG_ON(mt, mas_preallocate(&mas, ptr, GFP_KERNEL) != 0);
	allocated = mas_allocated(&mas);
	height = mas_mt_height(&mas);
	vacant_height = get_vacant_height(&wr_mas, ptr);
	MT_BUG_ON(mt, allocated != 1 + (height - vacant_height) * 3);
	mas_store_prealloc(&mas, ptr);
	MT_BUG_ON(mt, mas_allocated(&mas) != 0);

	/* Slot store does not need allocations */
	mas_set_range(&mas, 6, 9);
	MT_BUG_ON(mt, mas_preallocate(&mas, ptr, GFP_KERNEL) != 0);
	allocated = mas_allocated(&mas);
	MT_BUG_ON(mt, allocated != 0);
	mas_store_prealloc(&mas, ptr);
	MT_BUG_ON(mt, mas_allocated(&mas) != 0);

	mas_set_range(&mas, 6, 10);
	MT_BUG_ON(mt, mas_preallocate(&mas, ptr, GFP_KERNEL) != 0);
	allocated = mas_allocated(&mas);
	height = mas_mt_height(&mas);
	MT_BUG_ON(mt, allocated != 0);
	mas_store_prealloc(&mas, ptr);
	MT_BUG_ON(mt, mas_allocated(&mas) != 0);

	/* Split */
	mas_set_range(&mas, 54, 54);
	MT_BUG_ON(mt, mas_preallocate(&mas, ptr, GFP_KERNEL) != 0);
	allocated = mas_allocated(&mas);
	height = mas_mt_height(&mas);
	vacant_height = get_vacant_height(&wr_mas, ptr);
	MT_BUG_ON(mt, allocated != 1 + (height - vacant_height) * 2);
	mas_store_prealloc(&mas, ptr);
	MT_BUG_ON(mt, mas_allocated(&mas) != 0);
	mt_set_non_kernel(1);
	/* Spanning store */
	mas_set_range(&mas, 1, 100);
	MT_BUG_ON(mt, mas_preallocate(&mas, ptr, GFP_NOWAIT) == 0);
	allocated = mas_allocated(&mas);
	height = mas_mt_height(&mas);
	MT_BUG_ON(mt, allocated != 0);
	mas_destroy(&mas);


	/* Spanning store */
	MT_BUG_ON(mt, mas_preallocate(&mas, ptr, GFP_KERNEL) != 0);
	allocated = mas_allocated(&mas);
	height = mas_mt_height(&mas);
	vacant_height = get_vacant_height(&wr_mas, ptr);
	MT_BUG_ON(mt, allocated == 0);
	/*
	 * vacant height cannot be used to compute the number of nodes needed
	 * as the root contains two entries which means it is on the verge of
	 * insufficiency. The worst case full height of the tree is needed.
	 */
	MT_BUG_ON(mt, allocated != height * 3 + 1);
	mas_store_prealloc(&mas, ptr);
	MT_BUG_ON(mt, mas_allocated(&mas) != 0);
	mas_set_range(&mas, 0, 200);
	mt_set_non_kernel(1);
	MT_BUG_ON(mt, mas_preallocate(&mas, ptr, GFP_NOWAIT) == 0);
	allocated = mas_allocated(&mas);
	height = mas_mt_height(&mas);
	MT_BUG_ON(mt, allocated != 0);

	/* Chaining multiple preallocations */
	mt_set_in_rcu(mt);
	mas_set_range(&mas, 800, 805); /* Slot store, should be 0 allocations */
	MT_BUG_ON(mt, mas_preallocate(&mas, ptr, GFP_KERNEL) != 0);
	allocated = mas_allocated(&mas);
	MT_BUG_ON(mt, allocated != 0);
	mas.last = 809; /* Node store */
	MT_BUG_ON(mt, mas_preallocate(&mas, ptr, GFP_KERNEL) != 0);
	allocated = mas_allocated(&mas);
	MT_BUG_ON(mt, allocated != 1);
	mas_store_prealloc(&mas, ptr);
}
/* End of preallocation testing */

/* Spanning writes, writes that span nodes and layers of the tree */
static noinline void check_spanning_write(struct maple_tree *mt)
{
	unsigned long i, max = 5000;
	MA_STATE(mas, mt, 1200, 2380);
	struct maple_enode *enode;
	struct maple_node *pnode;

	for (i = 0; i <= max; i++)
		mtree_test_store_range(mt, i * 10, i * 10 + 5, &i);

	mtree_lock(mt);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	mas_set(&mas, 1205);
	MT_BUG_ON(mt, mas_walk(&mas) != NULL);
	mtree_unlock(mt);
	mtree_destroy(mt);

	for (i = 1; i <= max; i++)
		mtree_test_store_range(mt, i * 10, i * 10 + 5, &i);

	mtree_lock(mt);
	mas_set_range(&mas, 9, 50006); /* Will expand to 0 - ULONG_MAX */
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	mas_set(&mas, 1205);
	MT_BUG_ON(mt, mas_walk(&mas) != NULL);
	mtree_unlock(mt);
	mt_validate(mt);
	mtree_destroy(mt);

	/* Test spanning store that requires a right cousin rebalance */
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	for (i = 0; i <= max; i++)
		mtree_test_store_range(mt, i * 10, i * 10 + 5, &i);

	mas_set_range(&mas, 0, 12900); /* Spans more than 2 levels */
	mtree_lock(mt);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	mas_set(&mas, 1205);
	MT_BUG_ON(mt, mas_walk(&mas) != NULL);
	mtree_unlock(mt);
	mtree_destroy(mt);

	/* Test non-alloc tree spanning store */
	mt_init_flags(mt, 0);
	for (i = 0; i <= max; i++)
		mtree_test_store_range(mt, i * 10, i * 10 + 5, &i);

	mas_set_range(&mas, 0, 300);
	mtree_lock(mt);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	mas_set(&mas, 15);
	MT_BUG_ON(mt, mas_walk(&mas) != NULL);
	mtree_unlock(mt);
	mtree_destroy(mt);

	/* Test spanning store that requires a right sibling rebalance */
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	for (i = 0; i <= max; i++)
		mtree_test_store_range(mt, i * 10, i * 10 + 5, &i);

	mas_set_range(&mas, 0, 12865);
	mtree_lock(mt);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	mas_set(&mas, 15);
	MT_BUG_ON(mt, mas_walk(&mas) != NULL);
	mtree_unlock(mt);
	mtree_destroy(mt);

	/* Test spanning store that requires a left sibling rebalance */
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	for (i = 0; i <= max; i++)
		mtree_test_store_range(mt, i * 10, i * 10 + 5, &i);

	mas_set_range(&mas, 90, 13665);
	mtree_lock(mt);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	mas_set(&mas, 95);
	MT_BUG_ON(mt, mas_walk(&mas) != NULL);
	mtree_unlock(mt);
	mtree_destroy(mt);

	/* Test spanning store that requires a left cousin rebalance */
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	for (i = 0; i <= max; i++)
		mtree_test_store_range(mt, i * 10, i * 10 + 5, &i);

	mas_set_range(&mas, 46805, 49995);
	mtree_lock(mt);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	mas_set(&mas, 46815);
	MT_BUG_ON(mt, mas_walk(&mas) != NULL);
	mtree_unlock(mt);
	mtree_destroy(mt);

	/*
	 * Test spanning store that requires a left cousin rebalance all the way
	 * to root
	 */
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	for (i = 0; i <= max; i++)
		mtree_test_store_range(mt, i * 10, i * 10 + 5, &i);

	mas_set_range(&mas, 32395, 49995);
	mtree_lock(mt);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	mas_set(&mas, 46815);
	MT_BUG_ON(mt, mas_walk(&mas) != NULL);
	mtree_unlock(mt);
	mtree_destroy(mt);

	/*
	 * Test spanning store that requires a right cousin rebalance all the
	 * way to root
	 */
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	for (i = 0; i <= max; i++)
		mtree_test_store_range(mt, i * 10, i * 10 + 5, &i);
	mas_set_range(&mas, 38875, 43190);
	mtree_lock(mt);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	mas_set(&mas, 38900);
	MT_BUG_ON(mt, mas_walk(&mas) != NULL);
	mtree_unlock(mt);
	mtree_destroy(mt);

	/* Test spanning store ending at full node (depth 2)*/
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	for (i = 0; i <= max; i++)
		mtree_test_store_range(mt, i * 10, i * 10 + 5, &i);

	mtree_lock(mt);
	if (MAPLE_32BIT) {
		i = 47811;
		do {
			mas_set(&mas, i);
			mas_store_gfp(&mas, check_spanning_write, GFP_KERNEL);
			i++;
			mas_ascend(&mas);
		} while (mas_data_end(&mas) < mt_slot_count(mas.node) - 1);
	}

	mas_set(&mas, 47606);
	mas_store_gfp(&mas, check_spanning_write, GFP_KERNEL);
	mas_set(&mas, 47607);
	mas_store_gfp(&mas, check_spanning_write, GFP_KERNEL);
	mas_set(&mas, 47608);
	mas_store_gfp(&mas, check_spanning_write, GFP_KERNEL);
	mas_set(&mas, 47609);
	mas_store_gfp(&mas, check_spanning_write, GFP_KERNEL);
	/* Ensure the parent node is full */
	mas_ascend(&mas);
	MT_BUG_ON(mt, (mas_data_end(&mas)) != mt_slot_count(mas.node) - 1);
	mas_set_range(&mas, 11516, 48940);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	mtree_unlock(mt);
	mtree_destroy(mt);

	/* Test spanning write with many levels of no siblings */
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	for (i = 0; i <= max; i++)
		mtree_test_store_range(mt, i * 10, i * 10 + 5, &i);
	mas_set_range(&mas, 43200, 49999);
	mtree_lock(mt);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	mas_set(&mas, 43200);
	MT_BUG_ON(mt, mas_walk(&mas) != NULL);
	mtree_unlock(mt);
	mtree_destroy(mt);

	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	for (i = 0; i <= 100; i++)
		mtree_test_store_range(mt, i * 10, i * 10 + 5, &i);

	mtree_lock(mt);
	mas_set_range(&mas, 76, 875);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	mtree_unlock(mt);
	mtree_destroy(mt);

	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	for (i = 0; i <= max; i++)
		mtree_test_store_range(mt, i * 10, i * 10 + 5, &i);

	if (MAPLE_32BIT)
		i = 49750; /* 0xC25B */
	else
		i = 49835; /* 0xC2AB */

	mtree_lock(mt);
	/* Store a null across a boundary that ends in a null */
	mas_set(&mas, i); /* 0xC2AB */
	MT_BUG_ON(mt, mas_walk(&mas) == NULL);
	MT_BUG_ON(mt, mas.end != mas.offset);
	MT_BUG_ON(mt, mas_next_range(&mas, ULONG_MAX) != NULL);
	mas_set_range(&mas, i, mas.last - 1);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	mt_validate(mt);

	/* Store a null across a boundary that starts and ends in a null */
	mas_set(&mas, 49849);
	MT_BUG_ON(mt, mas_walk(&mas) != NULL);
	MT_BUG_ON(mt, mas.index != 49846);
	mas_set(&mas, 49876);
	MT_BUG_ON(mt, mas_walk(&mas) != NULL);
	MT_BUG_ON(mt, mas.last != 49879);
	mas_set_range(&mas, 49849, 49876);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	/* Results in 49846-49879: (nil) */
	MT_BUG_ON(mt, mas.index != 49846);
	MT_BUG_ON(mt, mas.last != 49879);
	mt_validate(mt);

	/* Store a null across a boundary that starts and ends next to nulls */
	mas_set(&mas, 49800);
	MT_BUG_ON(mt, mas_walk(&mas) == NULL);
	MT_BUG_ON(mt, mas.index != 49800);
	mas_set(&mas, 49815);
	MT_BUG_ON(mt, mas_walk(&mas) == NULL);
	MT_BUG_ON(mt, mas.last != 49815);
	mas_set_range(&mas, 49800, 49815);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	/* Results in 49846-49879: (nil) */
	MT_BUG_ON(mt, mas.index != 49796);
	MT_BUG_ON(mt, mas.last != 49819);
	mt_validate(mt);

	/* Store a value across a boundary that starts and ends in a null */
	mas_set(&mas, 49907);
	MT_BUG_ON(mt, mas_walk(&mas) != NULL);
	MT_BUG_ON(mt, mas.index != 49906);
	mas_set(&mas, 49928);
	MT_BUG_ON(mt, mas_walk(&mas) != NULL);
	MT_BUG_ON(mt, mas.last != 49929);
	mas_set_range(&mas, 49907, 49928);
	mas_store_gfp(&mas, check_spanning_write, GFP_KERNEL);
	MT_BUG_ON(mt, mas.index != 49907);
	MT_BUG_ON(mt, mas.last != 49928);
	mt_validate(mt);

	/* Store a value across a node boundary that causes a 3 way split */

	if (MAPLE_32BIT)
		i = 49430; /* 0xc116 */
	else
		i = 49670; /* 0xC206 */

	mas_set(&mas, i);
	MT_BUG_ON(mt, mas_walk(&mas) == NULL);
	MT_BUG_ON(mt, mas.index != i);
	MT_BUG_ON(mt, mas.end != mt_slot_count(mas.node) - 1);
	enode = mas.node;
	MT_BUG_ON(mt, mas_next_range(&mas, ULONG_MAX) != NULL);
	MT_BUG_ON(mt, mas.index != i + 6);
	MT_BUG_ON(mt, mas.end != mt_slot_count(mas.node) - 1);
	MT_BUG_ON(mt, enode == mas.node);
	mas_set_range(&mas, i + 2, i + 7);
	mas_store_gfp(&mas, check_spanning_write, GFP_KERNEL);
	MT_BUG_ON(mt, mas.index != i + 2);
	MT_BUG_ON(mt, mas.last != i + 7);
	mt_validate(mt);

	/* 2 levels of basically the same testing */

	if (MAPLE_32BIT) {
		/* 32bit needs a bit more work to fill the nodes.
		 * The two parent nodes need to be filled (they have one space
		 * vacant) without causing a split at the store locations (or
		 * the siblings).
		 */
		i = 44426;
		mas_set(&mas, i);
		mas_store_gfp(&mas, check_spanning_write, GFP_KERNEL);
		i = 45126;
		mas_set(&mas, i);
		mas_store_gfp(&mas, check_spanning_write, GFP_KERNEL);
		i = 44790;
	} else {
		/* 48950 - 48955 => ptr, 48956 - 48959 => NULL */
		i = 48950;

	}
	mas_set(&mas, i);
	MT_BUG_ON(mt, mas_walk(&mas) == NULL);
	MT_BUG_ON(mt, mas.index != i);
	MT_BUG_ON(mt, mas.end != mt_slot_count(mas.node) - 1);
	enode = mas.node;
	pnode = mte_parent(enode);
	MT_BUG_ON(mt, mas_next_range(&mas, ULONG_MAX) != NULL);
	MT_BUG_ON(mt, mas.index != i + 6);
	MT_BUG_ON(mt, mas.end != mt_slot_count(mas.node) - 1);
	MT_BUG_ON(mt, enode == mas.node);
	MT_BUG_ON(mt, pnode == mte_parent(mas.node));
	mas_set_range(&mas, i + 2, i + 8);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	mt_validate(mt);

	mtree_unlock(mt);
	mtree_destroy(mt);
	rcu_barrier();
}
/* End of spanning write testing */

/* Writes to a NULL area that are adjacent to other NULLs */
static noinline void check_null_expand(struct maple_tree *mt)
{
	unsigned long i, max = 100;
	unsigned char data_end;
	MA_STATE(mas, mt, 959, 959);

	for (i = 0; i <= max; i++)
		mtree_test_store_range(mt, i * 10, i * 10 + 5, &i);
	/* Test expanding null at start. */
	mas_lock(&mas);
	mas_walk(&mas);
	data_end = mas_data_end(&mas);
	mas_set_range(&mas, 959, 963);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	MT_BUG_ON(mt, mtree_load(mt, 963) != NULL);
	MT_BUG_ON(mt, data_end != mas_data_end(&mas));

	/* Test expanding null at end. */
	mas_set(&mas, 880);
	mas_walk(&mas);
	data_end = mas_data_end(&mas);
	mas_set_range(&mas, 884, 887);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	MT_BUG_ON(mt, mtree_load(mt, 884) != NULL);
	MT_BUG_ON(mt, mtree_load(mt, 889) != NULL);
#if ULONG_MAX > 0xffffffffUL
	MT_BUG_ON(mt, data_end != mas_data_end(&mas));
#endif

	/* Test expanding null at start and end. */
	mas_set(&mas, 890);
	mas_walk(&mas);
	data_end = mas_data_end(&mas);
	mas_set_range(&mas, 900, 905);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	MT_BUG_ON(mt, mtree_load(mt, 899) != NULL);
	MT_BUG_ON(mt, mtree_load(mt, 900) != NULL);
	MT_BUG_ON(mt, mtree_load(mt, 905) != NULL);
	MT_BUG_ON(mt, mtree_load(mt, 906) != NULL);
#if ULONG_MAX > 0xffffffffUL
	MT_BUG_ON(mt, data_end - 2 != mas_data_end(&mas));
#endif

	/* Test expanding null across multiple slots. */
	mas_set(&mas, 800);
	mas_walk(&mas);
	data_end = mas_data_end(&mas);
	mas_set_range(&mas, 810, 825);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);
	MT_BUG_ON(mt, mtree_load(mt, 809) != NULL);
	MT_BUG_ON(mt, mtree_load(mt, 810) != NULL);
	MT_BUG_ON(mt, mtree_load(mt, 825) != NULL);
	MT_BUG_ON(mt, mtree_load(mt, 826) != NULL);
#if ULONG_MAX > 0xffffffffUL
	MT_BUG_ON(mt, data_end - 4 != mas_data_end(&mas));
#endif
	mas_unlock(&mas);
}
/* End of NULL area expansions */

/* Checking for no memory is best done outside the kernel */
static noinline void check_nomem(struct maple_tree *mt)
{
	MA_STATE(ms, mt, 1, 1);

	MT_BUG_ON(mt, !mtree_empty(mt));
	/* Ensure no bypassing of allocation failures */
	mt_set_non_kernel(0);

	/* Storing something at 1 requires memory allocation */
	MT_BUG_ON(mt, mtree_insert(mt, 1, &ms, GFP_ATOMIC) != -ENOMEM);
	/* Storing something at 0 does not */
	MT_BUG_ON(mt, mtree_insert(mt, 0, &ms, GFP_ATOMIC) != 0);

	/*
	 * Simulate two threads racing; the first one fails to allocate
	 * memory to insert an entry at 1, then the second one succeeds
	 * in allocating memory to insert an entry at 2.  The first one
	 * then needs to free the node it allocated.  LeakSanitizer will
	 * notice this, as will the 'nr_allocated' debugging aid in the
	 * userspace test suite.
	 */
	mtree_lock(mt);
	mas_store(&ms, &ms); /* insert 1 -> &ms, fails. */
	MT_BUG_ON(mt, ms.node != MA_ERROR(-ENOMEM));
	mas_nomem(&ms, GFP_KERNEL); /* Node allocated in here. */
	MT_BUG_ON(mt, ms.status != ma_start);
	mtree_unlock(mt);
	MT_BUG_ON(mt, mtree_insert(mt, 2, mt, GFP_KERNEL) != 0);
	mtree_lock(mt);
	mas_store(&ms, &ms); /* insert 1 -> &ms */
	mas_nomem(&ms, GFP_KERNEL); /* Node allocated in here. */
	mtree_unlock(mt);
	mas_destroy(&ms);
	mtree_destroy(mt);
}

static noinline void check_locky(struct maple_tree *mt)
{
	MA_STATE(ms, mt, 2, 2);
	MA_STATE(reader, mt, 2, 2);

	mt_set_non_kernel(2);
	mt_set_in_rcu(mt);
	mas_lock(&ms);
	mas_store(&ms, &ms);
	mas_set_range(&ms, 1, 3);
	mas_store(&ms, &reader);
	mas_unlock(&ms);
	mt_clear_in_rcu(mt);
}

/*
 * Compares two nodes except for the addresses stored in the nodes.
 * Returns zero if they are the same, otherwise returns non-zero.
 */
static int compare_node(struct maple_enode *enode_a,
			       struct maple_enode *enode_b)
{
	struct maple_node *node_a, *node_b;
	struct maple_node a, b;
	void **slots_a, **slots_b; /* Do not use the rcu tag. */
	enum maple_type type;
	int i;

	if (((unsigned long)enode_a & MAPLE_NODE_MASK) !=
	    ((unsigned long)enode_b & MAPLE_NODE_MASK)) {
		pr_err("The lower 8 bits of enode are different.\n");
		return -1;
	}

	type = mte_node_type(enode_a);
	node_a = mte_to_node(enode_a);
	node_b = mte_to_node(enode_b);
	a = *node_a;
	b = *node_b;

	/* Do not compare addresses. */
	if (ma_is_root(node_a) || ma_is_root(node_b)) {
		a.parent = (struct maple_pnode *)((unsigned long)a.parent &
						  MA_ROOT_PARENT);
		b.parent = (struct maple_pnode *)((unsigned long)b.parent &
						  MA_ROOT_PARENT);
	} else {
		a.parent = (struct maple_pnode *)((unsigned long)a.parent &
						  MAPLE_NODE_MASK);
		b.parent = (struct maple_pnode *)((unsigned long)b.parent &
						  MAPLE_NODE_MASK);
	}

	if (a.parent != b.parent) {
		pr_err("The lower 8 bits of parents are different. %p %p\n",
			a.parent, b.parent);
		return -1;
	}

	/*
	 * If it is a leaf node, the slots do not contain the node address, and
	 * no special processing of slots is required.
	 */
	if (ma_is_leaf(type))
		goto cmp;

	slots_a = ma_slots(&a, type);
	slots_b = ma_slots(&b, type);

	for (i = 0; i < mt_slots[type]; i++) {
		if (!slots_a[i] && !slots_b[i])
			break;

		if (!slots_a[i] || !slots_b[i]) {
			pr_err("The number of slots is different.\n");
			return -1;
		}

		/* Do not compare addresses in slots. */
		((unsigned long *)slots_a)[i] &= MAPLE_NODE_MASK;
		((unsigned long *)slots_b)[i] &= MAPLE_NODE_MASK;
	}

cmp:
	/*
	 * Compare all contents of two nodes, including parent (except address),
	 * slots (except address), pivots, gaps and metadata.
	 */
	return memcmp(&a, &b, sizeof(struct maple_node));
}

/*
 * Compare two trees and return 0 if they are the same, non-zero otherwise.
 */
static int compare_tree(struct maple_tree *mt_a, struct maple_tree *mt_b)
{
	MA_STATE(mas_a, mt_a, 0, 0);
	MA_STATE(mas_b, mt_b, 0, 0);

	if (mt_a->ma_flags != mt_b->ma_flags) {
		pr_err("The flags of the two trees are different.\n");
		return -1;
	}

	mas_dfs_preorder(&mas_a);
	mas_dfs_preorder(&mas_b);

	if (mas_is_ptr(&mas_a) || mas_is_ptr(&mas_b)) {
		if (!(mas_is_ptr(&mas_a) && mas_is_ptr(&mas_b))) {
			pr_err("One is ma_root and the other is not.\n");
			return -1;
		}
		return 0;
	}

	while (!mas_is_none(&mas_a) || !mas_is_none(&mas_b)) {

		if (mas_is_none(&mas_a) || mas_is_none(&mas_b)) {
			pr_err("One is ma_none and the other is not.\n");
			return -1;
		}

		if (mas_a.min != mas_b.min ||
		    mas_a.max != mas_b.max) {
			pr_err("mas->min, mas->max do not match.\n");
			return -1;
		}

		if (compare_node(mas_a.node, mas_b.node)) {
			pr_err("The contents of nodes %p and %p are different.\n",
			       mas_a.node, mas_b.node);
			mt_dump(mt_a, mt_dump_dec);
			mt_dump(mt_b, mt_dump_dec);
			return -1;
		}

		mas_dfs_preorder(&mas_a);
		mas_dfs_preorder(&mas_b);
	}

	return 0;
}

static void mas_subtree_max_range(struct ma_state *mas)
{
	unsigned long limit = mas->max;
	MA_STATE(newmas, mas->tree, 0, 0);
	void *entry;

	mas_for_each(mas, entry, limit) {
		if (mas->last - mas->index >=
		    newmas.last - newmas.index) {
			newmas = *mas;
		}
	}

	*mas = newmas;
}

/*
 * build_full_tree() - Build a full tree.
 * @mt: The tree to build.
 * @flags: Use @flags to build the tree.
 * @height: The height of the tree to build.
 *
 * Build a tree with full leaf nodes and internal nodes. Note that the height
 * should not exceed 3, otherwise it will take a long time to build.
 * Return: zero if the build is successful, non-zero if it fails.
 */
static int build_full_tree(struct maple_tree *mt, unsigned int flags,
		int height)
{
	MA_STATE(mas, mt, 0, 0);
	unsigned long step;
	int ret = 0, cnt = 1;
	enum maple_type type;

	mt_init_flags(mt, flags);
	mtree_insert_range(mt, 0, ULONG_MAX, xa_mk_value(5), GFP_KERNEL);

	mtree_lock(mt);

	while (1) {
		mas_set(&mas, 0);
		if (mt_height(mt) < height) {
			mas.max = ULONG_MAX;
			goto store;
		}

		while (1) {
			mas_dfs_preorder(&mas);
			if (mas_is_none(&mas))
				goto unlock;

			type = mte_node_type(mas.node);
			if (mas_data_end(&mas) + 1 < mt_slots[type]) {
				mas_set(&mas, mas.min);
				goto store;
			}
		}
store:
		mas_subtree_max_range(&mas);
		step = mas.last - mas.index;
		if (step < 1) {
			ret = -1;
			goto unlock;
		}

		step /= 2;
		mas.last = mas.index + step;
		mas_store_gfp(&mas, xa_mk_value(5),
				GFP_KERNEL);
		++cnt;
	}
unlock:
	mtree_unlock(mt);

	MT_BUG_ON(mt, mt_height(mt) != height);
	/* pr_info("height:%u number of elements:%d\n", mt_height(mt), cnt); */
	return ret;
}

static noinline void check_erase_rebalance(struct maple_tree *mt)
{
	unsigned long val;
	void *enode;
	int ret;

	MA_STATE(mas, mt, 0, 0);

	/*
	 * During removal of big node, the rebalance started going too high,
	 * which resulted in too many nodes trying to be used.
	 *
	 * Create a rebalance which results in an exactly full parent (0-9) that
	 * does not need to be rebalanced.  This required two full levels,
	 * followed by an insufficient level which will be rebalanced into two
	 * nodes, finally leaves that need to be rebalanced into one node.
	 *
	 * The bugs tree:
	 * root    4      Label     R
	 *        /\               /\
	 *       9   X            F
	 *      /\   /\          /
	 *     9   X            E
	 *    /\   /\          /\
	 *   4  8             C  D
	 *  /\               /\
	 * 6  9             A  B
	 * ^ becomes 5 with the write.
	 *
	 * Below, the reconstruction leaves the root with 2 entries, the setup
	 * uses the letter labels above.
	 */

	ret = build_full_tree(mt, MT_FLAGS_ALLOC_RANGE, 4);
	MT_BUG_ON(mt, ret);

	/* Cheap expansion to 5 levels */
	mtree_store(mt, ULONG_MAX, xa_mk_value(0), GFP_KERNEL);
	/* rcu is used to ensure node use */
	mt_set_in_rcu(mt);
	mas_lock(&mas);

	/* Node A had 6 entries */
	mas_walk(&mas);
	MAS_BUG_ON(&mas, mas_data_end(&mas) < 6);
	while (mas_data_end(&mas) > 6) {
		mas_erase(&mas);
		mas_next(&mas, ULONG_MAX);
	}

	/* Move to Node B */
	enode = (void*) mas.node;
	while (mas.node == enode)
		mas_next(&mas, ULONG_MAX);

	/* Node B had 9 entries */
	MAS_BUG_ON(&mas, mas_data_end(&mas) < 9);
	while (mas_data_end(&mas) > 9) {
		mas_erase(&mas);
		mas_next(&mas, ULONG_MAX);
	}

	/* Move to Node C */
	mas_ascend(&mas);
	val = mas.max;
	/* Adjust entries to be 4 */
	while (mas_data_end(&mas) > 4) {
		mas_set(&mas, val);
		mas_erase(&mas);
		mas_prev(&mas, 0);
		val = mas.index;
		mas_ascend(&mas);
	}

	/* Move to Node D */
	mas_ascend(&mas);
	mas.offset = 1;
	mas_descend(&mas);
	val = mas.max;
	/* Adjust entries to be 8 */
	while (mas_data_end(&mas) < 8) {
		mas_set(&mas, val--);
		mas_store_gfp(&mas, &mas, GFP_KERNEL);
		mas_ascend(&mas);
	}

	/* Move to Node E */
	mas_ascend(&mas);
	val = mas.max;
	MAS_BUG_ON(&mas, mas_data_end(&mas) > 9);
	/* Adjust Node E to 9 entries */
	while (mas_data_end(&mas) < 9) {
		mas_set(&mas, val--);
		mas_store_gfp(&mas, &mas, GFP_KERNEL);
		mas_ascend(&mas);
		mas_ascend(&mas);
	}

	/* Move to Node F */
	mas_ascend(&mas);
	val = mas.max;
	MAS_BUG_ON(&mas, mas_data_end(&mas) > 9);
	/* Adjust Node F to 9 entries */
	while (mas_data_end(&mas) < 9) {
		mas_set(&mas, val--);
		mas_store_gfp(&mas, &mas, GFP_KERNEL);
		mas_ascend(&mas);
		mas_ascend(&mas);
		mas_ascend(&mas);
	}

	/* Test is set up, walk to first entry */
	mas_set(&mas, 0);
	mas_next(&mas, ULONG_MAX);
	/* overwrite the entry to cause a rebalance, which was 1 too few */
	mas_set_range(&mas, 0, mas.last);
	mas_preallocate(&mas, NULL, GFP_KERNEL);
	mas_store_prealloc(&mas, NULL);
	mas_unlock(&mas);
}

static noinline void check_mtree_dup(struct maple_tree *mt)
{
	DEFINE_MTREE(new);
	int i, j, ret, count = 0;
	unsigned int rand_seed = 17, rand;

	/* store a value at [0, 0] */
	mt_init_flags(mt, 0);
	mtree_store_range(mt, 0, 0, xa_mk_value(0), GFP_KERNEL);
	ret = mtree_dup(mt, &new, GFP_KERNEL);
	MT_BUG_ON(&new, ret);
	mt_validate(&new);
	if (compare_tree(mt, &new))
		MT_BUG_ON(&new, 1);

	mtree_destroy(mt);
	mtree_destroy(&new);

	/* The two trees have different attributes. */
	mt_init_flags(mt, 0);
	mt_init_flags(&new, MT_FLAGS_ALLOC_RANGE);
	ret = mtree_dup(mt, &new, GFP_KERNEL);
	MT_BUG_ON(&new, ret != -EINVAL);
	mtree_destroy(mt);
	mtree_destroy(&new);

	/* The new tree is not empty */
	mt_init_flags(mt, 0);
	mt_init_flags(&new, 0);
	mtree_store(&new, 5, xa_mk_value(5), GFP_KERNEL);
	ret = mtree_dup(mt, &new, GFP_KERNEL);
	MT_BUG_ON(&new, ret != -EINVAL);
	mtree_destroy(mt);
	mtree_destroy(&new);

	/* Test for duplicating full trees. */
	for (i = 1; i <= 3; i++) {
		ret = build_full_tree(mt, 0, i);
		MT_BUG_ON(mt, ret);
		mt_init_flags(&new, 0);

		ret = mtree_dup(mt, &new, GFP_KERNEL);
		MT_BUG_ON(&new, ret);
		mt_validate(&new);
		if (compare_tree(mt, &new))
			MT_BUG_ON(&new, 1);

		mtree_destroy(mt);
		mtree_destroy(&new);
	}

	for (i = 1; i <= 3; i++) {
		ret = build_full_tree(mt, MT_FLAGS_ALLOC_RANGE, i);
		MT_BUG_ON(mt, ret);
		mt_init_flags(&new, MT_FLAGS_ALLOC_RANGE);

		ret = mtree_dup(mt, &new, GFP_KERNEL);
		MT_BUG_ON(&new, ret);
		mt_validate(&new);
		if (compare_tree(mt, &new))
			MT_BUG_ON(&new, 1);

		mtree_destroy(mt);
		mtree_destroy(&new);
	}

	/* Test for normal duplicating. */
	for (i = 0; i < 1000; i += 3) {
		if (i & 1) {
			mt_init_flags(mt, 0);
			mt_init_flags(&new, 0);
		} else {
			mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
			mt_init_flags(&new, MT_FLAGS_ALLOC_RANGE);
		}

		for (j = 0; j < i; j++) {
			mtree_store_range(mt, j * 10, j * 10 + 5,
					  xa_mk_value(j), GFP_KERNEL);
		}

		ret = mtree_dup(mt, &new, GFP_KERNEL);
		MT_BUG_ON(&new, ret);
		mt_validate(&new);
		if (compare_tree(mt, &new))
			MT_BUG_ON(&new, 1);

		mtree_destroy(mt);
		mtree_destroy(&new);
	}

	/* Test memory allocation failed. */
	mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
	for (i = 0; i < 30; i += 3) {
		mtree_store_range(mt, j * 10, j * 10 + 5,
					  xa_mk_value(j), GFP_KERNEL);
	}

	/* Failed at the first node. */
	mt_init_flags(&new, MT_FLAGS_ALLOC_RANGE);
	mt_set_non_kernel(0);
	ret = mtree_dup(mt, &new, GFP_NOWAIT);
	mt_set_non_kernel(0);
	MT_BUG_ON(&new, ret != -ENOMEM);
	mtree_destroy(mt);
	mtree_destroy(&new);

	/* Random maple tree fails at a random node. */
	for (i = 0; i < 1000; i += 3) {
		if (i & 1) {
			mt_init_flags(mt, 0);
			mt_init_flags(&new, 0);
		} else {
			mt_init_flags(mt, MT_FLAGS_ALLOC_RANGE);
			mt_init_flags(&new, MT_FLAGS_ALLOC_RANGE);
		}

		for (j = 0; j < i; j++) {
			mtree_store_range(mt, j * 10, j * 10 + 5,
					  xa_mk_value(j), GFP_KERNEL);
		}
		/*
		 * The rand() library function is not used, so we can generate
		 * the same random numbers on any platform.
		 */
		rand_seed = rand_seed * 1103515245 + 12345;
		rand = rand_seed / 65536 % 128;
		mt_set_non_kernel(rand);

		ret = mtree_dup(mt, &new, GFP_NOWAIT);
		mt_set_non_kernel(0);
		if (ret != 0) {
			MT_BUG_ON(&new, ret != -ENOMEM);
			count++;
			mtree_destroy(mt);
			continue;
		}

		mt_validate(&new);
		if (compare_tree(mt, &new))
			MT_BUG_ON(&new, 1);

		mtree_destroy(mt);
		mtree_destroy(&new);
	}

	/* pr_info("mtree_dup() fail %d times\n", count); */
	BUG_ON(!count);
}


static inline void check_spanning_store_height(struct maple_tree *mt)
{
	int index = 0;
	int last = 140;
	MA_STATE(mas, mt, 0, 0);
	mas_lock(&mas);
	while (mt_height(mt) != 3) {
		mas_store_gfp(&mas, xa_mk_value(index), GFP_KERNEL);
		mas_set(&mas, ++index);
	}

	if (MAPLE_32BIT)
		last = 155; /* 32 bit higher branching factor. */

	mas_set_range(&mas, 90, last);
	mas_store_gfp(&mas, xa_mk_value(index), GFP_KERNEL);
	MT_BUG_ON(mt, mas_mt_height(&mas) != 2);
	mas_unlock(&mas);
}

/*
 * Test to check the path of a spanning rebalance which results in
 * a collapse where the rebalancing of the child node leads to
 * insufficieny in the parent node.
 */
static void check_collapsing_rebalance(struct maple_tree *mt)
{
	int i = 0;
	MA_STATE(mas, mt, ULONG_MAX, ULONG_MAX);

	/* create a height 6 tree */
	while (mt_height(mt) < 6) {
		mtree_store_range(mt, i, i + 10, xa_mk_value(i), GFP_KERNEL);
		i += 9;
	}

	/* delete all entries one at a time, starting from the right */
	do {
		mas_erase(&mas);
	} while (mas_prev(&mas, 0) != NULL);

	mtree_unlock(mt);
}

/* callback function used for check_nomem_writer_race() */
static void writer2(void *maple_tree)
{
	struct maple_tree *mt = (struct maple_tree *)maple_tree;
	MA_STATE(mas, mt, 6, 10);

	mtree_lock(mas.tree);
	mas_store(&mas, xa_mk_value(0xC));
	mas_destroy(&mas);
	mtree_unlock(mas.tree);
}

/*
 * check_nomem_writer_race() - test a possible race in the mas_nomem() path
 * @mt: The tree to build.
 *
 * There is a possible race condition in low memory conditions when mas_nomem()
 * gives up its lock. A second writer can chagne the entry that the primary
 * writer executing the mas_nomem() path is modifying. This test recreates this
 * scenario to ensure we are handling it correctly.
 */
static void check_nomem_writer_race(struct maple_tree *mt)
{
	MA_STATE(mas, mt, 0, 5);

	mt_set_non_kernel(0);
	/* setup root with 2 values with NULL in between */
	mtree_store_range(mt, 0, 5, xa_mk_value(0xA), GFP_KERNEL);
	mtree_store_range(mt, 6, 10, NULL, GFP_KERNEL);
	mtree_store_range(mt, 11, 15, xa_mk_value(0xB), GFP_KERNEL);

	/* setup writer 2 that will trigger the race condition */
	mt_set_private(mt);
	mt_set_callback(writer2);

	mtree_lock(mt);
	/* erase 0-5 */
	mas_erase(&mas);

	/* index 6-10 should retain the value from writer 2 */
	check_load(mt, 6, xa_mk_value(0xC));
	mtree_unlock(mt);

	mt_set_non_kernel(0);
	/* test for the same race but with mas_store_gfp() */
	mtree_store_range(mt, 0, 5, xa_mk_value(0xA), GFP_KERNEL);
	mtree_store_range(mt, 6, 10, NULL, GFP_KERNEL);

	mas_set_range(&mas, 0, 5);

	/* setup writer 2 that will trigger the race condition */
	mt_set_private(mt);
	mt_set_callback(writer2);

	mtree_lock(mt);
	mas_store_gfp(&mas, NULL, GFP_KERNEL);

	/* ensure write made by writer 2 is retained */
	check_load(mt, 6, xa_mk_value(0xC));

	mt_set_private(NULL);
	mt_set_callback(NULL);
	mtree_unlock(mt);
}

 /* test to simulate expanding a vma from [0x7fffffffe000, 0x7ffffffff000)
  * to [0x7ffde4ca1000, 0x7ffffffff000) and then shrinking the vma to
  * [0x7ffde4ca1000, 0x7ffde4ca2000)
  */
static inline int check_vma_modification(struct maple_tree *mt)
{
#if (ULONG_MAX > 0xffffffffUL)
	MA_STATE(mas, mt, 0, 0);

	mtree_lock(mt);
	/* vma with old start and old end */
	__mas_set_range(&mas, 0x7fffffffe000, 0x7ffffffff000 - 1);
	mas_preallocate(&mas, xa_mk_value(1), GFP_KERNEL);
	mas_store_prealloc(&mas, xa_mk_value(1));

	/* next write occurs partly in previous range [0, 0x7fffffffe000)*/
	mas_prev_range(&mas, 0);
	/* expand vma to {0x7ffde4ca1000, 0x7ffffffff000) */
	__mas_set_range(&mas, 0x7ffde4ca1000, 0x7ffffffff000 - 1);
	mas_preallocate(&mas, xa_mk_value(1), GFP_KERNEL);
	mas_store_prealloc(&mas, xa_mk_value(1));

	/* shrink vma to [0x7ffde4ca1000, 7ffde4ca2000) */
	__mas_set_range(&mas, 0x7ffde4ca2000, 0x7ffffffff000 - 1);
	mas_preallocate(&mas, NULL, GFP_KERNEL);
	mas_store_prealloc(&mas, NULL);
	mt_dump(mt, mt_dump_hex);

	mas_destroy(&mas);
	mtree_unlock(mt);
#endif

	return 0;
}

void farmer_tests(void)
{
	struct maple_node *node;
	DEFINE_MTREE(tree);

	mt_dump(&tree, mt_dump_dec);

	mt_init_flags(&tree, MT_FLAGS_ALLOC_RANGE | MT_FLAGS_LOCK_EXTERN | MT_FLAGS_USE_RCU);
	check_vma_modification(&tree);
	mtree_destroy(&tree);

	tree.ma_root = xa_mk_value(0);
	mt_dump(&tree, mt_dump_dec);

	node = mt_alloc_one(GFP_KERNEL);
	node->parent = (void *)((unsigned long)(&tree) | 1);
	node->slot[0] = xa_mk_value(0);
	node->slot[1] = xa_mk_value(1);
	node->mr64.pivot[0] = 0;
	node->mr64.pivot[1] = 1;
	node->mr64.pivot[2] = 0;
	tree.ma_root = mt_mk_node(node, maple_leaf_64);
	mt_dump(&tree, mt_dump_dec);

	node->parent = ma_parent_ptr(node);
	ma_free_rcu(node);

	/* Check things that will make lockdep angry */
	mt_init_flags(&tree, MT_FLAGS_ALLOC_RANGE);
	check_locky(&tree);
	mtree_destroy(&tree);

	mt_init_flags(&tree, 0);
	check_dfs_preorder(&tree);
	mtree_destroy(&tree);

	mt_init_flags(&tree, MT_FLAGS_ALLOC_RANGE | MT_FLAGS_USE_RCU);
	check_nomem_writer_race(&tree);
	mtree_destroy(&tree);

	mt_init_flags(&tree, MT_FLAGS_ALLOC_RANGE);
	check_prealloc(&tree);
	mtree_destroy(&tree);

	mt_init_flags(&tree, MT_FLAGS_ALLOC_RANGE);
	check_spanning_write(&tree);
	mtree_destroy(&tree);

	mt_init_flags(&tree, MT_FLAGS_ALLOC_RANGE);
	check_spanning_store_height(&tree);
	mtree_destroy(&tree);

	mt_init_flags(&tree, MT_FLAGS_ALLOC_RANGE);
	check_collapsing_rebalance(&tree);
	mtree_destroy(&tree);

	mt_init_flags(&tree, MT_FLAGS_ALLOC_RANGE);
	check_null_expand(&tree);
	mtree_destroy(&tree);

	mt_init_flags(&tree, 0);
	check_mtree_dup(&tree);
	mtree_destroy(&tree);

	mt_init_flags(&tree, MT_FLAGS_ALLOC_RANGE);
	check_erase_rebalance(&tree);
	mtree_destroy(&tree);

	/* RCU testing */
	mt_init_flags(&tree, 0);
	check_erase_testset(&tree);
	mtree_destroy(&tree);

	if (!MAPLE_32BIT) {
		mt_init_flags(&tree, MT_FLAGS_ALLOC_RANGE);
		check_rcu_simulated(&tree);
		mtree_destroy(&tree);

		mt_init_flags(&tree, MT_FLAGS_ALLOC_RANGE);
		check_rcu_threaded(&tree);
		mtree_destroy(&tree);
	}


#if (ULONG_MAX > 0xffffffffUL)
	/* Captures from VMs that found previous errors */
	mt_init_flags(&tree, 0);
	check_erase2_sets(&tree);
	mtree_destroy(&tree);
#endif


	/* No memory handling */
	check_nomem(&tree);
}

static unsigned long get_last_index(struct ma_state *mas)
{
	struct maple_node *node = mas_mn(mas);
	enum maple_type mt = mte_node_type(mas->node);
	unsigned long *pivots = ma_pivots(node, mt);
	unsigned long last_index = mas_data_end(mas);

	BUG_ON(last_index == 0);

	return pivots[last_index - 1] + 1;
}

/*
 * Assert that we handle spanning stores that consume the entirety of the right
 * leaf node correctly.
 */
static void test_spanning_store_regression(void)
{
	unsigned long from = 0, to = 0;
	DEFINE_MTREE(tree);
	MA_STATE(mas, &tree, 0, 0);

	/*
	 * Build a 3-level tree. We require a parent node below the root node
	 * and 2 leaf nodes under it, so we can span the entirety of the right
	 * hand node.
	 */
	build_full_tree(&tree, 0, 3);

	/* Descend into position at depth 2. */
	mas_reset(&mas);
	mas_start(&mas);
	mas_descend(&mas);
	mas_descend(&mas);

	/*
	 * We need to establish a tree like the below.
	 *
	 * Then we can try a store in [from, to] which results in a spanned
	 * store across nodes B and C, with the maple state at the time of the
	 * write being such that only the subtree at A and below is considered.
	 *
	 * Height
	 *  0                              Root Node
	 *                                  /      \
	 *                    pivot = to   /        \ pivot = ULONG_MAX
	 *                                /          \
	 *   1                       A [-----]       ...
	 *                              /   \
	 *                pivot = from /     \ pivot = to
	 *                            /       \
	 *   2 (LEAVES)          B [-----]  [-----] C
	 *                                       ^--- Last pivot to.
	 */
	while (true) {
		unsigned long tmp = get_last_index(&mas);

		if (mas_next_sibling(&mas)) {
			from = tmp;
			to = mas.max;
		} else {
			break;
		}
	}

	BUG_ON(from == 0 && to == 0);

	/* Perform the store. */
	mas_set_range(&mas, from, to);
	mas_store_gfp(&mas, xa_mk_value(0xdead), GFP_KERNEL);

	/* If the regression occurs, the validation will fail. */
	mt_validate(&tree);

	/* Cleanup. */
	__mt_destroy(&tree);
}

static void regression_tests(void)
{
	test_spanning_store_regression();
}

void maple_tree_tests(void)
{
#if !defined(BENCH)
	regression_tests();
	farmer_tests();
#endif
	maple_tree_seed();
	maple_tree_harvest();
}

int main(void)
{
	maple_tree_init();
	maple_tree_tests();
	rcu_barrier();
	/* Every node must be freed once the RCU callbacks have run. */
	if (mt_nr_allocated())
		printf("nr_allocated = %u\n", mt_nr_allocated());
	return 0;
}
