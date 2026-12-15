/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/kernel/mm.h>
#include <zephyr/arch/xtensa/xtensa_mmu.h>
#include <zephyr/ztest.h>
#include <zephyr/ztest_error_hook.h>
#include <zephyr/app_memory/app_memdomain.h>

#define CHILD_STACK_SIZE (2048 + CONFIG_TEST_EXTRA_STACK_SIZE)

K_APPMEM_PARTITION_DEFINE(test_part);

/* Progress of the child thread, readable by the child itself */
K_APP_DMEM(test_part) static volatile uint32_t child_step;

static volatile uint8_t __aligned(CONFIG_MMU_PAGE_SIZE) user_buf[CONFIG_MMU_PAGE_SIZE];
K_MEM_PARTITION_DEFINE(user_part, user_buf, sizeof(user_buf), K_MEM_PARTITION_P_RW_U_RW);

static struct k_mem_domain test_domain;
static struct k_thread child_thread;
static K_THREAD_STACK_DEFINE(child_stack, CHILD_STACK_SIZE);
static bool child_created;

static K_SEM_DEFINE(accessed_sem, 0, 1);
static K_SEM_DEFINE(updated_sem, 0, 1);

/* Read user_buf, wait for the supervisor to revoke access, read it again */
static void access_across_revoke(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	(void)user_buf[0];
	child_step = 1U;

	k_sem_give(&accessed_sem);
	k_sem_take(&updated_sem, K_FOREVER);

	ztest_set_fault_valid(true);
	child_step = 2U;

	/* Must fault */
	(void)user_buf[0];

	child_step = 3U;
}

/* Read the page passed in p1, which must fault */
static void access_faulting(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	ztest_set_fault_valid(true);
	child_step = 2U;

	(void)*(volatile uint32_t *)p1;

	child_step = 3U;
}

static uint32_t l2_tables_in_use(void)
{
	struct xtensa_mmu_page_table_stats stats;

	xtensa_mmu_page_table_stats_get(&stats);

	return stats.cur_num_l2_alloced;
}

/* Create a user thread in a memory domain, not started yet */
static void create_child(k_thread_entry_t entry, void *p1, struct k_mem_domain *domain)
{
	child_step = 0U;

	k_thread_create(&child_thread, child_stack, K_THREAD_STACK_SIZEOF(child_stack), entry, p1,
			NULL, NULL, -1, K_USER, K_FOREVER);
	child_created = true;
	zassert_ok(k_mem_domain_add_thread(domain, &child_thread));
}

static void start_child(k_thread_entry_t entry)
{
	create_child(entry, NULL, &test_domain);
	k_thread_access_grant(&child_thread, &accessed_sem, &updated_sem);
	k_thread_start(&child_thread);

	/* Wait until the child has accessed user_buf and blocked */
	k_sem_take(&accessed_sem, K_FOREVER);
	zassert_equal(child_step, 1U, "child did not access the buffer");
}

/**
 * @brief Removing a partition revokes access a blocked member thread already used.
 *
 * Translations cached for the member thread's earlier access must not
 * survive removal of the partition while another thread is running.
 */
ZTEST(xtensa_mmu, test_partition_remove_after_access)
{
	start_child(access_across_revoke);

	zassert_ok(k_mem_domain_remove_partition(&test_domain, &user_part));

	k_sem_give(&updated_sem);
	zassert_ok(k_thread_join(&child_thread, K_FOREVER));

	zassert_equal(child_step, 2U, "removed partition still accessible");

	zassert_ok(k_mem_domain_add_partition(&test_domain, &user_part));
}

/* Map and unmap memory, return false if no new L2 table was needed */
static bool map_unmap_releases_l2_tables(void)
{
	const size_t size = 256U * CONFIG_MMU_PAGE_SIZE;
	uint32_t before = l2_tables_in_use();
	uint8_t *virt;
	bool ok;

	virt = k_mem_map(size, K_MEM_PERM_RW);
	zassert_not_null(virt, "cannot map memory");

	if (l2_tables_in_use() == before) {
		/* The virtual address space used already has L2 tables,
		 * e.g. for mappings created at boot.
		 */
		k_mem_unmap(virt, size);
		return false;
	}

	/* Write and read back on one CPU, as data caches may not be coherent */
	k_sched_lock();
	virt[0] = 0xa5U;
	virt[size - 1U] = 0x5aU;
	ok = (virt[0] == 0xa5U) && (virt[size - 1U] == 0x5aU);
	k_sched_unlock();
	zassert_true(ok, "mapped memory not accessible");

	k_mem_unmap(virt, size);

	zassert_equal(l2_tables_in_use(), before, "L2 tables not released after unmap");

	/* The released address space and tables must be usable again. */
	virt = k_mem_map(size, K_MEM_PERM_RW);
	zassert_not_null(virt, "cannot map memory again");
	virt[0] = 0xa5U;
	k_mem_unmap(virt, size);

	zassert_equal(l2_tables_in_use(), before, "L2 tables not released after unmap");

	return true;
}

/**
 * @brief Unmapping returns emptied L2 tables to the pool.
 */
ZTEST(xtensa_mmu, test_unmap_releases_l2_tables)
{
	if (!map_unmap_releases_l2_tables()) {
		ztest_test_skip();
	}
}

/**
 * @brief Unmapping returns emptied L2 tables to the pool for all domains.
 *
 * Memory mapped in the kernel is mapped in every memory domain too, each
 * with its own L2 tables.
 */
ZTEST(xtensa_mmu, test_unmap_releases_l2_tables_with_domain)
{
	static struct k_mem_domain extra_domain;
	uint32_t before = l2_tables_in_use();
	bool exercised;

	zassert_ok(k_mem_domain_init(&extra_domain, 0, NULL));

	exercised = map_unmap_releases_l2_tables();

	zassert_ok(k_mem_domain_deinit(&extra_domain));
	zassert_equal(l2_tables_in_use(), before, "L2 tables not released after deinit");

	if (!exercised) {
		ztest_test_skip();
	}
}

/**
 * @brief A new memory domain does not inherit partitions of the default domain.
 *
 * Adding a partition to the default memory domain makes it user accessible
 * in the kernel page tables, which the default memory domain uses. A memory
 * domain created afterwards must not give its user threads access to that
 * partition. The partition is placed in memory mapped at run time, so its
 * L2 table differs from those holding the stacks of the test threads, whose
 * setup could otherwise hide the access.
 */
ZTEST(xtensa_mmu, test_domain_init_does_not_inherit_partition)
{
	static struct k_mem_domain domain;
	struct k_mem_partition *parts[] = {
		&test_part,
		&ztest_mem_partition,
	};
	struct k_mem_partition default_part;
	uint8_t *virt;

	virt = k_mem_map(CONFIG_MMU_PAGE_SIZE, K_MEM_PERM_RW);
	zassert_not_null(virt, "cannot map memory");

	default_part.start = (uintptr_t)virt;
	default_part.size = CONFIG_MMU_PAGE_SIZE;
	default_part.attr = K_MEM_PARTITION_P_RW_U_RW;
	zassert_ok(k_mem_domain_add_partition(&k_mem_domain_default, &default_part));

	zassert_ok(k_mem_domain_init(&domain, ARRAY_SIZE(parts), parts));

	create_child(access_faulting, virt, &domain);
	k_thread_start(&child_thread);
	zassert_ok(k_thread_join(&child_thread, K_FOREVER));

	zassert_equal(child_step, 2U, "partition of the default domain is accessible");

	zassert_ok(k_mem_domain_deinit(&domain));
	zassert_ok(k_mem_domain_remove_partition(&k_mem_domain_default, &default_part));
	k_mem_unmap(virt, CONFIG_MMU_PAGE_SIZE);
}

/* Read the word at p1 */
static void read_word(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	child_step = *(volatile uint32_t *)p1;
}

/* CPU on which map_kernel_memory() wrote the value */
static int writer_cpu;

/* Map one page of memory for the kernel and write a known value to it.
 *
 * The data caches of the CPUs may not be coherent, so the page is cleared by
 * k_mem_map() and written on one CPU, on which check_read() reads it.
 */
static uint32_t *map_kernel_memory(void)
{
	uint32_t *virt;

	k_sched_lock();
	virt = k_mem_map(CONFIG_MMU_PAGE_SIZE, K_MEM_PERM_RW);
	if (virt != NULL) {
		*virt = 0xc0de0000U;
	}
	writer_cpu = arch_curr_cpu()->id;
	k_sched_unlock();

	zassert_not_null(virt, "cannot map memory");

	return virt;
}

/* Read the first word of virt from a thread in a memory domain */
static void check_read(uint32_t *virt, struct k_mem_domain *domain, uint32_t options)
{
	k_thread_create(&child_thread, child_stack, K_THREAD_STACK_SIZEOF(child_stack), read_word,
			virt, NULL, NULL, -1, options, K_FOREVER);
	child_created = true;
	child_step = 0U;
#ifdef CONFIG_SCHED_CPU_MASK
	zassert_ok(k_thread_cpu_pin(&child_thread, writer_cpu));
#endif
	zassert_ok(k_mem_domain_add_thread(domain, &child_thread));
	k_thread_start(&child_thread);
	zassert_ok(k_thread_join(&child_thread, K_FOREVER));

	zassert_equal(child_step, 0xc0de0000U, "read 0x%x", child_step);
}

/* Check that a user thread in a memory domain cannot read the word at virt */
static void check_user_read_faults(uint32_t *virt, struct k_mem_domain *domain)
{
	create_child(access_faulting, virt, domain);
	k_thread_start(&child_thread);
	zassert_ok(k_thread_join(&child_thread, K_FOREVER));

	zassert_equal(child_step, 2U, "kernel memory is accessible to user threads");
}

/**
 * @brief Kernel memory mapped at run time is mapped in memory domains created later.
 *
 * The memory is accessible to supervisor threads of such a memory domain,
 * and not to its user threads.
 */
ZTEST(xtensa_mmu, test_domain_init_keeps_kernel_mapping)
{
	static struct k_mem_domain domain;
	struct k_mem_partition *parts[] = {
		&test_part,
		&ztest_mem_partition,
	};
	uint32_t *virt = map_kernel_memory();
	void *other;

	zassert_ok(k_mem_domain_init(&domain, ARRAY_SIZE(parts), parts));

	/* Unmapping memory invalidates all auto-refill TLB entries, so the
	 * read below cannot use an entry loaded from other page tables.
	 */
	other = k_mem_map(CONFIG_MMU_PAGE_SIZE, K_MEM_PERM_RW);
	zassert_not_null(other, "cannot map memory");
	k_mem_unmap(other, CONFIG_MMU_PAGE_SIZE);

	check_read(virt, &domain, 0);
	check_user_read_faults(virt, &domain);

	zassert_ok(k_mem_domain_deinit(&domain));
	k_mem_unmap(virt, CONFIG_MMU_PAGE_SIZE);
}

/**
 * @brief A partition covering kernel memory mapped at run time keeps its mapping.
 *
 * User threads see the same memory as the kernel through the partition, and
 * removing the partition keeps the kernel mapping of that memory while
 * revoking the access of user threads.
 */
ZTEST(xtensa_mmu, test_partition_on_kernel_mapping)
{
	uint32_t *virt = map_kernel_memory();
	struct k_mem_partition part = {
		.start = (uintptr_t)virt,
		.size = CONFIG_MMU_PAGE_SIZE,
		/* Cached like the kernel mapping, see map_kernel_memory() */
		.attr = XTENSA_MMU_PERM_W | XTENSA_MMU_MAP_USER | XTENSA_MMU_CACHED_WB,
	};

	zassert_ok(k_mem_domain_add_partition(&test_domain, &part));
	check_read(virt, &test_domain, K_USER);

	zassert_ok(k_mem_domain_remove_partition(&test_domain, &part));
	check_read(virt, &test_domain, 0);
	check_user_read_faults(virt, &test_domain);

	k_mem_unmap(virt, CONFIG_MMU_PAGE_SIZE);
}

static void *xtensa_mmu_setup(void)
{
	struct k_mem_partition *parts[] = {
		&user_part,
		&test_part,
		&ztest_mem_partition,
	};

	zassert_ok(k_mem_domain_init(&test_domain, ARRAY_SIZE(parts), parts));

	return NULL;
}

static void xtensa_mmu_after(void *fixture)
{
	ARG_UNUSED(fixture);

	/* Do not leave a child thread behind after a failed test */
	if (child_created) {
		k_thread_abort(&child_thread);
		child_created = false;
	}

	/* Do not hide an unexpected fault in a later test */
	ztest_set_fault_valid(false);
}

ZTEST_SUITE(xtensa_mmu, NULL, xtensa_mmu_setup, NULL, xtensa_mmu_after, NULL);
