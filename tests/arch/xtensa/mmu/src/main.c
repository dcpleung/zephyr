/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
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
