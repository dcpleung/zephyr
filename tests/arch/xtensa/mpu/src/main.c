/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

/* Check the MPU maps built from memory domains, and the hardware MPU
 * programmed from them, through the public memory domain API.
 */

#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/ztest.h>
#include <zephyr/arch/xtensa/mpu.h>
#include <xtensa/config/core-isa.h>

#include <xtensa_internal.h>
#include <xtensa_mpu_priv.h>

#define ALIGN_SZ    XCHAL_MPU_ALIGN
#define NUM_ENTRIES XTENSA_MPU_NUM_ENTRIES

/* Where to look for background memory for partitions in domains never loaded */
#define BG_SEARCH_START 0x80000000U
#define BG_SEARCH_END   0xF0000000U
#define BG_SEARCH_STEP  0x00100000U

/* Room for filling an MPU map with disjoint partitions */
#define BG_AREA_SIZE (CONFIG_MAX_DOMAIN_PARTITIONS * 2U * ALIGN_SZ)

/* Partitions of a domain loaded while the test thread runs, in memory owned by the test */
#define POOL_PARTS 5

/* Never modified: map of a domain without partitions */
static struct k_mem_domain ref_domain;

static const struct xtensa_mpu_map *ref_map(void)
{
	return &ref_domain.arch.mpu_map;
}

static uintptr_t entry_addr(const struct xtensa_mpu_entry *entry)
{
	return xtensa_mpu_entry_start_address_get(entry);
}

/* Index of the first entry in use */
static uint32_t first_used(const struct xtensa_mpu_map *map)
{
	uint32_t idx;

	for (idx = 0U; idx < NUM_ENTRIES; idx++) {
		if (map->entries[idx].as.raw != 0U) {
			break;
		}
	}

	return idx;
}

/* Entry in use covering an address, NULL if below all of them */
static const struct xtensa_mpu_entry *entry_at(const struct xtensa_mpu_map *map, uintptr_t addr)
{
	const struct xtensa_mpu_entry *ret = NULL;

	for (uint32_t idx = first_used(map); idx < NUM_ENTRIES; idx++) {
		if (entry_addr(&map->entries[idx]) > addr) {
			break;
		}
		ret = &map->entries[idx];
	}

	return ret;
}

/* Entry in use starting exactly at an address, NULL if none */
static const struct xtensa_mpu_entry *entry_exact(const struct xtensa_mpu_map *map, uintptr_t addr)
{
	for (uint32_t idx = first_used(map); idx < NUM_ENTRIES; idx++) {
		if (entry_addr(&map->entries[idx]) == addr) {
			return &map->entries[idx];
		}
	}

	return NULL;
}

static bool is_background(const struct xtensa_mpu_map *map, uintptr_t addr)
{
	const struct xtensa_mpu_entry *entry = entry_at(map, addr);

	return (entry == NULL) || !xtensa_mpu_entry_enable_get(entry);
}

/* Access rights at an address, -1 for the background map */
static int rights_at(const struct xtensa_mpu_map *map, uintptr_t addr)
{
	if (is_background(map, addr)) {
		return -1;
	}

	return xtensa_mpu_entry_access_rights_get(entry_at(map, addr));
}

/* True if [start, start + size) only uses the background map */
static bool is_background_area(const struct xtensa_mpu_map *map, uintptr_t start, size_t size)
{
	if (!is_background(map, start)) {
		return false;
	}

	for (uint32_t idx = first_used(map); idx < NUM_ENTRIES; idx++) {
		uintptr_t addr = entry_addr(&map->entries[idx]);

		if ((addr > start) && ((addr - start) < size)) {
			return false;
		}
	}

	return true;
}

/* Background area for partitions of domains never loaded, 0 if none */
static uintptr_t find_background_area(size_t size)
{
	for (uintptr_t addr = BG_SEARCH_START; addr < BG_SEARCH_END; addr += BG_SEARCH_STEP) {
		if (is_background_area(ref_map(), addr, size)) {
			return addr;
		}
	}

	return 0U;
}

static void check_map(const struct xtensa_mpu_map *map)
{
	uint32_t first = first_used(map);

	zassert_equal(map->first_enabled_idx, first, "first entry in use %u, recorded %u", first,
		      map->first_enabled_idx);

	for (uint32_t idx = 0U; idx < NUM_ENTRIES; idx++) {
		const struct xtensa_mpu_entry *entry = &map->entries[idx];

		zassert_equal(entry->at.p.segment, idx, "entry %u: segment %u", idx,
			      entry->at.p.segment);
		zassert_equal(entry->as.p.mbz, 0U, "entry %u: MBZ field set", idx);
		zassert_equal(entry->at.p.mbz1, 0U, "entry %u: MBZ field set", idx);
		zassert_equal(entry->at.p.mbz2, 0U, "entry %u: MBZ field set", idx);

		if (idx < first) {
			zassert_equal(entry->as.raw, 0U, "unused entry %u not cleared", idx);
		} else if (idx > first) {
			zassert_true(entry_addr(&map->entries[idx - 1U]) <= entry_addr(entry),
				     "entries %u and %u out of order", idx - 1U, idx);
		}
	}
}

static void read_hw(uint32_t idx, uint32_t *as, uint32_t *at)
{
	__asm__ volatile("rptlb0 %0, %1" : "=a"(*as) : "a"(idx));
	__asm__ volatile("rptlb1 %0, %1" : "=a"(*at) : "a"(idx));
}

/* Check the hardware MPU against a map */
static void check_hw(const struct xtensa_mpu_map *map)
{
	uint32_t first = first_used(map);

	for (uint32_t idx = 0U; idx < NUM_ENTRIES; idx++) {
		struct xtensa_mpu_entry hw;

		read_hw(idx, &hw.as.raw, &hw.at.raw);

		if (idx < first) {
			zassert_equal(hw.as.raw, 0U, "unused entry %u: as 0x%08x", idx, hw.as.raw);
			continue;
		}

		zassert_equal(hw.as.raw, map->entries[idx].as.raw,
			      "entry %u: as 0x%08x, map 0x%08x", idx, hw.as.raw,
			      map->entries[idx].as.raw);

		if (xtensa_mpu_entry_enable_get(&hw)) {
			zassert_equal(xtensa_mpu_entry_access_rights_get(&hw),
				      xtensa_mpu_entry_access_rights_get(&map->entries[idx]),
				      "entry %u: access rights", idx);
			zassert_equal(xtensa_mpu_entry_memory_type_get(&hw),
				      xtensa_mpu_entry_memory_type_get(&map->entries[idx]),
				      "entry %u: memory type", idx);
		}
	}
}

static void load_domain(struct k_mem_domain *domain)
{
	zassert_equal(k_mem_domain_add_thread(domain, k_current_get()), 0,
		      "cannot add test thread to domain");
}

static void init_part(struct k_mem_partition *part, uintptr_t start, size_t size,
		      k_mem_partition_attr_t attr)
{
	part->start = start;
	part->size = size;
	part->attr = attr;
}

/* Add disjoint partitions from base until the MPU map is full */
static void fill_until_enospc(struct k_mem_domain *domain, uintptr_t base)
{
	int ret = 0;

	for (uint32_t i = 0U; i < CONFIG_MAX_DOMAIN_PARTITIONS; i++) {
		struct k_mem_partition part;

		init_part(&part, base + (i * 2U * ALIGN_SZ), ALIGN_SZ, K_MEM_PARTITION_P_RO_U_RO);

		ret = k_mem_domain_add_partition(domain, &part);
		if (ret != 0) {
			break;
		}
	}

	zassert_equal(ret, -ENOSPC, "MPU map not full, last ret %d", ret);
	zassert_true(domain->num_partitions < CONFIG_MAX_DOMAIN_PARTITIONS,
		     "out of partition slots before MPU entries");
}

/**
 * @brief Verify that adding and removing a partition edits only its region.
 *
 * @details
 * Test steps:
 * - Add a user read-write partition to a domain without partitions.
 * - Remove it.
 *
 * Expected result:
 * - While added, the partition is user read-write, the memory after it
 *   keeps its permissions, and the map is valid.
 * - Once removed, the partition is kernel-only read-write.
 */
ZTEST(xtensa_mpu, test_partition_add_remove)
{
	static uint8_t __aligned(ALIGN_SZ) part_buf[ALIGN_SZ];
	static struct k_mem_domain domain;
	const struct xtensa_mpu_map *map = &domain.arch.mpu_map;
	uintptr_t start = (uintptr_t)part_buf;
	uintptr_t end = start + sizeof(part_buf);
	struct k_mem_partition part;

	init_part(&part, start, sizeof(part_buf), K_MEM_PARTITION_P_RW_U_RW);

	zassert_equal(k_mem_domain_init(&domain, 0, NULL), 0, "cannot init domain");
	zassert_equal(k_mem_domain_add_partition(&domain, &part), 0, "cannot add partition");

	zassert_equal(rights_at(map, start), XTENSA_MPU_ACCESS_P_RW_U_RW);
	zassert_equal(rights_at(map, end - 1U), XTENSA_MPU_ACCESS_P_RW_U_RW);
	zassert_equal(rights_at(map, end), rights_at(ref_map(), end));
	check_map(map);

	zassert_equal(k_mem_domain_remove_partition(&domain, &part), 0, "cannot remove partition");

	zassert_equal(rights_at(map, start), XTENSA_MPU_ACCESS_P_RW_U_NA);
	zassert_equal(rights_at(map, end), rights_at(ref_map(), end));
	check_map(map);
}

/**
 * @brief Verify that the hardware MPU follows the map of the running thread.
 *
 * @details
 * Test steps:
 * - Move the test thread between domains using different numbers of
 *   entries.
 * - While in a domain, add a partition to it and remove another.
 *
 * Expected result:
 * - After each step, the hardware MPU holds the map of the domain of the
 *   test thread.
 */
ZTEST(xtensa_mpu, test_hw_follows_domain_map)
{
	static uint8_t __aligned(ALIGN_SZ) pool[POOL_PARTS * 2][ALIGN_SZ];
	static struct k_mem_domain domain_a;
	static struct k_mem_domain domain_b;
	struct k_mem_partition parts[POOL_PARTS];

	for (uint32_t i = 0U; i < POOL_PARTS; i++) {
		init_part(&parts[i], (uintptr_t)pool[i * 2U], ALIGN_SZ, K_MEM_PARTITION_P_RO_U_RO);
	}

	zassert_equal(k_mem_domain_init(&domain_a, 0, NULL), 0, "cannot init domain");
	zassert_equal(k_mem_domain_init(&domain_b, 0, NULL), 0, "cannot init domain");

	for (uint32_t i = 0U; i < (POOL_PARTS - 1U); i++) {
		zassert_equal(k_mem_domain_add_partition(&domain_b, &parts[i]), 0,
			      "cannot add partition");
	}

	load_domain(&domain_a);
	check_hw(&domain_a.arch.mpu_map);

	load_domain(&domain_b);
	check_hw(&domain_b.arch.mpu_map);

	zassert_equal(k_mem_domain_add_partition(&domain_b, &parts[POOL_PARTS - 1U]), 0,
		      "cannot add partition");
	check_hw(&domain_b.arch.mpu_map);

	zassert_equal(k_mem_domain_remove_partition(&domain_b, &parts[0]), 0,
		      "cannot remove partition");
	check_hw(&domain_b.arch.mpu_map);

	load_domain(&domain_a);
	check_hw(&domain_a.arch.mpu_map);

	load_domain(&k_mem_domain_default);
	check_hw(&k_mem_domain_default.arch.mpu_map);
}

/**
 * @brief Verify that consolidating a full map keeps background boundaries.
 *
 * @details
 * A kernel-only read-write region spanning two memory types gets the
 * default memory type, so its entries carry the same attributes as
 * disabled entries, which mark the return to the background map.
 *
 * Test steps:
 * - Add such a region in background memory.
 * - Fill the map until adding a partition fails for lack of entries.
 *
 * Expected result:
 * - The region still ends with a disabled entry, and the map is valid.
 */
ZTEST(xtensa_mpu, test_consolidate_keeps_background_boundary)
{
	static struct k_mem_domain domain;
	const struct xtensa_mpu_map *map = &domain.arch.mpu_map;
	struct k_mem_partition part;
	uintptr_t boundary = 0U;
	uintptr_t base;

	for (uint32_t i = 0U; (i < xtensa_mpu_mem_type_ranges_num) && (boundary == 0U); i++) {
		for (uint32_t j = 0U; j < xtensa_mpu_mem_type_ranges_num; j++) {
			const struct xtensa_mpu_mem_type_region *r_i =
				&xtensa_mpu_mem_type_ranges[i];
			const struct xtensa_mpu_mem_type_region *r_j =
				&xtensa_mpu_mem_type_ranges[j];

			if ((r_i->end == r_j->start) && (r_i->memory_type != r_j->memory_type) &&
			    (r_j->start >= ALIGN_SZ) &&
			    is_background_area(ref_map(), r_j->start - ALIGN_SZ, 2U * ALIGN_SZ)) {
				boundary = r_j->start;
				break;
			}
		}
	}

	if (boundary == 0U) {
		ztest_test_skip();
	}

	base = find_background_area(BG_AREA_SIZE);
	if (base == 0U) {
		ztest_test_skip();
	}

	zassert_equal(k_mem_domain_init(&domain, 0, NULL), 0, "cannot init domain");

	init_part(&part, boundary - ALIGN_SZ, 2U * ALIGN_SZ, K_MEM_PARTITION_P_RW_U_NA);
	zassert_equal(k_mem_domain_add_partition(&domain, &part), 0, "cannot add partition");

	fill_until_enospc(&domain, base);

	zassert_equal(rights_at(map, boundary - ALIGN_SZ), XTENSA_MPU_ACCESS_P_RW_U_NA);
	zassert_not_null(entry_exact(map, boundary + ALIGN_SZ), "region end entry removed");
	zassert_true(is_background(map, boundary + ALIGN_SZ), "region extended past its end");
	check_map(map);
}

/**
 * @brief Verify that consolidating a full map keeps a region at address 0.
 *
 * @details
 * Test steps:
 * - Add a region starting at address 0.
 * - Add two adjacent regions with the same permissions at the top of
 *   memory, the last one up to the end of memory, so that consolidation
 *   removes the last entry of the map.
 * - Fill the map until adding a partition fails for lack of entries.
 *
 * Expected result:
 * - The region at address 0 is still described, and the map is valid.
 */
ZTEST(xtensa_mpu, test_region_at_address_zero)
{
	static struct k_mem_domain domain;
	const struct xtensa_mpu_map *map = &domain.arch.mpu_map;
	uintptr_t top = ROUND_DOWN(UINTPTR_MAX, ALIGN_SZ);
	struct k_mem_partition part;
	uintptr_t base;

	if (!is_background_area(ref_map(), 0U, 2U * ALIGN_SZ) ||
	    !is_background_area(ref_map(), top - ALIGN_SZ, 2U * ALIGN_SZ - 1U)) {
		ztest_test_skip();
	}

	base = find_background_area(BG_AREA_SIZE);
	if (base == 0U) {
		ztest_test_skip();
	}

	zassert_equal(k_mem_domain_init(&domain, 0, NULL), 0, "cannot init domain");

	init_part(&part, 0U, ALIGN_SZ, K_MEM_PARTITION_P_RW_U_RW);
	zassert_equal(k_mem_domain_add_partition(&domain, &part), 0, "cannot add partition");

	init_part(&part, top - ALIGN_SZ, ALIGN_SZ, K_MEM_PARTITION_P_RO_U_RO);
	zassert_equal(k_mem_domain_add_partition(&domain, &part), 0, "cannot add partition");
	init_part(&part, top, UINTPTR_MAX - top, K_MEM_PARTITION_P_RO_U_RO);
	zassert_equal(k_mem_domain_add_partition(&domain, &part), 0, "cannot add partition");

	fill_until_enospc(&domain, base);

	zassert_equal(rights_at(map, 0U), XTENSA_MPU_ACCESS_P_RW_U_RW, "region at 0 lost");
	zassert_true(is_background(map, ALIGN_SZ), "region at 0 extended past its end");
	zassert_equal(rights_at(map, top), XTENSA_MPU_ACCESS_P_RO_U_RO);
	check_map(map);
}

/* Size wrapping around the address space only once rounded up to the MPU alignment */
#define ROUND_UP_WRAP_SIZE (UINTPTR_MAX - ALIGN_SZ + 2U)

/**
 * @brief Verify buffer validation against the loaded MPU map.
 *
 * @details
 * Test steps:
 * - Load a domain with the ztest partition.
 * - Validate user data, read-only data, kernel data, and buffers whose size
 *   wraps around the address space, before or after rounding to the MPU
 *   alignment.
 *
 * Expected result:
 * - User access follows the permissions of each buffer, kernel data is
 *   readable by the kernel, and wrapping buffers are rejected.
 */
ZTEST(xtensa_mpu, test_buffer_validate)
{
	static ZTEST_BMEM uint8_t user_buf[64];
	static const uint8_t ro_buf[64] = {1, 2, 3};
	static uint8_t kernel_buf[64];
	static struct k_mem_domain domain;
	struct k_mem_partition *parts[] = {&ztest_mem_partition};
	uintptr_t user_addr = (uintptr_t)user_buf;

	zassert_equal(k_mem_domain_init(&domain, ARRAY_SIZE(parts), parts), 0,
		      "cannot init domain");
	load_domain(&domain);

	zassert_equal(arch_buffer_validate(user_buf, sizeof(user_buf), 0), 0);
	zassert_equal(arch_buffer_validate(user_buf, sizeof(user_buf), 1), 0);
	zassert_equal(arch_buffer_validate(ro_buf, sizeof(ro_buf), 0), 0);
	zassert_equal(arch_buffer_validate(ro_buf, sizeof(ro_buf), 1), -EPERM);
	zassert_equal(arch_buffer_validate(kernel_buf, sizeof(kernel_buf), 0), -EPERM);
	zassert_equal(arch_buffer_validate(user_buf, UINTPTR_MAX - user_addr + 1U, 0), -EINVAL);
	zassert_equal(arch_buffer_validate(NULL, ROUND_UP_WRAP_SIZE, 0), -EINVAL);

	zassert_true(xtensa_buffer_is_kernel_readable(user_buf, sizeof(user_buf)));
	zassert_true(xtensa_buffer_is_kernel_readable(ro_buf, sizeof(ro_buf)));
	zassert_true(xtensa_buffer_is_kernel_readable(kernel_buf, sizeof(kernel_buf)));
	zassert_false(xtensa_buffer_is_kernel_readable(user_buf, UINTPTR_MAX - user_addr + 1U));
	zassert_false(xtensa_buffer_is_kernel_readable(NULL, ROUND_UP_WRAP_SIZE));
}

static K_SEM_DEFINE(go_sem, 0, 1);
static ZTEST_BMEM volatile uint32_t user_var;

static void user_entry(void *p1, void *p2, void *p3)
{
	volatile uint8_t local[128];

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	zassert_equal(k_sem_take(&go_sem, K_FOREVER), 0, "k_sem_take failed");

	for (uint32_t i = 0U; i < sizeof(local); i++) {
		local[i] = (uint8_t)i;
	}
	user_var = local[sizeof(local) - 1U];
}

/**
 * @brief Verify that a thread stays in its domain when moving it fails.
 *
 * @details
 * Test steps:
 * - Fill the map of a domain until adding a partition fails for lack of
 *   entries.
 * - Start a user thread in the default domain that blocks in user mode.
 * - Try to move it into the full domain, which has no room for its stack.
 * - Let the thread access its stack and the ztest partition.
 *
 * Expected result:
 * - Moving the thread fails with -ENOSPC and leaves it a member of the
 *   default domain, using its map.
 * - The thread runs to completion with no fault.
 */
ZTEST(xtensa_mpu, test_move_thread_fails_keeps_domain)
{
	static struct k_thread user_thread;
	static K_THREAD_STACK_DEFINE(user_stack, 1024);
	static struct k_mem_domain domain;
	int prio = k_thread_priority_get(k_current_get()) - 1;
	uintptr_t base = find_background_area(BG_AREA_SIZE);

	if (base == 0U) {
		ztest_test_skip();
	}

	zassert_equal(k_mem_domain_init(&domain, 0, NULL), 0, "cannot init domain");
	fill_until_enospc(&domain, base);

	k_thread_create(&user_thread, user_stack, K_THREAD_STACK_SIZEOF(user_stack), user_entry,
			NULL, NULL, NULL, prio, K_USER, K_FOREVER);
	k_object_access_grant(&go_sem, &user_thread);

	/* Higher priority: runs until it blocks in user mode */
	k_thread_start(&user_thread);
	k_yield();

	zassert_equal(k_mem_domain_add_thread(&domain, &user_thread), -ENOSPC,
		      "moving thread to full domain did not fail");
	zassert_equal_ptr(user_thread.mem_domain_info.mem_domain, &k_mem_domain_default);
	zassert_equal_ptr(user_thread.arch.mpu_map, &k_mem_domain_default.arch.mpu_map);

	k_sem_give(&go_sem);
	zassert_equal(k_thread_join(&user_thread, K_FOREVER), 0, "k_thread_join failed");
	zassert_equal(user_var, 127U, "user thread did not complete");
}

/**
 * @brief Verify that a thread stays in its domain when its old map is full.
 *
 * @details
 * Moving a user thread takes its stack out of the map of its old domain,
 * which needs a free entry when consolidation has merged the stack with an
 * adjacent region of the same permissions.
 *
 * Test steps:
 * - Move a user thread into a domain, and add a user read-write partition
 *   right after its stack.
 * - Fill the map of that domain until no entry is free, so consolidation
 *   merges the stack with the partition.
 * - Try to move the thread into another domain.
 *
 * Expected result:
 * - Moving the thread fails with -ENOSPC and leaves it a member of its
 *   domain, with its stack accessible in that domain's map only.
 */
ZTEST(xtensa_mpu, test_move_thread_old_map_full_keeps_domain)
{
	static struct k_thread thread;
	static K_THREAD_STACK_DEFINE(stack, 1024);
	static struct k_mem_domain old_domain;
	static struct k_mem_domain new_domain;
	const struct xtensa_mpu_map *old_map = &old_domain.arch.mpu_map;
	uintptr_t base = find_background_area(BG_AREA_SIZE);
	uintptr_t stack_start;
	uintptr_t stack_end;
	struct k_mem_partition part;
	int ret = 0;

	if (base == 0U) {
		ztest_test_skip();
	}

	zassert_equal(k_mem_domain_init(&old_domain, 0, NULL), 0, "cannot init domain");
	zassert_equal(k_mem_domain_init(&new_domain, 0, NULL), 0, "cannot init domain");

	/* Never started: only its memory domain configuration matters */
	k_thread_create(&thread, stack, K_THREAD_STACK_SIZEOF(stack), user_entry, NULL, NULL, NULL,
			0, K_USER, K_FOREVER);

	stack_start = thread.stack_info.start;
	stack_end = stack_start + thread.stack_info.size;
	if (((stack_start % ALIGN_SZ) != 0U) || ((stack_end % ALIGN_SZ) != 0U)) {
		ztest_test_skip();
	}

	zassert_equal(k_mem_domain_add_thread(&old_domain, &thread), 0,
		      "cannot add thread to domain");

	init_part(&part, stack_end, ALIGN_SZ, K_MEM_PARTITION_P_RW_U_RW);
	zassert_equal(k_mem_domain_add_partition(&old_domain, &part), 0, "cannot add partition");

	fill_until_enospc(&old_domain, base);

	/* Use up any entry left with partitions needing a single one */
	for (uint32_t i = 0U;
	     (ret == 0) && (old_domain.num_partitions < CONFIG_MAX_DOMAIN_PARTITIONS); i++) {
		init_part(&part, base - ((i + 1U) * ALIGN_SZ), ALIGN_SZ,
			  ((i % 2U) == 0U) ? K_MEM_PARTITION_P_RW_U_RW : K_MEM_PARTITION_P_RO_U_RO);
		ret = k_mem_domain_add_partition(&old_domain, &part);
	}
	zassert_equal(ret, -ENOSPC, "MPU map not full");
	zassert_is_null(entry_exact(old_map, stack_end), "stack end not merged");

	zassert_equal(k_mem_domain_add_thread(&new_domain, &thread), -ENOSPC,
		      "moving thread out of full domain did not fail");
	zassert_equal_ptr(thread.mem_domain_info.mem_domain, &old_domain);
	zassert_equal_ptr(thread.arch.mpu_map, old_map);
	zassert_equal(rights_at(old_map, stack_start), XTENSA_MPU_ACCESS_P_RW_U_RW);
	zassert_not_equal(rights_at(&new_domain.arch.mpu_map, stack_start),
			  XTENSA_MPU_ACCESS_P_RW_U_RW);
}

static void *xtensa_mpu_setup(void)
{
	zassert_equal(k_mem_domain_init(&ref_domain, 0, NULL), 0, "cannot init domain");

	return NULL;
}

static void xtensa_mpu_after(void *fixture)
{
	ARG_UNUSED(fixture);

	(void)k_mem_domain_add_thread(&k_mem_domain_default, k_current_get());
}

ZTEST_SUITE(xtensa_mpu, NULL, xtensa_mpu_setup, NULL, xtensa_mpu_after, NULL);
