/*
 * Copyright (c) 2023 Intel Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdint.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/toolchain.h>
#include <zephyr/arch/xtensa/arch_inlines.h>
#include <zephyr/arch/xtensa/mpu.h>
#include <zephyr/linker/linker-defs.h>
#include <zephyr/sys/__assert.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/math_extras.h>
#include <zephyr/sys/util_macro.h>

#include <xtensa/corebits.h>
#include <xtensa/config/core-matmap.h>
#include <xtensa/config/core-isa.h>
#include <xtensa_mpu_priv.h>

#ifdef CONFIG_USERSPACE
BUILD_ASSERT((CONFIG_PRIVILEGED_STACK_SIZE > 0) &&
	     (CONFIG_PRIVILEGED_STACK_SIZE % XCHAL_MPU_ALIGN) == 0);
#endif

/* End of memory address */
#define END_OF_MEMORY_ADDR (0xFFFFFFFFU)

/** MPU foreground map for kernel mode. */
static struct xtensa_mpu_map xtensa_mpu_map_fg_kernel;

/**
 * MPU map currently programmed into the hardware.
 *
 * The hardware MPU is per-CPU state; a single pointer is valid only because
 * the MPU code does not support SMP. Anything writing the MPU or losing its
 * state, e.g. through power gating, must go through mpu_map_write() or reset
 * this to NULL, which forces the next map to be written.
 */
static struct xtensa_mpu_map *xtensa_mpu_loaded_map;

/**
 * Index of the first MPU entry in use in the hardware.
 *
 * Entries below it are all zero. Starting at 0 makes the first write clear
 * all entries, including those programmed by the reset code.
 */
static uint8_t xtensa_mpu_hw_first_idx;

/*
 * Additional information about the MPU maps: foreground and background
 * maps.
 *
 *
 * Some things to keep in mind:
 * - Each MPU region is described by TWO entries:
 *   [entry_a_address, entry_b_address). For contiguous memory regions,
 *   this should not much of an issue. However, disjoint memory regions
 *   "waste" another entry to describe the end of those regions.
 *   We might run out of available entries in the MPU map because of
 *   this.
 *   - The last entry is a special case as there is no more "next"
 *     entry in the map. In this case, the end of memory is
 *     the implicit boundary. In another word, the last entry
 *     describes the region between the start address of this entry
 *     and the end of memory.
 * - Current implementation has following limitations:
 *   - All enabled entries are grouped towards the end of the map.
 *     - Except the last entry which can be disabled. This is
 *       the end of the last foreground region. With a disabled
 *       entry, memory after this will use the background map
 *       for access control.
 *   - No disabled MPU entries allowed in between.
 *
 *
 * For foreground map to be valid, its entries must follow these rules:
 * - The start addresses must always be in non-descending order.
 * - The access rights and memory type fields must contain valid values.
 * - The segment field needs to be correct for each entry.
 * - MBZ fields must contain only zeroes.
 * - Although the start address occupies 27 bits of the register,
 *   it does not mean all 27 bits are usable. The macro
 *   XCHAL_MPU_ALIGN_BITS provided by the toolchain indicates
 *   that only bits of and left of this value are valid. This
 *   corresponds to the minimum segment size (MINSEGMENTSIZE)
 *   defined in the processor configuration.
 */

/**
 * Find the memory type of a region according to xtensa_mpu_mem_type_ranges[].
 *
 * @param[in] start Start address of the region.
 * @param[in] end End address of the region.
 *
 * @return Memory type of the region, XTENSA_MPU_DEFAULT_MEMORY_TYPE if no
 *         range in xtensa_mpu_mem_type_ranges[] covers the region.
 */
static uint32_t find_memory_type(const uintptr_t start, const uintptr_t end)
{
	uint16_t type = XTENSA_MPU_DEFAULT_MEMORY_TYPE;

	/* Need to go through the whole list as it is possible that later
	 * entry in the array overrides previous entries, similar to how
	 * we process the array at boot.
	 */
	for (unsigned int i = 0; i < xtensa_mpu_mem_type_ranges_num; i++) {
		const struct xtensa_mpu_mem_type_region *region = &xtensa_mpu_mem_type_ranges[i];

		if (IN_RANGE(start, region->start, region->end) &&
		    IN_RANGE(end, region->start, region->end)) {
			type = (uint32_t)region->memory_type;
		}
	}

	return type;
}

/**
 * Return the pointer to the entry matching exactly @addr out of an array of MPU entries.
 *
 * @param[in]  entries Array of MPU entries.
 * @param[in]  addr Address to be matched to one background entry.
 * @param[in]  first_enabled_idx The index of the first enabled entry.
 *                               Use 0 if not sure.
 * @param[out] entry_idx Set to the index of the entry array if entry is found.
 *
 * @return Pointer to the map entry encompassing @a addr, or NULL if no such entry found.
 */
static struct xtensa_mpu_entry *find_exact_entry(struct xtensa_mpu_entry *entries, uintptr_t addr,
						 uint8_t first_enabled_idx, uint8_t *entry_idx)
{
	unsigned int idx;
	uintptr_t entry_addr;
	struct xtensa_mpu_entry *ret = NULL;

	/* Loop through the map to find exact address match. */
	for (idx = first_enabled_idx; idx < XTENSA_MPU_NUM_ENTRIES; idx++) {
		entry_addr = xtensa_mpu_entry_start_address_get(&entries[idx]);

		if (addr == entry_addr) {
			ret = &entries[idx];
			*entry_idx = idx;
			break;
		}
	}

	return ret;
}

/**
 * Insert an entry into the MPU map.
 *
 * The entries in use, [first_enabled_idx, XTENSA_MPU_NUM_ENTRIES), are
 * sorted by start address. The new entry is put in its place among them,
 * and the entries with lower start addresses are moved down by one,
 * using the free slot at index (first_enabled_idx - 1).
 *
 * @param[in,out] entries Array of MPU entries with XTENSA_MPU_NUM_ENTRIES elements.
 * @param[in] first_enabled_idx Index of the first enabled entry. Must be greater than 0.
 * @param[in] new_entry Entry to insert. Its start address must not be used by
 *                      any entry in the map.
 *
 * @return Index of the inserted entry.
 */
static uint8_t entry_insert(struct xtensa_mpu_entry *entries, uint8_t first_enabled_idx,
			    const struct xtensa_mpu_entry *new_entry)
{
	uintptr_t addr = xtensa_mpu_entry_start_address_get(new_entry);
	uint8_t idx = first_enabled_idx - 1U;

	while (((idx + 1U) < XTENSA_MPU_NUM_ENTRIES) &&
	       (xtensa_mpu_entry_start_address_get(&entries[idx + 1U]) < addr)) {
		entries[idx] = entries[idx + 1U];

		/* Segment value must correspond to the index. */
		entries[idx].at.p.segment = idx;

		idx++;
	}

	entries[idx] = *new_entry;
	entries[idx].at.p.segment = idx;

	return idx;
}

/**
 * Remove an entry from the MPU map.
 *
 * The entries below the removed one are moved up by one, and the slot at
 * first_enabled_idx becomes free.
 *
 * @param[in,out] entries Array of MPU entries with XTENSA_MPU_NUM_ENTRIES elements.
 * @param[in] first_enabled_idx Index of the first enabled entry.
 * @param[in] idx Index of the entry to remove.
 */
static void entry_remove(struct xtensa_mpu_entry *entries, uint8_t first_enabled_idx, uint8_t idx)
{
	struct xtensa_mpu_entry *free_entry = &entries[first_enabled_idx];

	for (uint8_t i = idx; i > first_enabled_idx; i--) {
		entries[i] = entries[i - 1U];

		/* Segment value must correspond to the index. */
		entries[i].at.p.segment = i;
	}

	/* Zero out everything, especially the MBZ fields. */
	free_entry->as.raw = 0;
	free_entry->at.raw = 0;

	free_entry->at.p.segment = first_enabled_idx;

	/* Use default access rights for disabled entries. */
	free_entry->at.p.access_rights = XTENSA_MPU_DEFAULT_ACCESS_RIGHTS;

	/* Use default memory type for disabled entries. */
	free_entry->at.p.memory_type = XTENSA_MPU_DEFAULT_MEMORY_TYPE;
}

/**
 * Consolidate the MPU entries.
 *
 * This removes consecutive entries where the attributes are the same.
 *
 * @param[in] entries Array of MPU entries with XTENSA_MPU_NUM_ENTRIES elements.
 * @param[in,out] first_enabled_idx Index of first enabled entry. The new index
 *                                  is written into this.
 *
 * @retval true If any consolidation was done.
 * @retval false If no consolidation was done.
 */
static bool consolidate_entries(struct xtensa_mpu_entry *entries, uint8_t *first_enabled_idx)
{
	uint8_t new_first = *first_enabled_idx;
	uint8_t idx_0 = *first_enabled_idx;
	uint8_t idx_1 = idx_0 + 1;
	bool has_consolidated = false;

	/* For each a pair of entries... */
	while (idx_1 < XTENSA_MPU_NUM_ENTRIES) {
		struct xtensa_mpu_entry *entry_0 = &entries[idx_0];
		struct xtensa_mpu_entry *entry_1 = &entries[idx_1];
		uint8_t idx_to_be_removed;

		if (xtensa_mpu_entries_can_merge(entry_0, entry_1)) {
			/*
			 * If both entries describe the same permissions (both disabled,
			 * or both enabled with the same access rights and memory type),
			 * they can be consolidated into one by removing the higher indexed
			 * one.
			 */
			idx_to_be_removed = idx_1;
		} else if (xtensa_mpu_entries_has_same_address(entry_0, entry_1)) {
			/*
			 * If both entries have the same address, the higher index
			 * one always override the lower one. So remove the lower indexed
			 * one.
			 */
			idx_to_be_removed = idx_0;
		} else {
			/* Nothing to remove, So move on to next pair. */
			idx_0 = idx_1;
			idx_1++;

			continue;
		}

		entry_remove(entries, new_first, idx_to_be_removed);

		/* One fewer enabled entry. */
		new_first++;

		/* Restart from first enabled entry as there may be new opportunity to
		 * further compact the map.
		 */
		idx_0 = new_first;
		idx_1 = idx_0 + 1;

		has_consolidated = true;
	}

	/* Update the newly first enabled entry index if we have consolidated entries. */
	if (has_consolidated) {
		*first_enabled_idx = new_first;
	}

	return has_consolidated;
}

/**
 * Add a memory region to the MPU map.
 *
 * This adds a memory region to the MPU map, by setting the appropriate
 * start and end entries. This may re-use existing entries or add new
 * entries to the map.
 *
 * @param[in,out] map Pointer to MPU map.
 * @param[in] start_addr Start address of the region.
 * @param[in] end_addr End address of the region.
 * @param[in] access_rights Access rights of this region.
 *
 * @retval 0 Successful in adding the region.
 * @retval -EINVAL Invalid values in function arguments.
 * @retval -ENOSPC Not enough free entries in the MPU map.
 */
static int mpu_map_region_add(struct xtensa_mpu_map *map,
			      uintptr_t start_addr, uintptr_t end_addr,
			      uint32_t access_rights)
{
	int ret;
	uint8_t first_enabled_idx = map->first_enabled_idx;
	uint8_t idx_s = 0;
	uint8_t idx_e = 0;
	uint32_t memory_type;
	struct xtensa_mpu_entry *entry_slot_s, *entry_slot_e = NULL;

	struct xtensa_mpu_entry *entries = map->entries;

	if (start_addr >= end_addr) {
		ret = -EINVAL;
		goto out;
	}

	memory_type = find_memory_type(start_addr, end_addr);

	if (first_enabled_idx >= XTENSA_MPU_NUM_ENTRIES) {
		/*
		 * Map is empty and has not been populated. We can simply
		 * put the entries at the end of map.
		 */

		first_enabled_idx = XTENSA_MPU_NUM_ENTRIES;

		/*
		 * If end address is the end of memory, we don't need an entry as
		 * the last entry in map covers through the end of memory.
		 */
		if (end_addr != END_OF_MEMORY_ADDR) {
			first_enabled_idx--;

			entry_slot_e = &entries[first_enabled_idx];

			/*
			 * Note that the ending entry is not enabled as it is merely
			 * marking the end of a region and is not the starting of
			 * another enabled MPU region.
			 */
			xtensa_mpu_entry_set(entry_slot_e, end_addr, false,
					     XTENSA_MPU_DEFAULT_ACCESS_RIGHTS,
					     XTENSA_MPU_DEFAULT_MEMORY_TYPE);
		}

		/* Add the starting entry. */
		first_enabled_idx--;

		entry_slot_s = &entries[first_enabled_idx];

		xtensa_mpu_entry_set(entry_slot_s, start_addr, true, access_rights, memory_type);

		/*
		 * Since we started with an empty map, adding a region is simple
		 * and we can bail at this point.
		 */
		goto end;
	}

	do {
		/*
		 * Figure out if we need to add new slots for either addresses.
		 * If the addresses match exactly the addresses current in map,
		 * we can reuse those entries without adding new one.
		 * If not, we need to find some free slots to insert new entries.
		 */

		entry_slot_s = find_exact_entry(entries, start_addr, first_enabled_idx, &idx_s);

		if (end_addr != END_OF_MEMORY_ADDR) {
			/*
			 * No need to add an entry for end of memory as it is covered by the last
			 * entry.
			 */
			entry_slot_e = find_exact_entry(entries, end_addr, first_enabled_idx,
							&idx_e);
		}

		/*
		 * One or both have no exact match. Need to find free slots.
		 * The end of memory never needs an entry.
		 */
		bool need_e = (end_addr != END_OF_MEMORY_ADDR) && (entry_slot_e == NULL);

		if ((entry_slot_s == NULL) || need_e) {
			uint8_t needed = ((entry_slot_s == NULL) ? 1 : 0) + (need_e ? 1 : 0);

			/* Check if there are enough empty slots. */
			if (first_enabled_idx < needed) {
				bool success;

				/* Try compacting the MPU map to free up some slots. */
				success = consolidate_entries(entries, &first_enabled_idx);
				if (success) {
					/* Try to find free slots after map is consolidated. */
					continue;
				}

				/*
				 * If we still do not have enough slots after compacting
				 * the MPU map. We bail.
				 */
				ret = -ENOSPC;
				goto out;
			}
		}

		/* We have enough information and space to proceed. */
		break;
	} while (true);

	/*
	 * Entry for ending of the region.
	 *
	 * If the end address matches one of the entry (entry_slot_e != NULL), we reuse
	 * this existing entry.
	 *
	 * If there is no exact address match in the map (entry_slot_e == NULL), we need to
	 * add a new entry in the map.
	 *
	 * Note that we need to preserve access rights and memory type of existing MPU map
	 * which will be done below.
	 *
	 * If the ending address is the end of memory, we don't have to worry about it as
	 * the last entry in the map covers through the end of map. Though we need to make
	 * sure the last entry is enabled and has the correct attributes, which will also
	 * be done below.
	 */
	if ((end_addr != END_OF_MEMORY_ADDR) && (entry_slot_e == NULL)) {
		struct xtensa_mpu_entry *prev_entry;
		struct xtensa_mpu_entry new_entry = {0};

		/*
		 * Access rights and memory type will be populated later
		 * as they need to preserve existing attributes. But be safe
		 * and use default for now.
		 */
		xtensa_mpu_entry_set(&new_entry, end_addr, false, XTENSA_MPU_DEFAULT_ACCESS_RIGHTS,
				     XTENSA_MPU_DEFAULT_MEMORY_TYPE);

		idx_e = entry_insert(entries, first_enabled_idx, &new_entry);
		first_enabled_idx--;

		entry_slot_e = &entries[idx_e];

		if (entry_slot_s != NULL) {
			/*
			 * Starting slot has a lower address, so it has been moved
			 * down by one to make room for the new entry.
			 */
			idx_s--;
			entry_slot_s = &entries[idx_s];
		}

		/*
		 * Preserve access rights and memory type of existing map if there is
		 * an existing entry before the newly added one. If the new one is
		 * at the beginning of the map, there is no existing attributes to
		 * preserve so we use the default attributes set above via
		 * xtensa_mpu_entry_set().
		 */
		if (idx_e != first_enabled_idx) {
			prev_entry = &entries[idx_e - 1];

			xtensa_mpu_entry_enable_set(entry_slot_e,
					xtensa_mpu_entry_enable_get(prev_entry));
			xtensa_mpu_entry_access_rights_set(entry_slot_e,
					xtensa_mpu_entry_access_rights_get(prev_entry));
			xtensa_mpu_entry_memory_type_set(entry_slot_e,
					xtensa_mpu_entry_memory_type_get(prev_entry));
		}
	}

	/*
	 * Entry for beginning of the region.
	 *
	 * If the start address matches one of the entry (entry_slot_s != NULL), we reuse
	 * this existing entry.
	 *
	 * If there is no exact address match in the map (entry_slot_s == NULL), we need to
	 * add a new entry in the map.
	 */
	if (entry_slot_s == NULL) {
		struct xtensa_mpu_entry new_entry = {0};

		xtensa_mpu_entry_set(&new_entry, start_addr, true, access_rights, memory_type);

		/*
		 * The ending slot has a higher address, so it stays where it is
		 * when inserting the new entry.
		 */
		idx_s = entry_insert(entries, first_enabled_idx, &new_entry);
		first_enabled_idx--;

		entry_slot_s = &entries[idx_s];
	} else {
		/* Update attributes if there is an existing entry. */
		xtensa_mpu_entry_set(entry_slot_s, start_addr, true, access_rights, memory_type);
	}

	if (end_addr == END_OF_MEMORY_ADDR) {
		/*
		 * If end_addr = 0xFFFFFFFFU, the incoming region goes to the end of memory.
		 * We set idx_e to beyond the entries so the loop below will go through
		 * all entries after the starting one to the end of map.
		 */
		idx_e = XCHAL_MPU_ENTRIES;
	}

	/*
	 * Any existing entries between the "newly" popluated start and
	 * end entries must bear the same attributes and enabled.
	 * So modify them here.
	 */
	for (int idx = idx_s + 1; idx < idx_e; idx++) {
		xtensa_mpu_entry_attributes_set(&entries[idx], access_rights, memory_type);
		xtensa_mpu_entry_enable_set(&entries[idx], true);
	}

end:
	ret = 0;

out:
	/* This may have changed even on failure, after consolidating the map. */
	map->first_enabled_idx = first_enabled_idx;

	return ret;
}

/**
 * Write the MPU map to hardware.
 *
 * Interrupts must be locked, so the MPU is not left half programmed for a
 * context switch or another write. All callers have them locked already:
 * boot code, context switch code, user mode entry, and memory domain
 * operations under z_mem_domain_lock.
 *
 * @param map Pointer to foreground MPU map.
 */
static inline void mpu_map_write(struct xtensa_mpu_map *map)
{
	int entry;

	__ASSERT_NO_MSG(!arch_cpu_irqs_are_enabled());

	/*
	 * Clear MPU entries first, then write MPU entries in reverse order.
	 *
	 * Remember that the boundary of each memory region is marked by
	 * two consecutive entries, and that the addresses of all entries,
	 * enabled or not, must not be in descending order (i.e. equal or
	 * increasing). To ensure this, we clear out the entries first then
	 * write them in reverse order. This avoids any intermediate invalid
	 * configuration with regard to ordering:
	 *
	 * - Entries below xtensa_mpu_hw_first_idx are already zero, so
	 *   clearing the others in ascending order only ever puts a zero
	 *   address above zero addresses.
	 *
	 * - When writing an entry in descending order, all entries below it
	 *   are zero and all entries above it have their final, sorted,
	 *   values.
	 *
	 * Entries below the first one in use in the map have a zero start
	 * address and are disabled in the map too, so they do not need to be
	 * written.
	 */
	for (entry = xtensa_mpu_hw_first_idx; entry < XTENSA_MPU_NUM_ENTRIES; entry++) {
		xtensa_mpu_entry_write((uint32_t)entry, 0U);
	}

	for (entry = XTENSA_MPU_NUM_ENTRIES - 1; entry >= (int)map->first_enabled_idx; entry--) {
		xtensa_mpu_entry_write(map->entries[entry].at.raw, map->entries[entry].as.raw);
	}

	xtensa_mpu_hw_first_idx = map->first_enabled_idx;

	/* Make the new map effective for instruction fetches. */
	barrier_isync_fence_full();

	xtensa_mpu_loaded_map = map;
}

#ifdef CONFIG_USERSPACE
/**
 * Write the MPU map associated with the thread.
 *
 * This is called when switching to a thread. Nothing is written if the
 * thread's map is already the one in the hardware: maps are written again
 * when edited, see mpu_map_sync().
 *
 * @param thread Pointer to thread with MPU map.
 */
void xtensa_mpu_thread_map_write(struct k_thread *thread)
{
	struct xtensa_mpu_map *map = thread->arch.mpu_map;

	if (map != xtensa_mpu_loaded_map) {
		mpu_map_write(map);
	}
}

/**
 * Reprogram the MPU if a map is the map in use.
 *
 * This must be called after editing a map so the hardware does not keep a
 * stale copy of it.
 *
 * @param map Pointer to the edited MPU map.
 */
static void mpu_map_sync(struct xtensa_mpu_map *map)
{
	if (map == xtensa_mpu_loaded_map) {
		mpu_map_write(map);
	}
}
#endif /* CONFIG_USERSPACE */

/**
 * Perform necessary steps to enable MPU.
 */
void xtensa_mpu_init(void)
{
	unsigned int entry;

	/* Disable all foreground segments before we start configuration. */
	xtensa_mpu_mpuenb_write(0);

	/*
	 * Clear the foreground MPU map so we can populate it later with valid entries.
	 * Note that we still need to make sure the map is valid, and cannot be totally
	 * zeroed.
	 */
	for (entry = 0; entry < XTENSA_MPU_NUM_ENTRIES; entry++) {
		/* Make sure to zero out everything as a start, especially the MBZ fields. */
		struct xtensa_mpu_entry ent = {0};

		/* Segment value must correspond to the index. */
		ent.at.p.segment = entry;

		/* Use default access rights for disabled entries. */
		ent.at.p.access_rights = XTENSA_MPU_DEFAULT_ACCESS_RIGHTS;

		/* Use default memory type for disabled entries. */
		ent.at.p.memory_type = XTENSA_MPU_DEFAULT_MEMORY_TYPE;

		xtensa_mpu_map_fg_kernel.entries[entry] = ent;
	}

	xtensa_mpu_map_fg_kernel.first_enabled_idx = XTENSA_MPU_NUM_ENTRIES;

	/*
	 * Add necessary MPU entries for the memory regions of Zephyr image.
	 */
	for (entry = 0; entry < (unsigned int)xtensa_mpu_ranges_num; entry++) {
		const struct xtensa_mpu_range *range = &xtensa_mpu_ranges[entry];

		int ret = mpu_map_region_add(&xtensa_mpu_map_fg_kernel,
					     range->start, range->end,
					     range->access_rights);

		ARG_UNUSED(ret);
		__ASSERT(ret == 0, "Unable to add region [0x%08x, 0x%08x): %d",
				   (unsigned int)range->start,
				   (unsigned int)range->end,
				   ret);
	}

	/* Consolidate entries so we have a compact map at boot. */
	(void)consolidate_entries(xtensa_mpu_map_fg_kernel.entries,
				  &xtensa_mpu_map_fg_kernel.first_enabled_idx);

	/* Write the map into hardware. There is no turning back now. */
	mpu_map_write(&xtensa_mpu_map_fg_kernel);
}

#ifdef CONFIG_USERSPACE
/**
 * Find the permission of a region at boot according to xtensa_mpu_ranges[].
 *
 * @param[in] start Start address of the region.
 * @param[in] end End address of the region.
 *
 * @return Access rights of the region at boot, XTENSA_MPU_ACCESS_P_RW_U_NA
 *         if no range in xtensa_mpu_ranges[] covers the region.
 */
static uint32_t find_boot_permission(const uintptr_t start, const uintptr_t end)
{
	/* Default is kernel only RW, same as background map. */
	uint32_t perms = XTENSA_MPU_ACCESS_P_RW_U_NA;

	/* Need to go through the whole list as it is possible that later
	 * entry in the array overrides previous entries, similar to how
	 * we process the array at boot.
	 */
	for (int i = 0; i < xtensa_mpu_ranges_num; i++) {
		const struct xtensa_mpu_range *region = &xtensa_mpu_ranges[i];

		if (IN_RANGE(start, region->start, region->end) &&
		    IN_RANGE(end, region->start, region->end)) {
			perms = region->access_rights;
		}
	}

	return perms;
}

/**
 * Make sure a region can be added to an MPU map without failing.
 *
 * Adding a region needs a free entry for each of its boundaries not
 * already marked by an entry. This consolidates the map until there are
 * enough free entries, which does not change the permissions it describes.
 *
 * @param[in,out] map Pointer to MPU map.
 * @param[in] start_addr Start address of the region.
 * @param[in] end_addr End address of the region.
 *
 * @retval true A region with these boundaries can be added to the map.
 * @retval false There are not enough free entries.
 */
static bool mpu_map_reserve(struct xtensa_mpu_map *map, uintptr_t start_addr, uintptr_t end_addr)
{
	uint8_t idx;

	do {
		uint8_t needed = 0U;

		if (find_exact_entry(map->entries, start_addr, map->first_enabled_idx, &idx) ==
		    NULL) {
			needed++;
		}

		if ((end_addr != END_OF_MEMORY_ADDR) &&
		    (find_exact_entry(map->entries, end_addr, map->first_enabled_idx, &idx) ==
		     NULL)) {
			needed++;
		}

		if (map->first_enabled_idx >= needed) {
			return true;
		}
	} while (consolidate_entries(map->entries, &map->first_enabled_idx));

	return false;
}

/**
 * Restore permissions of a memory region in the MPU map.
 *
 * This restores the permissions of a memory region back to what is
 * programmed at boot.
 *
 * @param[in,out] map Pointer to MPU map.
 * @param[in] start_addr Start address of the region.
 * @param[in] end_addr End address of the region.
 *
 * @retval 0 Successful in adding the region.
 * @retval -EINVAL Invalid values in function arguments.
 * @retval -ENOSPC Not enough free entries in the MPU map.
 */
static int mpu_map_region_restore(struct xtensa_mpu_map *map,
				  uintptr_t start_addr, uintptr_t end_addr)
{
	uint32_t access_rights = find_boot_permission(start_addr, end_addr);

	return mpu_map_region_add(map, start_addr, end_addr, access_rights);
}

int arch_mem_domain_init(struct k_mem_domain *domain)
{
	/* The hardware no longer holds this map if it was loaded. */
	if (xtensa_mpu_loaded_map == &domain->arch.mpu_map) {
		xtensa_mpu_loaded_map = NULL;
	}

	domain->arch.mpu_map = xtensa_mpu_map_fg_kernel;

	return 0;
}

int arch_mem_domain_max_partitions_get(void)
{
	/*
	 * Due to each memory region requiring 2 MPU entries to describe,
	 * it is hard to figure out how many partitions are available.
	 * For example, if all those partitions are contiguous, it only
	 * needs 2 entries (1 if the end of region already has an entry).
	 * If they are all disjoint, it will need (2 * n) entries to
	 * describe all of them. So just use CONFIG_MAX_DOMAIN_PARTITIONS
	 * here and let the application set this instead.
	 */
	return CONFIG_MAX_DOMAIN_PARTITIONS;
}

int arch_mem_domain_partition_remove(struct k_mem_domain *domain,
				     uint32_t partition_id)
{
	int ret;
	uint32_t perm;
	struct xtensa_mpu_map *map = &domain->arch.mpu_map;
	struct k_mem_partition *partition = &domain->partitions[partition_id];
	uintptr_t end_addr = partition->start + partition->size;

	if (end_addr <= partition->start) {
		ret = -EINVAL;
		goto out;
	}

	/*
	 * This is simply to get rid of the user permissions and retain
	 * whatever the kernel permissions are. So that we won't be
	 * setting the memory region permission incorrectly, for example,
	 * marking read only region writable.
	 *
	 * Note that Zephyr does not do RWX partitions so we can treat it
	 * as invalid.
	 */
	switch (partition->attr) {
	case XTENSA_MPU_ACCESS_P_RO_U_NA:
		__fallthrough;
	case XTENSA_MPU_ACCESS_P_RX_U_NA:
		__fallthrough;
	case XTENSA_MPU_ACCESS_P_RO_U_RO:
		__fallthrough;
	case XTENSA_MPU_ACCESS_P_RX_U_RX:
		perm = XTENSA_MPU_ACCESS_P_RO_U_NA;
		break;

	case XTENSA_MPU_ACCESS_P_RW_U_NA:
		__fallthrough;
	case XTENSA_MPU_ACCESS_P_RWX_U_NA:
		__fallthrough;
	case XTENSA_MPU_ACCESS_P_RW_U_RWX:
		__fallthrough;
	case XTENSA_MPU_ACCESS_P_RW_U_RO:
		__fallthrough;
	case XTENSA_MPU_ACCESS_P_RWX_U_RX:
		__fallthrough;
	case XTENSA_MPU_ACCESS_P_RW_U_RW:
		__fallthrough;
	case XTENSA_MPU_ACCESS_P_RWX_U_RWX:
		perm = XTENSA_MPU_ACCESS_P_RW_U_NA;
		break;

	default:
		/* _P_X_U_NA is not a valid permission for userspace, so ignore.
		 * _P_NA_U_X becomes _P_NA_U_NA when removing user permissions.
		 * _P_WO_U_WO has not kernel only counterpart so just force no access.
		 * If we get here with _P_NA_P_NA, there is something seriously
		 * wrong with the userspace and/or application code.
		 */
		perm = XTENSA_MPU_ACCESS_P_NA_U_NA;
		break;
	}

	/*
	 * Reset the memory region attributes by simply "adding"
	 * a region with default attributes. If entries already
	 * exist for the region, the corresponding entries will
	 * be updated with the default attributes. Or new entries
	 * will be added to carve a hole in existing regions.
	 */
	ret = mpu_map_region_add(map, partition->start, end_addr, perm);

	mpu_map_sync(map);

out:
	return ret;
}

int arch_mem_domain_partition_add(struct k_mem_domain *domain,
				  uint32_t partition_id)
{
	int ret;
	struct xtensa_mpu_map *map = &domain->arch.mpu_map;
	struct k_mem_partition *partition = &domain->partitions[partition_id];
	uintptr_t end_addr = partition->start + partition->size;

	if (end_addr <= partition->start) {
		ret = -EINVAL;
		goto out;
	}

	/*
	 * Memory domains are configured by supervisor code only, so this
	 * is a programming error.
	 */
	__ASSERT(xtensa_mpu_access_rights_is_valid(partition->attr), "Invalid access rights 0x%x",
		 partition->attr);

	ret = mpu_map_region_add(map, partition->start, end_addr,
				 (uint8_t)partition->attr);

	mpu_map_sync(map);

out:
	return ret;
}

int arch_mem_domain_thread_add(struct k_thread *thread)
{
	int ret = 0;

	/* New memory domain we are being added to */
	struct k_mem_domain *domain = thread->mem_domain_info.mem_domain;

	/*
	 * this is only set for threads that were migrating from some other
	 * memory domain; new threads this is NULL.
	 */
	struct xtensa_mpu_map *old_map = thread->arch.mpu_map;

	bool is_user = k_thread_is_user_thread(thread);
	bool is_migration = (old_map != NULL) && is_user;
	uintptr_t stack_end_addr = thread->stack_info.start + thread->stack_info.size;

	if (stack_end_addr < thread->stack_info.start) {
		/* Account for wrapping around back to 0. */
		stack_end_addr = END_OF_MEMORY_ADDR;
	}

	/*
	 * If we are migrating from one memory domain to another, we need to
	 * allow USER access to the thread's stack in its new domain and remove
	 * access from the old domain.
	 *
	 * If we are not migrating, adding stack access permission is done in
	 * xtensa_user_stack_perms().
	 */
	if (is_migration) {
		/*
		 * Removing the stack from the old map below must not fail, or
		 * the old domain would keep access to it. Make room for it
		 * first, so a failure leaves the thread in its old domain.
		 */
		if (!mpu_map_reserve(old_map, thread->stack_info.start, stack_end_addr)) {
			ret = -ENOSPC;
			goto fail;
		}

		/*
		 * Add stack to new domain's MPU map. This fails if there are
		 * no more available slots in the map, in which case the thread
		 * must keep running with its old map.
		 */
		ret = mpu_map_region_add(&domain->arch.mpu_map,
					 thread->stack_info.start, stack_end_addr,
					 XTENSA_MPU_ACCESS_P_RW_U_RW);
		if (ret != 0) {
			goto fail;
		}
	}

	thread->arch.mpu_map = &domain->arch.mpu_map;

	if (is_migration) {
		/*
		 * Remove stack from old MPU map by...
		 * "adding" a new memory region to the map
		 * as this carves a hole in the existing map.
		 *
		 * There is room for it, see above. Should it fail anyway, the
		 * thread is a member of the new domain nonetheless, so this is
		 * not reported to the caller.
		 */
		ret = mpu_map_region_restore(old_map,
					     thread->stack_info.start, stack_end_addr);
		__ASSERT_NO_MSG(ret == 0);
		ret = 0;
	}

	/*
	 * Need to switch to new MPU map if this is the current
	 * running thread. Otherwise, the running thread may be using
	 * one of the maps edited above.
	 */
	if (thread == _current_cpu->current) {
		xtensa_mpu_thread_map_write(thread);
	} else if (is_migration) {
		mpu_map_sync(&domain->arch.mpu_map);
		mpu_map_sync(old_map);
	}

	return ret;

fail:
	/*
	 * Consolidation may have rewritten the maps, without changing the
	 * permissions they describe. Keep the hardware in step anyway.
	 */
	mpu_map_sync(&domain->arch.mpu_map);
	mpu_map_sync(old_map);

	return ret;
}

int arch_mem_domain_thread_remove(struct k_thread *thread)
{
	uintptr_t stack_end_addr;
	int ret;

	struct k_mem_domain *domain = thread->mem_domain_info.mem_domain;

	if (!k_thread_is_user_thread(thread)) {
		ret = 0;
		goto out;
	}

	if ((thread->base.thread_state & _THREAD_DEAD) == 0) {
		/* Thread is migrating to another memory domain and not
		 * exiting for good; we weren't called from
		 * z_thread_abort().  Resetting the stack region will
		 * take place in the forthcoming thread_add() call.
		 */
		ret = 0;
		goto out;
	}

	stack_end_addr = thread->stack_info.start + thread->stack_info.size;
	if (stack_end_addr < thread->stack_info.start) {
		/* Account for wrapping around back to 0. */
		stack_end_addr = END_OF_MEMORY_ADDR;
	}

	/*
	 * Restore permissions on the thread's stack area since it is no
	 * longer a member of the domain.
	 */
	ret = mpu_map_region_restore(&domain->arch.mpu_map,
				     thread->stack_info.start, stack_end_addr);

	/*
	 * The thread is not necessarily the running one, e.g. when it is
	 * being aborted by a thread in another domain.
	 */
	mpu_map_sync(&domain->arch.mpu_map);

out:
	return ret;
}

/** Access rights allowing user mode reads. */
#define MPU_RIGHTS_USER_READ                                                                       \
	(BIT(XTENSA_MPU_ACCESS_P_RW_U_RWX) | BIT(XTENSA_MPU_ACCESS_P_RW_U_RO) |                    \
	 BIT(XTENSA_MPU_ACCESS_P_RWX_U_RX) | BIT(XTENSA_MPU_ACCESS_P_RO_U_RO) |                    \
	 BIT(XTENSA_MPU_ACCESS_P_RX_U_RX) | BIT(XTENSA_MPU_ACCESS_P_RW_U_RW) |                     \
	 BIT(XTENSA_MPU_ACCESS_P_RWX_U_RWX))

/** Access rights allowing user mode writes. */
#define MPU_RIGHTS_USER_WRITE                                                                      \
	(BIT(XTENSA_MPU_ACCESS_P_WO_U_WO) | BIT(XTENSA_MPU_ACCESS_P_RW_U_RWX) |                    \
	 BIT(XTENSA_MPU_ACCESS_P_RW_U_RW) | BIT(XTENSA_MPU_ACCESS_P_RWX_U_RWX))

/** Access rights allowing kernel mode reads. */
#define MPU_RIGHTS_KERNEL_READ                                                                     \
	(BIT(XTENSA_MPU_ACCESS_P_RO_U_NA) | BIT(XTENSA_MPU_ACCESS_P_RX_U_NA) |                     \
	 BIT(XTENSA_MPU_ACCESS_P_RW_U_NA) | BIT(XTENSA_MPU_ACCESS_P_RWX_U_NA) |                    \
	 MPU_RIGHTS_USER_READ)

/**
 * Check the access rights of a memory region in the loaded MPU map.
 *
 * @param addr Start address of the region.
 * @param size Size of the region.
 * @param rights_mask Bitmask of the allowed access rights, BIT(rights) for
 *                    each of them.
 *
 * @retval 0 All of the region has allowed access rights.
 * @retval -EINVAL The region wraps around the address space.
 * @retval -EPERM Part of the region has other access rights.
 */
static int mpu_buffer_check(const void *addr, size_t size, uint32_t rights_mask)
{
	uintptr_t aligned_addr;
	size_t aligned_size, addr_offset;
	int ret = -EINVAL;

	/* addr/size arbitrary, fix this up into an aligned region */
	aligned_addr = ROUND_DOWN((uintptr_t)addr, XCHAL_MPU_ALIGN);
	addr_offset = (uintptr_t)addr - aligned_addr;

	if (size_add_overflow(size, addr_offset, &aligned_size) ||
	    (size > (UINTPTR_MAX - (uintptr_t)addr))) {
		goto out;
	}

	aligned_size = ROUND_UP(size + addr_offset, XCHAL_MPU_ALIGN);
	if (aligned_size < size) {
		/* Round-up wrapped */
		goto out;
	}

	for (size_t offset = 0; offset < aligned_size; offset += XCHAL_MPU_ALIGN) {
		uint32_t probed = xtensa_pptlb_probe(aligned_addr + offset);
		uint32_t access_rights;

		if ((probed & XTENSA_MPU_PROBE_VALID_ENTRY_MASK) == 0U) {
			/* There is no foreground or background entry associated
			 * with the region.
			 */
			ret = -EPERM;
			goto out;
		}

		access_rights = (probed & XTENSA_MPU_PPTLB_ACCESS_RIGHTS_MASK) >>
				XTENSA_MPU_PPTLB_ACCESS_RIGHTS_SHIFT;

		if ((rights_mask & BIT(access_rights)) == 0U) {
			ret = -EPERM;
			goto out;
		}
	}

	ret = 0;

out:
	return ret;
}

int arch_buffer_validate(const void *addr, size_t size, int write)
{
	return mpu_buffer_check(addr, size,
				(write != 0) ? MPU_RIGHTS_USER_WRITE : MPU_RIGHTS_USER_READ);
}

bool xtensa_buffer_is_kernel_readable(const void *addr, size_t size)
{
	return mpu_buffer_check(addr, size, MPU_RIGHTS_KERNEL_READ) == 0;
}

/**
 * @brief Clear a user thread's stack and grant the thread access to it.
 *
 * @param thread User thread.
 */
void xtensa_user_stack_perms(struct k_thread *thread)
{
	int ret;

	uintptr_t stack_end_addr = thread->stack_info.start + thread->stack_info.size;

	if (stack_end_addr < thread->stack_info.start) {
		/* Account for wrapping around back to 0. */
		stack_end_addr = END_OF_MEMORY_ADDR;
	}

	(void)memset((void *)thread->stack_info.start,
		     (IS_ENABLED(CONFIG_INIT_STACKS)) ? 0xAA : 0x00,
		     thread->stack_info.size - thread->stack_info.delta);

	/* Add stack to new domain's MPU map. */
	ret = mpu_map_region_add(thread->arch.mpu_map,
				 thread->stack_info.start, stack_end_addr,
				 XTENSA_MPU_ACCESS_P_RW_U_RW);

	/*
	 * Probably this fails due to no more available slots in MPU map.
	 * We cannot proceed with this thread as memory access permissions
	 * would be all wrong. So we do a kernel OOPS here.
	 *
	 * Note that we cannot use ASSERT at this point as we are running in
	 * the privilege stack and yet the thread USER flag enabled. Any access
	 * to the runtime built assertion string will fail arch_buffer_validate(),
	 * resulting in cryptic error messages.
	 *
	 * Another note is that we use arch_syscall_oops() directly instead of
	 * K_OOPS() because K_OOPS() passes _current->syscall_frame to
	 * arch_syscall_oops() but we are not sure if ->syscall_frame has been
	 * setup correctly (or rather, cleared when we are here). Just to be safe
	 * so we call arch_syscall_oops(NULL) directly here.
	 */
	if (ret != 0) {
		arch_syscall_oops(NULL);
	}

	/* The map is the one in use, and has just been edited. */
	mpu_map_write(thread->arch.mpu_map);
}

#endif /* CONFIG_USERSPACE */
