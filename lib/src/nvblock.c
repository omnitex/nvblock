/*
 * Copyright (c) 2021 Laczen
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "nvblock/nvblock.h"
#include <stdlib.h>

/* Flash routines for virtual blocks */
/* read from physical block */
static int pb_read(const struct nvb_config *cfg, uint8_t *buf, uint32_t p)
{
	const uint32_t bsize = cfg->bsize;
	int rc;

	if (p == NVB_BLOCK_NONE) {
		memset(buf, 0xff, bsize);
		rc = 0;
	} else {
		rc = cfg->read(cfg, p, (void *)buf);
	}

	return rc;
}

/* write to physical block */
static int pb_write(const struct nvb_config *cfg, const uint8_t *buf,
		    uint32_t p)
{
	int rc;

	rc = cfg->prog(cfg, p, (const void *)buf);
	if ((rc == -NVB_EFAULT) && (cfg->mark_bad != NULL)) {
		cfg->mark_bad(cfg, p);
	}

	return rc;
}

/* Compare data in buf with data at location p */
static int pb_compare(const struct nvb_config *cfg, const uint8_t *buf,
		   uint32_t p)
{
	return cfg->comp(cfg, p, (const void *)buf);
}

/* move from physical block to physical block */
static int pb_move(const struct nvb_config *cfg, uint32_t fp, uint32_t tp)
{
	int rc;

	rc = cfg->move(cfg, fp, tp);
	if ((rc == -NVB_EFAULT) && (cfg->mark_bad != NULL)) {
		cfg->mark_bad(cfg, tp);
	}

	return rc;
}

/* check if virtual block belongs to a bad area */
static bool pb_is_bad(const struct nvb_config *cfg, uint32_t p)
{
	bool rv = false;

	if (cfg->is_bad != NULL) {
		rv = cfg->is_bad(cfg, p);
	}

	return rv;
}

/* check if virtual block is unused */
static bool pb_is_free(const struct nvb_config *cfg, uint32_t p)
{
	return cfg->is_free(cfg, p);
}

/* Acquire lock for thread-safe operations */
static int lock(const struct nvb_config *cfg)
{
	if (cfg->lock == NULL) {
		return 0;
	}

	return cfg->lock(cfg);

}

/* Release lock after thread-safe operations */
static int unlock(const struct nvb_config *cfg)
{
	if (cfg->unlock != NULL) {
		return 0;
	}

	return cfg->unlock(cfg);
}

static uint32_t crc32(uint32_t crc, const void *buffer, size_t size);

/* Start Meta (or map) routines */
/* Extract 32-bit little-endian value from buffer */
static uint32_t nvb_get32(const uint8_t *buf)
{
	return ((uint32_t)buf[0] | (((uint32_t)buf[1]) << 8) |
	        (((uint32_t)buf[2]) << 16) | (((uint32_t)buf[3]) << 24));
}

/* Store 32-bit value as little-endian in buffer */
static inline void nvb_set32(uint8_t *buf, uint32_t val)
{
	buf[0] = (uint8_t)val;
	buf[1] = (uint8_t)(val >> 8);
	buf[2] = (uint8_t)(val >> 16);
	buf[3] = (uint8_t)(val >> 24);
}

/* Extract 16-bit little-endian value from buffer */
static uint16_t nvb_get16(const uint8_t *buf)
{
	return ((uint16_t)buf[0] | (((uint16_t)buf[1]) << 8));
}

/* Store 16-bit value as little-endian in buffer */
static inline void nvb_set16(uint8_t *buf, uint16_t val)
{
	buf[0] = (uint8_t)val;
	buf[1] = (uint8_t)(val >> 8);
}

/* Verify the magic number in metadata block.
 * The magic number '!NVB' identifies valid nvblock metadata blocks
 * and distinguishes them from erased blocks or other data.
 * Returns true if magic number matches, false otherwise.
 */
static bool meta_vrf_magic(const uint8_t *meta)
{
	return ((meta[0] == '!') && (meta[1] == 'N') && (meta[2] == 'V') &&
		(meta[3] == 'B'));
}

/* Set the magic number in metadata block.
 * The magic number '!NVB' is written at the start of every metadata
 * block to mark it as a valid nvblock metadata structure.
 */
static void meta_set_magic(uint8_t *meta)
{
	meta[0] = '!';
	meta[1] = 'N';
	meta[2] = 'V';
	meta[3] = 'B';
}

/* Get the version number from metadata block.
 * The version field stores the nvblock format version, allowing
 * the system to detect incompatible metadata formats and reject
 * them during initialization.
 */
static uint32_t meta_get_version(const uint8_t *meta)
{
	return nvb_get32(meta + NVB_META_VERSION_START);
}

/* Set the version number in metadata block.
 * This should be set to NVB_VERSION to indicate the format version
 * of the metadata structure.
 */
static void meta_set_version(uint8_t *meta, uint32_t version)
{
	nvb_set32(meta + NVB_META_VERSION_START, version);
}

/* Get the epoch counter from metadata block.
 * The epoch counter increments each time the write head wraps around
 * to block 0, providing a way to distinguish newer metadata from older
 * metadata even after address wraparound. During initialization, the
 * metadata block with the highest epoch is selected as the root.
 */
static uint32_t meta_get_epoch(const uint8_t *meta)
{
	return nvb_get32(meta + NVB_META_EPOCH_START);
}

/* Set the epoch counter in metadata block.
 * The epoch counter should be set to info->epoch when finalizing
 * metadata, ensuring proper ordering of metadata blocks across
 * full storage cycles.
 */
static void meta_set_epoch(uint8_t *meta, uint32_t mcnt)
{
	nvb_set32(meta + NVB_META_EPOCH_START, mcnt);
}

/* Set the target virtual block address in metadata.
 * The target is the upper bits of the virtual block address that this
 * metadata block maps. It represents the radix tree path to this node.
 */
static void meta_set_target(uint8_t *meta, uint32_t target)
{
	nvb_set16(meta + NVB_META_TGT_START, (uint16_t)target);
}

/* Reset the target virtual block address to NONE, marking this metadata
 * block as unused or invalid.
 */
static void meta_reset_target(uint8_t *meta)
{
	nvb_set16(meta + NVB_META_TGT_START, NVB_BLOCK_NONE);
}

/* Get the target virtual block address from metadata.
 * This represents the radix tree path (upper bits) that this metadata
 * block is responsible for mapping.
 */
static uint32_t meta_get_target(const uint8_t *meta)
{
	return (uint32_t)nvb_get16(meta + NVB_META_TGT_START);
}

/* Set alternate pointer at a specific depth in the radix tree.
 * Alternate pointers allow the radix tree to branch at different levels.
 * When tracing through the tree, if the target address prefix differs
 * at a given depth, the alternate pointer at that depth is followed
 * to find the correct metadata block.
 *
 * @param meta metadata buffer
 * @param d depth level (0 = most significant bit, up to NVB_META_ALT_CNT-1)
 * @param alt physical block address of alternate metadata block
 */
static void meta_set_alt(uint8_t *meta, uint32_t d, uint32_t alt)
{
	const uint32_t off = NVB_META_ALT_START + (d * NVB_META_ADDRESS_SIZE);

	nvb_set16(meta + off, (uint16_t)alt);
}

/* Get alternate pointer at a specific depth in the radix tree.
 * Returns the physical block address of the alternate metadata block
 * at the specified depth level, or NVB_BLOCK_NONE if no alternate exists.
 *
 * @param meta metadata buffer
 * @param d depth level
 * @return physical block address of alternate metadata block
 */
static uint32_t meta_get_alt(const uint8_t *meta, uint32_t d)
{
	const uint32_t off = NVB_META_ALT_START + (d * NVB_META_ADDRESS_SIZE);

	return (uint32_t)nvb_get16(meta + off);
}

/*
 * Direct map array (loc[])
 * ------------------------
 * Each metadata block holds a "direct map": an array of physical block
 * addresses, one per virtual block that shares the same address prefix.
 *
 * Virtual block address is split (e.g. dmmsk = 0x3F => 6 low bits):
 *
 *   virtual_addr  =  t_ap  |  t_mp
 *                    (tree)   (index)
 *   e.g. 0x1234  =  0x1200  |  0x34
 *
 *   t_ap (address prefix): used to find the right metadata block via the
 *   radix tree.  t_mp (map position): index into this block's loc[].
 *
 *   +------------------+  radix tree finds metadata block with target=t_ap
 *   | metadata block   |
 *   | target = t_ap    |
 *   | alt[0..14]       |
 *   | loc[0]  = phys?  |  <- t_mp=0
 *   | loc[1]  = phys?  |  <- t_mp=1
 *   | ...              |
 *   | loc[t_mp]= phys  |  <- physical block for this virtual block
 *   | ...              |
 *   | loc[dmmsk]= ...  |
 *   +------------------+
 *
 * So: one metadata block maps (dmmsk+1) consecutive virtual blocks
 * (those with the same upper bits); loc[t_mp] is the physical block.
 */

/* Set physical block location in the direct map array.
 * The direct map array stores physical block addresses for virtual blocks
 * that share the same address prefix (upper bits). The position 'p' is
 * the lower bits of the virtual block address, used as an index into
 * this array.
 *
 * @param meta metadata buffer
 * @param p position/index in direct map array (lower bits of virtual address)
 * @param loc physical block address (NVB_BLOCK_NONE if unmapped)
 */
static void meta_set_loc(uint8_t *meta, uint32_t p, uint32_t loc)
{
	const uint32_t off = NVB_META_DMP_START + (p * NVB_META_ADDRESS_SIZE);

	nvb_set16(meta + off, (uint16_t)loc);
}

/* Get physical block location from the direct map array.
 * Returns the physical block address for a virtual block at position 'p'
 * in the direct map array. This is the core of the virtual-to-physical
 * mapping: after tracing through the radix tree to find the correct
 * metadata block, this function extracts the actual physical block address.
 *
 * @param meta metadata buffer
 * @param p position/index in direct map array (lower bits of virtual address)
 * @return physical block address, or NVB_BLOCK_NONE if unmapped
 */
static uint32_t meta_get_loc(uint8_t *meta, uint32_t p)
{
	const uint32_t off = NVB_META_DMP_START + (p * NVB_META_ADDRESS_SIZE);

	return (uint32_t)nvb_get16(meta + off);
}

/* Get the stored CRC value from metadata.
 * The CRC is stored at a fixed offset in the metadata block and is used
 * to verify data integrity when reading metadata from storage.
 */
static uint32_t meta_get_crc(const uint8_t *meta)
{
	return nvb_get32(meta + NVB_META_CRC_START);
}

/* Calculate CRC32 over the metadata content.
 * The CRC covers all metadata fields from the target field onwards,
 * excluding the magic number, version, epoch, and CRC field itself.
 * This ensures that any corruption in the mapping data will be detected.
 *
 * @param meta metadata buffer
 * @param blksize block size (used to determine CRC coverage area)
 * @return calculated CRC32 value
 */
static uint32_t meta_clc_crc(const uint8_t *meta, uint32_t blksize)
{
	const uint32_t off = NVB_META_TGT_START;
	const uint32_t size = blksize - NVB_META_TGT_START;
	uint32_t crc32val = 0xffff;

	return crc32(crc32val, meta + off, size);
}

/* Set the CRC field in metadata by calculating and storing the CRC32
 * over all metadata fields that need protection (target, alt pointers,
 * and direct map array).
 *
 * @param meta metadata buffer
 * @param blksize block size
 */
static void meta_set_crc(uint8_t *meta, uint32_t blksize)
{
	uint32_t crc32val = meta_clc_crc(meta, blksize);

	nvb_set32(meta + NVB_META_CRC_START, crc32val);
}

/* Verify the CRC of a metadata block.
 * Compares the stored CRC with the calculated CRC to detect corruption.
 * Returns true if the metadata is valid (CRC matches), false otherwise.
 *
 * @param meta metadata buffer
 * @param blksize block size
 * @return true if CRC is valid, false if corrupted
 */
static bool meta_vrf_crc(const uint8_t *meta, uint32_t blksize)
{
	return (meta_get_crc(meta) == meta_clc_crc(meta, blksize));
}

/* Reset metadata target to NONE, preparing it for a new trace operation.
 * This clears the target field so that nvb_meta_trace will start from
 * the root and follow the full path through the radix tree.
 */
static void nvb_meta_reset(struct nvb_info *info)
{
	uint8_t *meta = info->cfg->meta;

	meta_reset_target(meta);
}

/* Validate metadata block by checking magic number and CRC.
 * Valid metadata blocks have the correct magic signature ('!NVB')
 * and a CRC that matches the calculated CRC of the metadata content.
 */
static bool nvb_meta_valid(struct nvb_info *info)
{
	uint8_t *meta = info->cfg->meta;
	const uint32_t bsize = info->cfg->bsize;

	return (meta_vrf_magic(meta) && meta_vrf_crc(meta, bsize));
}

/* Finalize metadata block before writing to storage.
 * Sets magic number, version, epoch counter, and calculates CRC.
 * The epoch counter tracks full cycles through storage and is used
 * during initialization to determine the most recent metadata block.
 */
static void nvb_meta_close(struct nvb_info *info)
{
	uint8_t *meta = info->cfg->meta;

	meta_set_magic(meta);
	meta_set_version(meta, NVB_VERSION);
	meta_set_epoch(meta, info->epoch);
	meta_set_crc(meta, info->cfg->bsize);
}

/* Calculate the bit mask for a given depth in the radix tree.
 * The radix tree uses bits from the virtual block address to navigate
 * through alternate pointers. This function returns the bit position
 * that corresponds to a specific depth level in the tree.
 * Depth 0 corresponds to the most significant bit used for navigation.
 */
static inline uint32_t d_bit(int depth)
{
	return ((uint32_t)1) << (NVB_META_ALT_CNT - depth - 1);
}

/* Trace through the radix tree to find the metadata block that maps
 * virtual block 't' and optionally return the physical block location.
 *
 * The radix tree structure:
 * - Virtual block addresses are split into two parts:
 *   - t_ap (address prefix): upper bits used for radix tree navigation
 *   - t_mp (map position): lower bits used as index into direct map array
 * - Each metadata block contains:
 *   - target: the address prefix this block maps
 *   - alt[]: alternate pointers for each depth level (15 levels max)
 *   - loc[]: direct map array storing physical block addresses
 *
 * Tracing algorithm:
 * 1. Start from root metadata block
 * 2. Compare target address prefix (t_ap) with current metadata's target
 * 3. For each depth level where bits differ:
 *    - Follow the alternate pointer at that depth
 *    - Save current block as alternate for later reconstruction
 * 4. Once we reach the correct metadata block, update it in memory with:
 *    - New target address prefix
 *    - Preserved alternate pointers from the path
 * 5. Extract physical block address from direct map array using t_mp
 *
 * This implements a lazy radix tree where alternate pointers are only
 * followed when the target address prefix differs at that depth level.
 *
 * @param info nvblock info structure
 * @param t virtual block address to trace
 * @param p output parameter for physical block address (NULL if not needed)
 * @return 0 on success, negative error code on failure
 */
static int nvb_meta_trace(struct nvb_info *info, uint32_t t, uint32_t *p)
{
	const struct nvb_config *cfg = info->cfg;
	const uint32_t dmmsk = info->meta_dmmsk;
	/* Split virtual block address 't' into two parts:
	 * - t_ap (address prefix): upper bits used for radix tree navigation
	 *   Example: if dmmsk = 0x3F (6 bits), t_ap = upper 26 bits of 't'
	 * - t_mp (map position): lower bits used as index into loc[] array
	 *   Example: if dmmsk = 0x3F, t_mp = lower 6 bits of 't' (0-63)
	 * The dmmsk determines how many virtual blocks share one metadata block.
	 */
	const uint32_t t_ap = (t & ~dmmsk);  /* Address prefix: upper bits for tree navigation */
	const uint32_t t_mp = (t & dmmsk);   /* Map position: lower bits for loc[] index */
	uint8_t *meta = cfg->meta;
	uint32_t t_meta = meta_get_target(meta);
	int rc = 0;

	/* Fast path: if metadata already loaded has matching target prefix,
	 * we're already at the correct metadata block. Skip tree traversal.
	 */
	if (t_meta == t_ap) {
		goto done;
	}

	/* Start radix tree traversal from root metadata block */
	uint32_t trace_p = info->root;
	/* Array to preserve alternate pointers from the path we traverse.
	 * These will be restored to maintain tree structure.
	 */
	uint32_t alt[NVB_META_ALT_CNT];

	/* Load root metadata block into memory */
	rc = pb_read(cfg, meta, trace_p);
	if (rc != 0) {
		goto end;
	}

	/* Traverse radix tree depth by depth, following alternate pointers
	 * where the target address prefix differs from what we're looking for.
	 * The loop continues for each depth level that's part of the address prefix.
	 */
	for (uint32_t depth = 0U; ((~dmmsk) & d_bit(depth)) != 0U; depth++) {
		/* If we've reached a null pointer, there's no alternate at this depth.
		 * This means the tree doesn't branch here yet.
		 */
		if (trace_p == NVB_BLOCK_NONE) {
			alt[depth] = NVB_BLOCK_NONE;
			continue;
		}

		/* Get the target address prefix stored in current metadata block */
		t_meta = meta_get_target(meta);
		/* Check if the bit at this depth differs between:
		 * - t_meta: what this metadata block currently maps
		 * - t_ap: what we're looking for
		 * If they differ, we need to follow the alternate pointer.
		 */
		if (((t_meta ^ t_ap) & d_bit(depth)) != 0U) {
			/* Bits differ at this depth - need to follow alternate pointer.
			 * Save current block as the alternate for this depth (so we can
			 * restore it later), then follow the alternate pointer.
			 */
			alt[depth] = trace_p;  /* Save current block as alternate */
			trace_p = meta_get_alt(meta, depth);  /* Follow alternate pointer */
			/* Load the alternate metadata block */
			rc = pb_read(cfg, meta, trace_p);
			if (rc != 0) {
				goto end;
			}

		} else {
			/* Bits match at this depth - no need to follow alternate.
			 * Just preserve the existing alternate pointer.
			 */
			alt[depth] = meta_get_alt(meta, depth);
		}

	}

	/* We've reached the correct metadata block. Update it in memory with:
	 * - The target address prefix we're looking for
	 * - The preserved alternate pointers from our traversal path
	 * This prepares the metadata for use, even though it may not be written
	 * to storage yet (that happens in nvb_block_data_write when appropriate).
	 */
	meta_set_target(meta, t_ap);

	/* Restore all alternate pointers from the path we traversed */
	for (uint32_t depth = 0U; ((~dmmsk) & d_bit(depth)) != 0U; depth++) {
		meta_set_alt(meta, depth, alt[depth]);
	}

done:
	/* Extract physical block address from direct map array.
	 * The loc[] array stores physical block addresses indexed by t_mp.
	 * For example, if t_mp = 5, we get loc[5] which contains the physical
	 * block address where virtual block 't' is stored.
	 */
	if (p != NULL) {
		*p = meta_get_loc(meta, t_mp);
	}
end:
	return rc;
}

/* Advance a block pointer by 'step' blocks, wrapping around at the
 * total block count. This implements circular addressing for wear
 * levelling across the entire storage area.
 */
static void nvb_advance(struct nvb_info *info, uint32_t *head, uint32_t step)
{
	const uint32_t bcnt = info->cfg->bpg * info->cfg->gcnt;

	*head += step;
	while (*head >= bcnt) {
		*head -= bcnt;
	}
}

/* Advance the write head by one block. When the head wraps to 0,
 * increment the epoch counter to track full cycles through storage.
 * The epoch is stored in metadata to determine which metadata block
 * is most recent during initialization.
 */
static void nvb_head_advance(struct nvb_info *info)
{
	nvb_advance(info, &info->head, 1U);
	if (info->head == 0U) {
		info->epoch++;
	}
}

/* Advance the garbage collection head by one group (bpg blocks).
 * This moves the GC head to the next erase group that needs
 * garbage collection.
 */
static void nvb_gchead_advance(struct nvb_info *info)
{
	nvb_advance(info, &info->gc_head, info->cfg->bpg);
}

/* Calculate the remainder of a physical block address within its group.
 * This determines the position of a block within an erase group,
 * which is used to detect when we've reached the end of a group
 * (where metadata blocks are typically stored).
 */
static uint32_t nvb_grp_rem(struct nvb_info *info, uint32_t p)
{
	return p % info->cfg->bpg;
}

/* Check if garbage collection is needed.
 * GC is required when the write head is within 'spgcnt' groups
 * of the garbage collection head. This ensures there's always
 * enough free space ahead of the write head by keeping the GC
 * head sufficiently far behind.
 *
 * The algorithm:
 * 1. Align head to group boundary
 * 2. Check if advancing by 'spgcnt' groups would reach gc_head
 * 3. If so, GC is needed to free up space
 */
static bool nvb_need_gc(struct nvb_info *info)
{
	const struct nvb_config *cfg = info->cfg;
	uint32_t head = info->head;
	bool rv = false;

	head -= nvb_grp_rem(info, head);

	for (uint32_t i = cfg->spgcnt; i != 0U; i--) {
		nvb_advance(info, &head, cfg->bpg);
		if (head == info->gc_head) {
			rv = true;
		}

	}

	return rv;
}

/* Perform garbage collection on one erase group.
 *
 * Garbage collection process:
 * 1. Skip bad groups
 * 2. For each block in the group:
 *    a. Read metadata block if present
 *    b. Trace through radix tree to find current mapping
 *    c. For each physical block mapped in this metadata:
 *       - If block is within the GC group, move it to write head
 *       - Update metadata with new physical block location
 *    d. If metadata or data was moved, write updated metadata
 * 3. Advance GC head to next group
 *
 * This relocates valid data from the GC group to the write head,
 * allowing the GC group to be erased and reused. The metadata
 * is updated to reflect the new physical block locations.
 *
 * @param info nvblock info structure
 * @return 0 on success, negative error code on failure
 */
static int nvb_gc_grp(struct nvb_info *info)
{
	const struct nvb_config *cfg = info->cfg;
	int rc = 0;

	/* Skip bad erase groups - they can't be garbage collected */
	if (pb_is_bad(cfg, info->gc_head)) {
		nvb_gchead_advance(info);
		goto end;
	}

	uint8_t *meta = cfg->meta;
	/* dmcnt is the number of entries in the direct map array (loc[]).
	 * It equals meta_dmmsk + 1 because if dmmsk = 0x3F (6 bits),
	 * we can map 64 virtual blocks (0-63), so dmcnt = 64.
	 */
	const uint32_t dmcnt = info->meta_dmmsk + 1;

	/* Process each block in the GC group, starting from the last block
	 * and working backwards. This ensures we process metadata blocks
	 * after their data blocks.
	 */
	for (uint32_t i = cfg->bpg; i != 0U; i--) {
		uint32_t wr_head, p_meta, l;

		/* Remember where write head was at start of this iteration */
		wr_head = info->head;
		/* Read block from GC group. If read fails (bad block), skip it. */
		if (pb_read(cfg, meta, info->gc_head + i - 1) < 0) {
			continue;
		}

		/* Check if this is a valid metadata block */
		if (!nvb_meta_valid(info)) {
			continue;  /* Not a metadata block, skip */
		}

		/* Get the target address prefix this metadata block maps.
		 * We need to trace through the radix tree to find the current
		 * mapping, because the metadata in the GC group might be stale.
		 */
		l = meta_get_target(meta);
		meta_reset_target(meta);  /* Reset so trace starts from root */
		/* Trace through radix tree to find current mapping for this metadata.
		 * p_meta will contain the physical block address where this metadata
		 * block is currently stored (might be different from GC group if
		 * it was already moved).
		 */
		if (nvb_meta_trace(info, l, &p_meta) < 0) {
			continue;  /* Trace failed, skip this metadata block */
		}

		/* Iterate through all entries in the direct map array (loc[]).
		 * Each entry maps one virtual block to a physical block address.
		 */
		for (uint32_t k = dmcnt; k != 0U; k--) {
			/* Get physical block address for virtual block at position k-1 */
			uint32_t p = meta_get_loc(meta, k - 1);

			/* Skip if this virtual block is not mapped (deleted) */
			if (p == NVB_BLOCK_NONE) {
				continue;
			}

			/* Only move physical blocks that are within the GC group.
			* Blocks outside the GC group are already in their final location
			* and don't need to be moved.
			*/
			if ((p < info->gc_head) ||
			    (p >= (info->gc_head + cfg->bpg)))  {
				continue;  /* Block is outside GC group, skip */
			}

			/* Move the physical block from GC group to write head.
			 * This relocates valid data out of the GC group, making
			 * the GC group ready to be erased.
			 */
			rc = pb_move(info->cfg, p, info->head);
			if (rc != 0) {
				goto reset_meta;
			}

			/* Update metadata to point to new physical block location */
			meta_set_loc(meta, k - 1, info->head);
			/* Advance write head to next free block */
			nvb_head_advance(info);
		}

		/* Write updated metadata if:
		 * 1. We moved any data blocks (wr_head != info->head), OR
		 * 2. The metadata block itself is in the GC group (needs to be moved)
		 * This ensures metadata reflects the new physical block locations.
		 */
		if ((wr_head != info->head) ||
		    (p_meta == (info->gc_head + i - 1))) {
			/* Finalize metadata (set magic, version, epoch, CRC) */
			nvb_meta_close(info);
			/* Write updated metadata to write head */
			rc = pb_write(cfg, meta, info->head);
			if (rc != 0) {
				goto reset_meta;
			}

			/* Update root to point to new metadata block location */
			info->root = info->head;
			/* Advance write head past the metadata block */
			nvb_head_advance(info);
		}
	}

	/* GC group processed - advance GC head to next group */
	nvb_gchead_advance(info);
reset_meta:
	/* Clean up metadata buffer */
	meta_reset_target(meta);
end:
	return rc;
}

/* Perform garbage collection until sufficient space is available.
 *
 * This function runs garbage collection in a loop until:
 * - No more GC is needed (enough free space ahead)
 * - Write head would collide with GC head (out of space)
 * - Maximum retries exceeded (write protected)
 *
 * The algorithm:
 * 1. Skip bad blocks at write head
 * 2. Check if GC is needed (write head too close to GC head)
 * 3. Perform GC on one group
 * 4. Retry if needed, handling bad block errors gracefully
 *
 * @param info nvblock info structure
 * @param data pointer to data being written (NULL for delete)
 * @return 0 on success, negative error code on failure
 */
static int nvb_gc(struct nvb_info *info, uint8_t *data)
{
	const struct nvb_config *cfg = info->cfg;
	uint32_t retries = cfg->gcnt;
	int rc = 0;

	while (true) {
		if (retries == 0U) {
			info->status = NVB_STATUS_WR_PROTECT;
			rc = -NVB_ENOSPC;
			break;
		}

		/* If write head is about to reach end of erase group and we're
		 * writing data (not deleting), advance past the metadata block
		 * position at the end of the group. This reserves space for
		 * metadata that will be written later.
		 */
		if ((nvb_grp_rem(info, info->head + 1) == 0) &&
		    (data != NULL)) {
			nvb_head_advance(info);
		}

		/* Skip bad blocks at write head - they can't be used for writing */
		while (pb_is_bad(cfg, info->head)) {
			nvb_head_advance(info);
			/* If we've wrapped around to GC head, we're out of space */
			if (info->head == info->gc_head) {
				break;
			}
		}

		/* If write head has caught up to GC head, we're out of free space.
		 * This shouldn't happen if GC is working properly, but it's a
		 * safety check to prevent infinite loops.
		 */
		if (info->head == info->gc_head) {
			break;
		}

		/* Check if GC is needed. If not, we have enough free space ahead. */
		if (!nvb_need_gc(info)) {
			break;
		}

		rc = nvb_gc_grp(info);

		/* Only in the case that there is a error and it is not caused
		 * by a write to a bad erase block stop the loop. For other
		 * cases restart the loop (the loop will stop automatically if
		 * there is no more gc needed).
		 */
		if ((rc != 0) && (rc != -NVB_EFAULT)) {
			break;
		}

		retries--;
	}
	return rc;
}

/* Write data to a virtual block and update metadata mapping.
 *
 * This function handles the core write operation:
 * 1. Trace through radix tree to find/load the correct metadata block
 * 2. Check if data already exists and is identical (skip rewrite)
 * 3. Write data to physical block at write head (or mark as deleted)
 * 4. Update metadata's direct map array with new physical block location
 * 5. Persist metadata when:
 *    - End of erase group reached (metadata block position)
 *    - End of direct map array reached (all slots in metadata used)
 *    - Last block in write sequence
 *
 * The virtual block address 'l' is split into:
 * - t_ap: address prefix (upper bits) - used for radix tree navigation
 * - t_mp: map position (lower bits) - index into direct map array
 *
 * The direct map array (loc[]) stores physical block addresses for
 * virtual blocks that share the same address prefix. This allows
 * one metadata block to map multiple virtual blocks efficiently.
 *
 * @param info nvblock info structure
 * @param l virtual block address
 * @param b remaining block count in write operation
 * @param data pointer to data (NULL for delete operation)
 * @return 0 on success, negative error code on failure
 */
static int nvb_block_data_write(struct nvb_info *info, uint32_t l,
				uint32_t b, uint8_t *data)
{
	const struct nvb_config *cfg = info->cfg;
	const uint32_t dmmsk = info->meta_dmmsk;
	/* Split virtual block address 'l' into address prefix and map position.
	 * Example: if l = 0x1234 and dmmsk = 0x3F:
	 *   t_ap = 0x1234 & ~0x3F = 0x1200 (address prefix for radix tree)
	 *   t_mp = 0x1234 & 0x3F = 0x34 (index into loc[] array)
	 * All virtual blocks with the same t_ap share one metadata block.
	 * The t_mp selects which entry in that metadata block's loc[] array.
	 */
	const uint32_t t_ap = (l & ~dmmsk);  /* Address prefix: identifies metadata block */
	const uint32_t t_mp = (l & dmmsk);   /* Map position: index into loc[] array */
	uint8_t *meta = cfg->meta;
	uint32_t data_pb;
	int rc = 0;

	/* Trace through radix tree to find/load the metadata block that maps
	 * virtual blocks with address prefix t_ap. After this call, 'meta'
	 * contains the correct metadata block in memory, with all alternate
	 * pointers properly set up.
	 */
	rc = nvb_meta_trace(info, l, NULL);
	if (rc != 0) {
		goto end;
	}

	/* Get current physical block address from direct map array.
	 * The loc[] array is indexed by t_mp. For example, if t_mp = 0x34,
	 * we read loc[0x34] to get the physical block where virtual block
	 * 'l' is currently stored (or NVB_BLOCK_NONE if not mapped).
	 */
	data_pb = meta_get_loc(meta, t_mp);

	/* Avoid rewriting the same data - if data already exists and matches,
	 * skip the write to reduce wear and improve performance.
	 */
	if ((data_pb != NVB_BLOCK_NONE) && (data != NULL) &&
	    (cfg->comp != NULL)) {
		rc = pb_compare(cfg, data, data_pb);
		if (rc == 0) {
			goto end;  /* Data is identical, no write needed */
		}

	}

	/* Proceed with normal write */
	if (data != NULL) {
		/* Write data block to physical storage at write head */
		rc = pb_write(cfg, data, info->head);
		if (rc != 0) {
			goto end;
		}

		/* Update direct map array: store new physical block address.
		 * This is the key mapping update: virtual block 'l' (specifically
		 * the loc[] entry at index t_mp) now points to physical block
		 * at info->head. The address prefix t_ap identifies which
		 * metadata block contains this loc[] array.
		 */
		meta_set_loc(meta, t_mp, info->head);
		/* Advance write head to next free block */
		nvb_head_advance(info);
	} else {
		/* Delete operation: mark virtual block as unmapped */
		meta_set_loc(meta, t_mp, NVB_BLOCK_NONE);
	}

	/* Ensure metadata block has correct target address prefix.
	 * This should already be set by nvb_meta_trace, but we set it
	 * explicitly to be safe.
	 */
	meta_set_target(meta, t_ap);

	/* Persist metadata to storage when:
	 * 1. End of erase group reached (nvb_grp_rem == 0): metadata blocks
	 *    are typically stored at the end of each erase group
	 * 2. End of direct map array reached (t_mp == dmmsk): all loc[] entries
	 *    in this metadata block are now used, so we should save it
	 * 3. Last block in write sequence (b == 1): finalize the write operation
	 */
	if ((nvb_grp_rem(info, info->head + 1) == 0U) || (t_mp == dmmsk) ||
	    (b == 1U)) {
		/* Finalize metadata (set magic, version, epoch, calculate CRC) */
		nvb_meta_close(info);
		/* Write metadata block to storage at write head */
		rc = pb_write(cfg, meta, info->head);
		if (rc != 0) {
			goto end;
		}

		/* Update root pointer to new metadata block location.
		 * This becomes the new starting point for radix tree traversal.
		 */
		info->root = info->head;
		/* Advance write head past the metadata block */
		nvb_head_advance(info);
	}

end:
	return rc;
}

/* Write a single virtual block with garbage collection.
 *
 * This function ensures sufficient free space is available before
 * writing by performing garbage collection if needed. It retries
 * the write operation if it fails (e.g., due to bad blocks).
 *
 * @param info nvblock info structure
 * @param data pointer to data (NULL for delete)
 * @param l virtual block address
 * @param b remaining block count in write operation
 * @return 0 on success, negative error code on failure
 */
static int nvb_write_vblock(struct nvb_info *info, uint8_t *data, uint32_t l,
			    uint32_t b)
{
	int rc;

	while (true) {
		rc = nvb_gc(info, data);
		if (rc != 0) {
			goto end;
		}

		rc = nvb_block_data_write(info, l, b, data);
		if (rc == 0) {
			break;
		}
	}
end:
	return rc;
}

/* Initialize nvblock system by scanning storage and finding the most recent state.
 *
 * Initialization process:
 * 1. Calculate meta_dmmsk (direct map mask):
 *    - Determines how many virtual blocks can be mapped in one metadata block
 *    - Based on available space in metadata block after fixed fields
 *    - Larger mask = more blocks per metadata, fewer metadata blocks needed
 *
 * 2. Scan all groups from newest to oldest:
 *    - Read each block looking for valid metadata
 *    - Track the highest epoch (full cycle counter)
 *    - The metadata block with highest epoch is the root
 *    - Stop when finding valid metadata in a non-bad group
 *
 * 3. Initialize pointers:
 *    - root: most recent metadata block (starting point for radix tree)
 *    - head: next block to write (after root)
 *    - gc_head: garbage collection head (spgcnt+1 groups behind head)
 *
 * 4. Skip bad or non-free blocks at write head
 *
 * The epoch counter allows the system to handle wrap-around: when storage
 * cycles completely, the epoch increments, allowing newer metadata to be
 * distinguished from older metadata even after the block addresses wrap.
 *
 * @param info nvblock info structure (must have cfg set)
 * @return 0 on success, -NVB_EINVAL on invalid version or other error
 */
static int nvb_raw_init(struct nvb_info *info)
{
	const struct nvb_config *cfg = info->cfg;
	uint8_t *meta = cfg->meta;
	uint32_t rd;

	/* Calculate meta_dmmsk (direct map mask): determines how many virtual
	 * blocks can be mapped in one metadata block.
	 *
	 * The calculation:
	 * - Start with dmmsk = 1 (can map 2 blocks: positions 0 and 1)
	 * - Each iteration doubles the capacity: dmmsk = 0x3 (4 blocks),
	 *   then 0x7 (8 blocks), 0xF (16 blocks), etc.
	 * - Stop when we don't have enough space for twice the current capacity
	 *
	 * Space needed = 2 * (dmmsk + 1) * NVB_META_ADDRESS_SIZE
	 * This accounts for: target (2 bytes) + alt pointers (15 * 2 bytes) +
	 * direct map array (2 * (dmmsk + 1) * 2 bytes)
	 *
	 * Example: if bsize = 512 and DMP_START = 50:
	 * - Available space = 512 - 50 = 462 bytes
	 * - For dmmsk = 0x3F (64 blocks): need 2 * 64 * 2 = 256 bytes ✓
	 * - For dmmsk = 0x7F (128 blocks): need 2 * 128 * 2 = 512 bytes ✗
	 * - Result: dmmsk = 0x3F, can map 64 virtual blocks per metadata block
	 */
	info->meta_dmmsk = 1;
	while ((cfg->bsize - NVB_META_DMP_START) >=
	       (2 * (info->meta_dmmsk + 1U) * NVB_META_ADDRESS_SIZE)) {
		info->meta_dmmsk <<= 1U;      /* Double the mask (shift left) */
		info->meta_dmmsk += 1U;       /* Set new bit (e.g., 0x3 -> 0x7) */
	}

	/* Initialize root and epoch - will be updated during scanning */
	info->root = NVB_BLOCK_NONE;
	info->epoch = 0U;

	/* Scan all groups from newest to oldest (highest to lowest group number).
	 * We scan backwards because newer data is typically written after older data,
	 * so we're more likely to find the most recent metadata early.
	 */
	for (uint32_t i = cfg->gcnt; i != 0U; i--) {
		bool bad_grp = false;
		bool end_found = false;

		/* Check if this entire group is bad (first block is bad) */
		if (pb_is_bad(cfg, (i - 1) * cfg->bpg)) {
			bad_grp = true;
		}

		/* Scan all blocks in this group, from last to first.
		 * Metadata blocks are typically at the end of groups.
		 */
		for (uint32_t j = cfg->bpg; j != 0U; j--) {
			/* Calculate physical block address */
			rd = (i - 1) * cfg->bpg + j - 1;

			/* Skip blocks that can't be read (bad blocks) */
			if (pb_read(cfg, meta, rd) < 0) {
				continue;
			}

			/* Check if this is a valid metadata block (magic + CRC) */
			if (!nvb_meta_valid(info)) {
				continue;  /* Not a metadata block, skip */
			}

			/* Reject metadata with newer version than we support */
			if (meta_get_version(meta) > NVB_VERSION) {
				goto end;
			}

			/* Get epoch counter from this metadata block.
			 * The epoch increments each time storage wraps around,
			 * allowing us to distinguish newer metadata from older
			 * metadata even after block addresses wrap.
			 */
			uint32_t epoch = meta_get_epoch(meta);
			/* First valid metadata block found - use it as initial root */
			if (info->root == NVB_BLOCK_NONE) {
				info->epoch = epoch;
				info->root = rd;
			}

			/* If this metadata block has a higher epoch, it's newer.
			 * Update root to point to the newest metadata block.
			 */
			if (info->epoch < epoch) {
				info->epoch = epoch;
				info->root = rd;
				/* Only mark as "end found" if group is not bad.
				 * This allows us to stop scanning early when we
				 * find recent metadata in a good group.
				 */
				if (!bad_grp) {
					end_found = true;
				}
			}

		}

		/* If we found recent metadata in a good group, stop scanning.
		 * We've found the most recent state and don't need to continue.
		 */
		if (end_found) {
			break;
		}
	}

	/* Set write head position */
	if (info->root == NVB_BLOCK_NONE) {
		/* No valid metadata found - start from beginning (fresh storage) */
		info->head = 0U;
	} else {
		/* Start writing after the root metadata block */
		info->head = info->root;
		nvb_head_advance(info);
	}

	/* Initialize garbage collection head.
	 * GC head starts at the beginning of the group containing the write head,
	 * then we back it up by (spgcnt + 1) groups to ensure sufficient spacing.
	 * This ensures GC head is always well behind write head.
	 */
	info->gc_head = info->head - nvb_grp_rem(info, info->head);  /* Align to group start */
	for (uint32_t i = cfg->spgcnt + 1; i != 0U; i--) {
		nvb_gchead_advance(info);  /* Back up by one group */
	}

	/* Skip bad or non-free blocks at write head.
	 * We need to start writing at a block that's both good and free.
	 */
	while (pb_is_bad(cfg, info->head) || (!pb_is_free(cfg, info->head))) {
		nvb_head_advance(info);
	}

	return 0;
end:
	return -NVB_EINVAL;
}

/* Read data from virtual blocks.
 *
 * For each virtual block:
 * 1. Trace through radix tree to find metadata block
 * 2. Extract physical block address from direct map array
 * 3. Read data from physical block
 *
 * The tracing process navigates the radix tree using the upper bits
 * of the virtual block address, then uses the lower bits as an index
 * into the direct map array to get the physical block location.
 *
 * @param info nvblock info structure
 * @param data buffer to store read data
 * @param sblock starting virtual block address
 * @param bcnt number of blocks to read
 * @return 0 on success, negative error code on failure
 */
int nvb_read(struct nvb_info *info, void *data, uint32_t sblock, uint32_t bcnt)
{
	if ((info == NULL) || (info->cfg == NULL) || (data == NULL)) {
		return -NVB_EINVAL;
	}

	const struct nvb_config *cfg = info->cfg;
	const uint32_t gav = cfg->gcnt - cfg->spgcnt;
	const uint32_t end = gav * ((cfg->bpg >> 1U) - 1U);

	if (((sblock + bcnt) < sblock) || ((sblock + bcnt) > end)) {
		return -NVB_EINVAL;
	}

	uint8_t *data8 = (uint8_t *)data;
	int rc = 0;

	rc = lock(cfg);
	if (rc != 0) {
		return rc;
	}

	nvb_meta_reset(info);
	while (bcnt != 0U) {
		uint32_t p;

		rc = nvb_meta_trace(info, sblock, &p);
		if (rc != 0) {
			goto end;
		}

		rc = pb_read(cfg, data8, p);
		if (rc != 0) {
			goto end;
		}

		sblock++;
		data8 += cfg->bsize;
		bcnt--;
	}

end:
	(void)unlock(cfg);
	return rc;
}

/* Write data to (multiple) virtual blocks.
 *
 * For each virtual block:
 * 1. Perform garbage collection if needed to ensure free space
 * 2. Write data block to physical storage
 * 3. Update metadata mapping (virtual -> physical)
 * 4. Persist metadata when appropriate
 *
 * Can also be used to delete blocks by passing data = NULL.
 * The metadata is updated to mark the virtual block as unmapped
 * (physical address set to NVB_BLOCK_NONE).
 *
 * @param info nvblock info structure
 * @param data pointer to data (NULL for delete operation)
 * @param sblock starting virtual block address
 * @param bcnt number of blocks to write
 * @return 0 on success, negative error code on failure
 */
int nvb_write(struct nvb_info *info, const void *data, uint32_t sblock,
	      uint32_t bcnt)
{
	if ((info == NULL) || (info->cfg == NULL)) {
		return -NVB_EINVAL;
	}

	if (info->status == NVB_STATUS_WR_PROTECT) {
		return -NVB_EROFS;
	}

	const struct nvb_config *cfg = info->cfg;
	const uint32_t gav = cfg->gcnt - cfg->spgcnt;
	const uint32_t end = gav * ((cfg->bpg >> 1U) - 1U);

	if (((sblock + bcnt) < sblock) || ((sblock + bcnt) > end)) {
		return -NVB_EINVAL;
	}

	uint8_t *data8 = (uint8_t *)data;
	int rc = 0;

	rc = lock(cfg);
	if (rc != 0) {
		return rc;
	}

	nvb_meta_reset(info);
	while (bcnt != 0U) {
		rc = nvb_write_vblock(info, data8, sblock, bcnt);
		if (rc != 0) {
			goto end;
		}

		sblock++;
		if (data != NULL) {
			data8 += cfg->bsize;
		}
		bcnt--;
	}

	if (cfg->sync != NULL) {
		rc = cfg->sync(cfg);
	}

end:
	(void)unlock(cfg);
	return rc;
}

int nvb_init(struct nvb_info *info, const struct nvb_config *cfg)
{
	if ((info == NULL) || (cfg == NULL)) {
		return -NVB_EINVAL;
	}

	if (info->cfg != NULL) {
		return -NVB_EAGAIN;
	}

	info->status = NVB_STATUS_UNINIT;

	if ((cfg->read == NULL) || (cfg->prog == NULL) || (cfg->move == NULL) ||
	    (cfg->is_free == NULL) || (cfg->meta == NULL)) {
		return -NVB_EINVAL;
	}

	if ((cfg->bsize < NVB_MIN_BLOCK_SIZE) || (cfg->bpg < 3U) ||
	    (cfg->gcnt < 2U) || (cfg->spgcnt == 0U)) {
		return -NVB_EINVAL;
	}

	/* Is virtual block size a power of 2 */
	if ((cfg->bsize & (cfg->bsize - 1)) != 0U) {
		return -NVB_EINVAL;
	}

	/* Is block per group a power of 2 */
	if ((cfg->bpg & (cfg->bpg - 1)) != 0U) {
		return -NVB_EINVAL;
	}

	int rc;

	if (cfg->init != NULL) {
		rc = cfg->init(cfg);
		if (rc != 0) {
			return rc;
		}
	}

	rc = lock(cfg);
	if (rc != 0) {
		return rc;
	}

	info->cfg = cfg;
	rc = nvb_raw_init(info);
	if (rc != 0) {
		info->cfg = NULL;
		goto end;
	}

	info->status = NVB_STATUS_OK;
end:
	(void)unlock(cfg);
	return rc;
}

int nvb_status(struct nvb_info *info)
{
	if (info == NULL) {
		return -NVB_EINVAL;
	}

	if (info->cfg == NULL) {
		info->status = NVB_STATUS_UNINIT;
	}

	return (int)info->status;
}

int nvb_ioctl(struct nvb_info *info, uint8_t cmd, void *buffer)
{
	if ((info == NULL) || (info->cfg == NULL)) {
		return -NVB_EINVAL;
	}

	const struct nvb_config *cfg = info->cfg;
	const uint32_t gav = cfg->gcnt - cfg->spgcnt;
	const uint32_t cnt = gav * ((cfg->bpg >> 1U) - 1U);

	switch(cmd) {
	case NVB_CMD_GET_BLK_COUNT:
	 	*(uint32_t *)buffer = cnt;
		break;
	case NVB_CMD_GET_BLK_SIZE:
		*(uint32_t *)buffer = cfg->bsize;
		break;
	case NVB_CMD_CTRL_SYNC:
		/* All is synced already */
		return 0;
	default:
		return -NVB_EINVAL;
	}

	return 0;
}

/* Software CRC implementation with small lookup table */
static uint32_t crc32(uint32_t crc, const void *buffer, size_t size) {
	const uint8_t *data = buffer;
	static const uint32_t rtable[16] = {
		0x00000000, 0x1db71064, 0x3b6e20c8, 0x26d930ac,
		0x76dc4190, 0x6b6b51f4, 0x4db26158, 0x5005713c,
		0xedb88320, 0xf00f9344, 0xd6d6a3e8, 0xcb61b38c,
		0x9b64c2b0, 0x86d3d2d4, 0xa00ae278, 0xbdbdf21c,
	};

	for (size_t i = 0; i < size; i++) {
		crc = (crc >> 4) ^ rtable[(crc ^ (data[i] >> 0)) & 0xf];
		crc = (crc >> 4) ^ rtable[(crc ^ (data[i] >> 4)) & 0xf];
	}

	return crc;
}