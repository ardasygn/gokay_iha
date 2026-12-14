#ifndef GOKAY_SHM_ATOMIC_OPS_H
#define GOKAY_SHM_ATOMIC_OPS_H

/*
 * GOKAY UAV - C11 / C++20 Atomic Operations & Lock-Free/Wait-Free SHM Bridge
 * Implemented strictly in C11 (<stdatomic.h>) inside c/src/shm_atomic_ops.c
 * so both pure C11 gokay_safetyd and C++20 modules share identical semantics.
 */

#include "gokay/shm_abi.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. Atomic Primitives Over Plain uint32_t / uint64_t SHM Fields
 * ============================================================================ */

uint32_t gokay_atomic_load_u32_acquire(const uint32_t* addr);
void gokay_atomic_store_u32_release(uint32_t* addr, uint32_t val);
uint32_t gokay_atomic_exchange_u32_acq_rel(uint32_t* addr, uint32_t val);

uint64_t gokay_atomic_load_u64_acquire(const uint64_t* addr);
void gokay_atomic_store_u64_release(uint64_t* addr, uint64_t val);
uint64_t gokay_atomic_fetch_add_u64_relaxed(uint64_t* addr, uint64_t delta);

/* ============================================================================
 * 2. Wait-Free Triple Buffer Helpers (docs/IPC_CONTRACT.md §2.2)
 *    Writer starts with writer_idx = 1U; Reader starts with reader_idx = 2U.
 * ============================================================================ */

void gokay_triple_hdr_init(gokay_shm_triple_hdr_t* hdr,
                           uint32_t channel_id,
                           uint32_t slot_size,
                           uint32_t writer_pid,
                           uint64_t init_ts_ns);

/**
 * Publish the slot currently owned by `*writer_idx` and rotate `*writer_idx`
 * to the previously unpublished latest slot.
 * Returns the new private writer slot index (0..2).
 */
uint32_t gokay_triple_writer_publish(gokay_shm_triple_hdr_t* hdr, uint32_t* writer_idx);

/**
 * Attempt to acquire a freshly published slot into `*reader_idx`.
 * Returns 1 if a fresh slot was acquired (updating `*reader_idx`), 0 otherwise.
 */
int gokay_triple_reader_acquire(gokay_shm_triple_hdr_t* hdr, uint32_t* reader_idx);

/* ============================================================================
 * 3. Lock-Free SPSC Ring Buffer Helpers (docs/IPC_CONTRACT.md §2.3)
 * ============================================================================ */

void gokay_ring_hdr_init(gokay_shm_ring_hdr_t* hdr,
                         uint32_t channel_id,
                         uint32_t slot_size,
                         uint32_t capacity,
                         uint32_t writer_pid,
                         uint32_t overflow_policy,
                         uint64_t init_ts_ns);

uint32_t gokay_ring_available_read(const gokay_shm_ring_hdr_t* hdr);
uint32_t gokay_ring_available_write(const gokay_shm_ring_hdr_t* hdr);

/**
 * Reserve the next slot for writing.
 * Returns 1 if space is available (setting `*out_slot_idx` and `*out_next_write_idx`),
 * or 0 if the ring is full.
 */
int gokay_ring_writer_reserve(const gokay_shm_ring_hdr_t* hdr,
                              uint32_t* out_slot_idx,
                              uint32_t* out_next_write_idx);

void gokay_ring_writer_commit(gokay_shm_ring_hdr_t* hdr, uint32_t next_write_idx);
void gokay_ring_writer_record_drop(gokay_shm_ring_hdr_t* hdr);

/**
 * Peek the oldest unread slot without advancing `read_idx`.
 * Returns 1 if an item is available (setting `*out_slot_idx` and `*out_next_read_idx`),
 * or 0 if the ring is empty.
 */
int gokay_ring_reader_peek(const gokay_shm_ring_hdr_t* hdr,
                           uint32_t* out_slot_idx,
                           uint32_t* out_next_read_idx);

void gokay_ring_reader_commit(gokay_shm_ring_hdr_t* hdr, uint32_t next_read_idx);

#ifdef __cplusplus
}
#endif

#endif /* GOKAY_SHM_ATOMIC_OPS_H */
