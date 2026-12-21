#include "gokay/shm_abi.h"
#include "gokay/shm_atomic_ops.h"

#include <stdio.h>
#include <string.h>

#define GOKAY_TEST_ASSERT(cond)                                                 \
    do {                                                                        \
        if (!(cond)) {                                                          \
            fprintf(stderr, "C11 test assertion failed at %s:%d: %s\n",         \
                    __FILE__, __LINE__, #cond);                                 \
            return 1;                                                           \
        }                                                                       \
    } while (0)

typedef struct {
    gokay_shm_triple_hdr_t hdr;
    gokay_safety_state_t slots[GOKAY_TRIPLE_SLOT_COUNT];
} test_triple_region_t;

typedef struct {
    gokay_shm_ring_hdr_t hdr;
    gokay_flight_cmd_t slots[8];
} test_ring_region_t;

int main(void) {
    /* 1. Verify ABI constants */
    GOKAY_TEST_ASSERT(GOKAY_SHM_MAGIC == 0x474B5931U);
    GOKAY_TEST_ASSERT(GOKAY_SHM_SCHEMA_VERSION == 1U);
    GOKAY_TEST_ASSERT(GOKAY_MAX_ESC_CHANNELS == 8U);
    GOKAY_TEST_ASSERT(GOKAY_CH_SAFETY_STATE == 0x01U);
    GOKAY_TEST_ASSERT(GOKAY_CH_MAVLINK_HEARTBEAT == 0x0CU);
    GOKAY_TEST_ASSERT(GOKAY_CH_BATTERY_STATUS == 0x0DU);
    GOKAY_TEST_ASSERT(GOKAY_SHM_BATTERY_STATUS == 0x0DU);
    GOKAY_TEST_ASSERT(GOKAY_PAYLOAD_SAFETY_BIT_SENSOR_HEALTH == (1U << 0U));
    GOKAY_TEST_ASSERT(GOKAY_PAYLOAD_SAFETY_BIT_ACTIVE_MODULE == (1U << 1U));
    GOKAY_TEST_ASSERT(GOKAY_PAYLOAD_SAFETY_BIT_GEOFENCE_OK == (1U << 2U));
    GOKAY_TEST_ASSERT(GOKAY_PAYLOAD_SAFETY_BIT_BATTERY_OK == (1U << 3U));
    GOKAY_TEST_ASSERT(GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK == 0x0FU);
    GOKAY_TEST_ASSERT(GOKAY_PAYLOAD_SAFETY_VALID_MASK == 0x0FU);
    GOKAY_TEST_ASSERT(sizeof(gokay_battery_status_t) == 64U);
    GOKAY_TEST_ASSERT(_Alignof(gokay_battery_status_t) == 64U);
    GOKAY_TEST_ASSERT(offsetof(gokay_battery_status_t, crc32) == 60U);
    GOKAY_TEST_ASSERT(GOKAY_MODULE_NONE == 0U);
    GOKAY_TEST_ASSERT(GOKAY_MODULE_MODE1 == 1U);
    GOKAY_TEST_ASSERT(GOKAY_MODULE_MODE2 == 2U);
    GOKAY_TEST_ASSERT(GOKAY_MODULE_MODE3 == 3U);

    /* 2. Verify IEEE CRC32 standard test vector */
    const char* vec = "123456789";
    const uint32_t crc = gokay_crc32_ieee(vec, 9U);
    GOKAY_TEST_ASSERT(crc == 0xCBF43926U);
    GOKAY_TEST_ASSERT(gokay_crc32_ieee(NULL, 0U) == 0U);

    /* 3. Verify atomic ops over plain uint32_t / uint64_t */
    uint32_t u32_word = 10U;
    GOKAY_TEST_ASSERT(gokay_atomic_load_u32_acquire(&u32_word) == 10U);
    gokay_atomic_store_u32_release(&u32_word, 42U);
    GOKAY_TEST_ASSERT(gokay_atomic_load_u32_acquire(&u32_word) == 42U);
    GOKAY_TEST_ASSERT(gokay_atomic_exchange_u32_acq_rel(&u32_word, 99U) == 42U);
    GOKAY_TEST_ASSERT(gokay_atomic_load_u32_acquire(&u32_word) == 99U);

    uint64_t u64_word = 5ULL;
    GOKAY_TEST_ASSERT(gokay_atomic_fetch_add_u64_relaxed(&u64_word, 7ULL) == 5ULL);
    GOKAY_TEST_ASSERT(gokay_atomic_load_u64_acquire(&u64_word) == 12ULL);

    /* 4. Verify Wait-Free Triple Buffer single-thread rotation */
    test_triple_region_t triple;
    memset(&triple, 0, sizeof(triple));
    gokay_triple_hdr_init(&triple.hdr, GOKAY_CH_SAFETY_STATE,
                          sizeof(gokay_safety_state_t), 1234U, 100000ULL);
    GOKAY_TEST_ASSERT(triple.hdr.magic == GOKAY_SHM_MAGIC);

    uint32_t writer_idx = 1U;
    uint32_t reader_idx = 2U;

    /* Initially no fresh data */
    GOKAY_TEST_ASSERT(gokay_triple_reader_acquire(&triple.hdr, &reader_idx) == 0);
    GOKAY_TEST_ASSERT(reader_idx == 2U);

    /* Publish frame 1 into writer_idx (1) */
    triple.slots[writer_idx].seq = 1ULL;
    triple.slots[writer_idx].timestamp_ns = 111111ULL;
    triple.slots[writer_idx].active_module_mode = GOKAY_MODULE_MODE2;
    triple.slots[writer_idx].crc32 = gokay_crc32_ieee(
        &triple.slots[writer_idx], offsetof(gokay_safety_state_t, crc32));
    const uint32_t next_w = gokay_triple_writer_publish(&triple.hdr, &writer_idx);
    GOKAY_TEST_ASSERT(next_w == 0U);
    GOKAY_TEST_ASSERT(writer_idx == 0U);

    /* Reader acquires published frame */
    GOKAY_TEST_ASSERT(gokay_triple_reader_acquire(&triple.hdr, &reader_idx) == 1);
    GOKAY_TEST_ASSERT(reader_idx == 1U);
    GOKAY_TEST_ASSERT(triple.slots[reader_idx].seq == 1ULL);
    GOKAY_TEST_ASSERT(triple.slots[reader_idx].active_module_mode == GOKAY_MODULE_MODE2);
    const uint32_t expected_crc = gokay_crc32_ieee(
        &triple.slots[reader_idx], offsetof(gokay_safety_state_t, crc32));
    GOKAY_TEST_ASSERT(triple.slots[reader_idx].crc32 == expected_crc);

    /* No duplicate acquire when nothing new published */
    GOKAY_TEST_ASSERT(gokay_triple_reader_acquire(&triple.hdr, &reader_idx) == 0);

    /* 5. Verify Lock-Free SPSC Ring Buffer operations */
    test_ring_region_t ring;
    memset(&ring, 0, sizeof(ring));
    gokay_ring_hdr_init(&ring.hdr, GOKAY_CH_FINAL_FLIGHT_CMD,
                        sizeof(gokay_flight_cmd_t), 8U, 1234U, 0U, 200000ULL);
    GOKAY_TEST_ASSERT(gokay_ring_available_read(&ring.hdr) == 0U);
    GOKAY_TEST_ASSERT(gokay_ring_available_write(&ring.hdr) == 8U);

    for (uint32_t i = 0U; i < 8U; ++i) {
        uint32_t slot_idx = 0U;
        uint32_t next_w_idx = 0U;
        GOKAY_TEST_ASSERT(gokay_ring_writer_reserve(&ring.hdr, &slot_idx, &next_w_idx) == 1);
        ring.slots[slot_idx].seq = (uint64_t)(i + 1U);
        ring.slots[slot_idx].vx_mps = (float)i * 0.5f;
        ring.slots[slot_idx].crc32 = gokay_crc32_ieee(
            &ring.slots[slot_idx], offsetof(gokay_flight_cmd_t, crc32));
        gokay_ring_writer_commit(&ring.hdr, next_w_idx);
    }

    /* Ring is now full */
    uint32_t dummy_slot = 0U;
    uint32_t dummy_next = 0U;
    GOKAY_TEST_ASSERT(gokay_ring_writer_reserve(&ring.hdr, &dummy_slot, &dummy_next) == 0);
    gokay_ring_writer_record_drop(&ring.hdr);
    GOKAY_TEST_ASSERT(ring.hdr.dropped_count == 1ULL);

    /* Drain ring in FIFO order */
    for (uint32_t i = 0U; i < 8U; ++i) {
        uint32_t slot_idx = 0U;
        uint32_t next_r_idx = 0U;
        GOKAY_TEST_ASSERT(gokay_ring_reader_peek(&ring.hdr, &slot_idx, &next_r_idx) == 1);
        GOKAY_TEST_ASSERT(ring.slots[slot_idx].seq == (uint64_t)(i + 1U));
        gokay_ring_reader_commit(&ring.hdr, next_r_idx);
    }
    GOKAY_TEST_ASSERT(gokay_ring_available_read(&ring.hdr) == 0U);

    /* 6. Verify 0x0D gokay_battery_status_t CRC32 round-trip */
    gokay_battery_status_t bat;
    memset(&bat, 0, sizeof(bat));
    bat.seq = 7ULL;
    bat.timestamp_ns = 555555ULL;
    bat.hw_timestamp_ns = 555000ULL;
    bat.voltage_mv = 48200U;
    bat.current_ma = 42500;
    bat.pdb_temp_cdeg = 3650;
    bat.remaining_pct = 82U;
    bat.cells_count = 12U;
    bat.valid = 1U;
    bat.source_is_simulated = 0U;
    bat.crc32 = gokay_crc32_ieee(&bat, offsetof(gokay_battery_status_t, crc32));
    GOKAY_TEST_ASSERT(bat.crc32 == gokay_crc32_ieee(&bat, offsetof(gokay_battery_status_t, crc32)));

    return 0;
}
