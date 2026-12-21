#pragma once

#include "gokay/clock.hpp"
#include "gokay/shm_abi.h"
#include "gokay/shm_atomic_ops.h"
#include "gokay/types.hpp"

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <type_traits>

namespace gokay {

enum class ShmReadStatus : uint8_t {
    Ok = 0,
    NoNewData = 1,
    InvalidMagic = 2,
    InvalidSchemaVersion = 3,
    InvalidSlotSize = 4,
    CrcMismatch = 5,
    StaleData = 6,
    WriterDead = 7,
    NotOpen = 8,
};

struct MemoryLockResult {
    bool mlock_succeeded = false;
    int mlock_errno = 0;
    bool stack_prefaulted = false;
};

/**
 * Lock process memory (mlockall(MCL_CURRENT | MCL_FUTURE)) and pre-fault
 * `stack_bytes` of stack memory. In unprivileged containers where RLIMIT_MEMLOCK
 * causes ENOMEM/EPERM, returns non-fatal mlock_succeeded=false with mlock_errno.
 */
MemoryLockResult lock_memory_and_prefault(std::size_t stack_bytes = 65536U) noexcept;

/** Returns the normative POSIX SHM name from docs/IPC_CONTRACT.md §4.1 (optionally prefixed). */
std::string make_shm_name(ChannelId channel, std::string_view prefix = "");

/** Removes a POSIX SHM object by name. Returns true if unlinked or already absent. */
bool unlink_shm_object(std::string_view shm_name) noexcept;

/** Checks whether a writer PID is dead (ESRCH) via kill(pid, 0). */
bool is_process_dead(uint32_t pid) noexcept;

/** RAII wrapper over POSIX shm_open + ftruncate + mmap (0660 permissions). */
class ShmMapping {
public:
    ShmMapping() noexcept = default;
    ~ShmMapping();

    ShmMapping(const ShmMapping&) = delete;
    ShmMapping& operator=(const ShmMapping&) = delete;
    ShmMapping(ShmMapping&& other) noexcept;
    ShmMapping& operator=(ShmMapping&& other) noexcept;

    bool open_create_rw(std::string_view shm_name,
                        std::size_t byte_size,
                        bool zero_and_prefault = true,
                        bool exclusive_writer = true);
    bool open_existing_rw(std::string_view shm_name, std::size_t min_byte_size);
    void close(bool unlink_on_close = false) noexcept;

    [[nodiscard]] bool is_open() const noexcept { return ptr_ != nullptr; }
    [[nodiscard]] bool holds_writer_lock() const noexcept { return owns_writer_lock_; }
    [[nodiscard]] void* data() noexcept { return ptr_; }
    [[nodiscard]] const void* data() const noexcept { return ptr_; }
    [[nodiscard]] std::size_t size() const noexcept { return size_; }
    [[nodiscard]] const std::string& name() const noexcept { return name_; }
    [[nodiscard]] int last_errno() const noexcept { return last_errno_; }

private:
    void* ptr_ = nullptr;
    std::size_t size_ = 0U;
    int fd_ = -1;
    int last_errno_ = 0;
    bool owns_writer_lock_ = false;
    std::string writer_lock_key_;
    std::string name_;
};

/* ============================================================================
 * Wait-Free Triple Buffer Writer / Reader (Channels 0x01, 0x02, 0x05..0x0A, 0x0C)
 * ============================================================================ */

template <typename SlotT>
inline uint64_t slot_timestamp_ns(const SlotT& slot) noexcept {
    if constexpr (requires { slot.timestamp_ns; }) {
        return slot.timestamp_ns;
    } else if constexpr (requires { slot.publish_ts_ns; }) {
        return slot.publish_ts_ns;
    } else {
        return 0ULL;
    }
}

template <typename SlotT>
struct ShmTripleRegion {
    static_assert(validate_shm_slot_abi<SlotT>());
    ShmTripleHeader hdr;
    SlotT slots[GOKAY_TRIPLE_SLOT_COUNT];
};

template <typename SlotT>
class ShmTripleWriter {
public:
    static_assert(validate_shm_slot_abi<SlotT>());
    using Region = ShmTripleRegion<SlotT>;

    bool open(std::string_view shm_name, ChannelId channel, uint32_t writer_pid = 0U) {
        close(false);
        if (!mapping_.open_create_rw(shm_name, sizeof(Region), true, true)) {
            return false;
        }
        channel_ = channel;
        writer_idx_ = 1U;
        const uint32_t pid = writer_pid != 0U ? writer_pid : current_pid();
        gokay_triple_hdr_init(&region()->hdr,
                              static_cast<uint32_t>(channel),
                              sizeof(SlotT),
                              pid,
                              monotonic_now_ns());
        return true;
    }

    void close(bool unlink_shm = false) noexcept {
        mapping_.close(unlink_shm);
        writer_idx_ = 1U;
    }

    bool publish(const SlotT& slot) noexcept {
        if (!mapping_.is_open()) {
            return false;
        }
        SlotT copy = slot;
        stamp_slot_crc32(copy);
        return publish_raw(copy);
    }

    /** Publishes `slot` without recomputing `slot.crc32` (for fault-injection tests). */
    bool publish_raw(const SlotT& slot) noexcept {
        if (!mapping_.is_open()) {
            return false;
        }
        region()->slots[writer_idx_] = slot;
        (void)gokay_triple_writer_publish(&region()->hdr, &writer_idx_);
        return true;
    }

    [[nodiscard]] bool is_open() const noexcept { return mapping_.is_open(); }
    [[nodiscard]] int last_errno() const noexcept { return mapping_.last_errno(); }
    [[nodiscard]] ShmTripleHeader* mutable_header() noexcept {
        return mapping_.is_open() ? &region()->hdr : nullptr;
    }
    [[nodiscard]] const std::string& shm_name() const noexcept { return mapping_.name(); }

private:
    static uint32_t current_pid() noexcept;

    Region* region() noexcept { return static_cast<Region*>(mapping_.data()); }

    ShmMapping mapping_;
    ChannelId channel_ = ChannelId::SafetyState;
    uint32_t writer_idx_ = 1U;
};

template <typename SlotT>
class ShmTripleReader {
public:
    static_assert(validate_shm_slot_abi<SlotT>());
    using Region = ShmTripleRegion<SlotT>;

    bool open(std::string_view shm_name, ChannelId expected_channel) {
        close();
        expected_channel_ = expected_channel;
        shm_name_ = std::string(shm_name);
        reader_idx_ = 2U;
        return mapping_.open_existing_rw(shm_name_, sizeof(Region));
    }

    bool reopen() {
        if (shm_name_.empty()) {
            return false;
        }
        mapping_.close(false);
        reader_idx_ = 2U;
        return mapping_.open_existing_rw(shm_name_, sizeof(Region));
    }

    void close() noexcept {
        mapping_.close(false);
        reader_idx_ = 2U;
    }

    ShmReadStatus read(SlotT& out_slot,
                       uint64_t max_age_ns,
                       uint64_t now_ns = 0ULL,
                       bool check_writer_pid = true) noexcept {
        if (!mapping_.is_open()) {
            return ShmReadStatus::NotOpen;
        }
        Region* reg = region();
        const ShmReadStatus hdr_status = validate_header(reg->hdr, check_writer_pid);
        if (hdr_status != ShmReadStatus::Ok) {
            return hdr_status;
        }

        if (gokay_triple_reader_acquire(&reg->hdr, &reader_idx_) == 0) {
            return ShmReadStatus::NoNewData;
        }

        const SlotT candidate = reg->slots[reader_idx_];
        if (!verify_slot_crc32(candidate)) {
            return ShmReadStatus::CrcMismatch;
        }

        if (max_age_ns > 0ULL) {
            const uint64_t ref_now = (now_ns != 0ULL) ? now_ns : monotonic_now_ns();
            const uint64_t slot_ts = slot_timestamp_ns(candidate);
            if (ref_now > slot_ts && (ref_now - slot_ts) > max_age_ns) {
                return ShmReadStatus::StaleData;
            }
        }

        out_slot = candidate;
        return ShmReadStatus::Ok;
    }

    [[nodiscard]] bool is_open() const noexcept { return mapping_.is_open(); }
    [[nodiscard]] const ShmTripleHeader* header() const noexcept {
        return mapping_.is_open() ? &region()->hdr : nullptr;
    }

private:
    ShmReadStatus validate_header(const ShmTripleHeader& hdr, bool check_writer_pid) const noexcept {
        if (hdr.magic != GOKAY_SHM_MAGIC) {
            return ShmReadStatus::InvalidMagic;
        }
        if (hdr.schema_version != GOKAY_SHM_SCHEMA_VERSION) {
            return ShmReadStatus::InvalidSchemaVersion;
        }
        if (hdr.slot_size != sizeof(SlotT) ||
            hdr.channel_id != static_cast<uint32_t>(expected_channel_)) {
            return ShmReadStatus::InvalidSlotSize;
        }
        if (check_writer_pid && hdr.writer_pid != 0U && is_process_dead(hdr.writer_pid)) {
            return ShmReadStatus::WriterDead;
        }
        return ShmReadStatus::Ok;
    }

    Region* region() noexcept { return static_cast<Region*>(mapping_.data()); }
    const Region* region() const noexcept { return static_cast<const Region*>(mapping_.data()); }

    ShmMapping mapping_;
    std::string shm_name_;
    ChannelId expected_channel_ = ChannelId::SafetyState;
    uint32_t reader_idx_ = 2U;
};

/* ============================================================================
 * Lock-Free SPSC Ring Buffer Writer / Reader (Channels 0x03, 0x04)
 * ============================================================================ */

template <typename SlotT>
class ShmRingWriter {
public:
    static_assert(validate_shm_slot_abi<SlotT>());

    bool open(std::string_view shm_name,
              ChannelId channel,
              uint32_t capacity = 16U,
              uint32_t overflow_policy = 0U,
              uint32_t writer_pid = 0U) {
        close(false);
        if (capacity == 0U || (capacity & (capacity - 1U)) != 0U) {
            return false;
        }
        const std::size_t total_bytes =
            sizeof(ShmRingHeader) + static_cast<std::size_t>(capacity) * sizeof(SlotT);
        if (!mapping_.open_create_rw(shm_name, total_bytes, true, true)) {
            return false;
        }
        capacity_ = capacity;
        const uint32_t pid = writer_pid != 0U ? writer_pid : current_pid();
        gokay_ring_hdr_init(header(),
                            static_cast<uint32_t>(channel),
                            sizeof(SlotT),
                            capacity,
                            pid,
                            overflow_policy,
                            monotonic_now_ns());
        return true;
    }

    void close(bool unlink_shm = false) noexcept {
        mapping_.close(unlink_shm);
        capacity_ = 0U;
    }

    bool push(const SlotT& slot) noexcept {
        SlotT copy = slot;
        stamp_slot_crc32(copy);
        return push_raw(copy);
    }

    bool push_raw(const SlotT& slot) noexcept {
        if (!mapping_.is_open()) {
            return false;
        }
        uint32_t slot_idx = 0U;
        uint32_t next_write_idx = 0U;
        if (gokay_ring_writer_reserve(header(), &slot_idx, &next_write_idx) == 0) {
            gokay_ring_writer_record_drop(header());
            return false;
        }
        slots()[slot_idx] = slot;
        gokay_ring_writer_commit(header(), next_write_idx);
        return true;
    }

    [[nodiscard]] bool is_open() const noexcept { return mapping_.is_open(); }
    [[nodiscard]] int last_errno() const noexcept { return mapping_.last_errno(); }
    [[nodiscard]] uint64_t dropped_count() const noexcept {
        return mapping_.is_open() ? header()->dropped_count : 0ULL;
    }
    [[nodiscard]] ShmRingHeader* mutable_header() noexcept {
        return mapping_.is_open() ? header() : nullptr;
    }

private:
    static uint32_t current_pid() noexcept;

    ShmRingHeader* header() noexcept { return static_cast<ShmRingHeader*>(mapping_.data()); }
    const ShmRingHeader* header() const noexcept {
        return static_cast<const ShmRingHeader*>(mapping_.data());
    }
    SlotT* slots() noexcept {
        auto* base = static_cast<uint8_t*>(mapping_.data());
        return reinterpret_cast<SlotT*>(base + sizeof(ShmRingHeader));
    }

    ShmMapping mapping_;
    uint32_t capacity_ = 0U;
};

template <typename SlotT>
class ShmRingReader {
public:
    static_assert(validate_shm_slot_abi<SlotT>());

    bool open(std::string_view shm_name, ChannelId expected_channel, uint32_t expected_capacity = 16U) {
        close();
        expected_channel_ = expected_channel;
        expected_capacity_ = expected_capacity;
        shm_name_ = std::string(shm_name);
        const std::size_t min_bytes =
            sizeof(ShmRingHeader) + static_cast<std::size_t>(expected_capacity) * sizeof(SlotT);
        return mapping_.open_existing_rw(shm_name_, min_bytes);
    }

    bool reopen() {
        if (shm_name_.empty()) {
            return false;
        }
        mapping_.close(false);
        const std::size_t min_bytes =
            sizeof(ShmRingHeader) + static_cast<std::size_t>(expected_capacity_) * sizeof(SlotT);
        return mapping_.open_existing_rw(shm_name_, min_bytes);
    }

    void close() noexcept { mapping_.close(false); }

    ShmReadStatus pop(SlotT& out_slot,
                      uint64_t max_age_ns,
                      uint64_t now_ns = 0ULL,
                      bool check_writer_pid = true) noexcept {
        if (!mapping_.is_open()) {
            return ShmReadStatus::NotOpen;
        }
        const ShmRingHeader* hdr = header();
        const ShmReadStatus hdr_status = validate_header(*hdr, check_writer_pid);
        if (hdr_status != ShmReadStatus::Ok) {
            return hdr_status;
        }

        uint32_t slot_idx = 0U;
        uint32_t next_read_idx = 0U;
        if (gokay_ring_reader_peek(hdr, &slot_idx, &next_read_idx) == 0) {
            return ShmReadStatus::NoNewData;
        }

        const SlotT candidate = slots()[slot_idx];
        gokay_ring_reader_commit(header(), next_read_idx);

        if (!verify_slot_crc32(candidate)) {
            return ShmReadStatus::CrcMismatch;
        }

        if (max_age_ns > 0ULL) {
            const uint64_t ref_now = (now_ns != 0ULL) ? now_ns : monotonic_now_ns();
            const uint64_t slot_ts = slot_timestamp_ns(candidate);
            if (ref_now > slot_ts && (ref_now - slot_ts) > max_age_ns) {
                return ShmReadStatus::StaleData;
            }
        }

        out_slot = candidate;
        return ShmReadStatus::Ok;
    }

    [[nodiscard]] bool is_open() const noexcept { return mapping_.is_open(); }
    [[nodiscard]] uint32_t available_read() const noexcept {
        return mapping_.is_open() ? gokay_ring_available_read(header()) : 0U;
    }
    [[nodiscard]] const ShmRingHeader* header_view() const noexcept {
        return mapping_.is_open() ? header() : nullptr;
    }

private:
    ShmReadStatus validate_header(const ShmRingHeader& hdr, bool check_writer_pid) const noexcept {
        if (hdr.magic != GOKAY_SHM_MAGIC) {
            return ShmReadStatus::InvalidMagic;
        }
        if (hdr.schema_version != GOKAY_SHM_SCHEMA_VERSION) {
            return ShmReadStatus::InvalidSchemaVersion;
        }
        if (hdr.slot_size != sizeof(SlotT) ||
            hdr.channel_id != static_cast<uint32_t>(expected_channel_) ||
            hdr.capacity == 0U ||
            (expected_capacity_ != 0U && hdr.capacity != expected_capacity_)) {
            return ShmReadStatus::InvalidSlotSize;
        }
        if (check_writer_pid && hdr.writer_pid != 0U && is_process_dead(hdr.writer_pid)) {
            return ShmReadStatus::WriterDead;
        }
        return ShmReadStatus::Ok;
    }

    ShmRingHeader* header() noexcept { return static_cast<ShmRingHeader*>(mapping_.data()); }
    const ShmRingHeader* header() const noexcept {
        return static_cast<const ShmRingHeader*>(mapping_.data());
    }
    const SlotT* slots() const noexcept {
        const auto* base = static_cast<const uint8_t*>(mapping_.data());
        return reinterpret_cast<const SlotT*>(base + sizeof(ShmRingHeader));
    }

    ShmMapping mapping_;
    std::string shm_name_;
    ChannelId expected_channel_ = ChannelId::FinalFlightCmd;
    uint32_t expected_capacity_ = 16U;
};

}  // namespace gokay
