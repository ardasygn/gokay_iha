#include "gokay/shm_bus.hpp"

#include <cstring>
#include <utility>

#ifdef __unix__
#include <fcntl.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

namespace gokay {

namespace {

std::string normalize_shm_name(std::string_view base_name, std::string_view prefix) {
    std::string clean_prefix(prefix);
    while (!clean_prefix.empty() && clean_prefix.front() == '/') {
        clean_prefix.erase(clean_prefix.begin());
    }
    std::string clean_base(base_name);
    while (!clean_base.empty() && clean_base.front() == '/') {
        clean_base.erase(clean_base.begin());
    }
    std::string out = "/";
    out.append(clean_prefix);
    out.append(clean_base);
    return out;
}

std::string_view base_channel_name(ChannelId channel) noexcept {
    switch (channel) {
        case ChannelId::SafetyState: return "gokay_safety_state";
        case ChannelId::SafetyStatus: return "gokay_safety_status";
        case ChannelId::FinalFlightCmd: return "gokay_final_cmd";
        case ChannelId::EmergencyOverride: return "gokay_emg_override";
        case ChannelId::SensorGps: return "gokay_sns_gps";
        case ChannelId::SensorRadar: return "gokay_sns_radar";
        case ChannelId::SensorMotorsImu: return "gokay_sns_motors";
        case ChannelId::SensorLidar: return "gokay_sns_lidar";
        case ChannelId::VisionTarget: return "gokay_vision_target";
        case ChannelId::ModuleIdentity: return "gokay_module_id";
        case ChannelId::CameraFrames: return "gokay_cam_shm";
        case ChannelId::MavlinkHeartbeat: return "gokay_mavlink_hb";
    }
    return "gokay_unknown";
}

#ifdef __unix__
class ScopedUmask {
public:
    explicit ScopedUmask(mode_t mask) noexcept : prev_(::umask(mask)) {}
    ~ScopedUmask() { ::umask(prev_); }

    ScopedUmask(const ScopedUmask&) = delete;
    ScopedUmask& operator=(const ScopedUmask&) = delete;

private:
    mode_t prev_;
};

void prefault_pages_zero(void* ptr, std::size_t byte_size) noexcept {
    volatile uint8_t* bytes = static_cast<volatile uint8_t*>(ptr);
    std::memset(ptr, 0, byte_size);
    const long page_sz_raw = ::sysconf(_SC_PAGESIZE);
    const std::size_t page_sz = (page_sz_raw > 0) ? static_cast<std::size_t>(page_sz_raw) : 4096U;
    for (std::size_t off = 0U; off < byte_size; off += page_sz) {
        bytes[off] = 0U;
    }
    if (byte_size > 0U) {
        bytes[byte_size - 1U] = 0U;
    }
}
#endif

}  // namespace

MemoryLockResult lock_memory_and_prefault(std::size_t stack_bytes) noexcept {
    MemoryLockResult res{};
#ifdef __unix__
    if (::mlockall(MCL_CURRENT | MCL_FUTURE) == 0) {
        res.mlock_succeeded = true;
        res.mlock_errno = 0;
    } else {
        // Non-fatal in unprivileged containers (ENOMEM / EPERM)
        res.mlock_succeeded = false;
        res.mlock_errno = errno;
    }
#endif
    if (stack_bytes > 0U) {
        constexpr std::size_t kMaxChunk = 65536U;
        const std::size_t capped = (stack_bytes > kMaxChunk) ? kMaxChunk : stack_bytes;
        volatile uint8_t stack_buf[kMaxChunk];
        for (std::size_t i = 0U; i < capped; i += 4096U) {
            stack_buf[i] = 0U;
        }
        stack_buf[capped - 1U] = 0U;
        const volatile uint8_t readback = stack_buf[capped - 1U];
        (void)readback;
        res.stack_prefaulted = true;
    }
    return res;
}

std::string make_shm_name(ChannelId channel, std::string_view prefix) {
    return normalize_shm_name(base_channel_name(channel), prefix);
}

bool unlink_shm_object(std::string_view shm_name) noexcept {
#ifdef __unix__
    const std::string name_str(shm_name);
    if (::shm_unlink(name_str.c_str()) == 0) {
        return true;
    }
    return errno == ENOENT;
#else
    (void)shm_name;
    return false;
#endif
}

bool is_process_dead(uint32_t pid) noexcept {
#ifdef __unix__
    if (pid == 0U) {
        return false;
    }
    if (::kill(static_cast<pid_t>(pid), 0) == -1 && errno == ESRCH) {
        return true;
    }
    return false;
#else
    (void)pid;
    return false;
#endif
}

ShmMapping::~ShmMapping() {
    close(false);
}

ShmMapping::ShmMapping(ShmMapping&& other) noexcept
    : ptr_(std::exchange(other.ptr_, nullptr)),
      size_(std::exchange(other.size_, 0U)),
      fd_(std::exchange(other.fd_, -1)),
      last_errno_(std::exchange(other.last_errno_, 0)),
      name_(std::move(other.name_)) {}

ShmMapping& ShmMapping::operator=(ShmMapping&& other) noexcept {
    if (this != &other) {
        close(false);
        ptr_ = std::exchange(other.ptr_, nullptr);
        size_ = std::exchange(other.size_, 0U);
        fd_ = std::exchange(other.fd_, -1);
        last_errno_ = std::exchange(other.last_errno_, 0);
        name_ = std::move(other.name_);
    }
    return *this;
}

bool ShmMapping::open_create_rw(std::string_view shm_name,
                                std::size_t byte_size,
                                bool zero_and_prefault) {
    close(false);
#ifdef __unix__
    if (shm_name.empty() || byte_size == 0U) {
        last_errno_ = EINVAL;
        return false;
    }
    name_ = std::string(shm_name);

    int fd = -1;
    {
        ScopedUmask umask_guard(0007);
        fd = ::shm_open(name_.c_str(), O_CREAT | O_RDWR, 0660);
    }
    if (fd < 0) {
        last_errno_ = errno;
        name_.clear();
        return false;
    }
    (void)::fchmod(fd, 0660);

    if (::ftruncate(fd, static_cast<off_t>(byte_size)) != 0) {
        last_errno_ = errno;
        ::close(fd);
        name_.clear();
        return false;
    }

    void* mapped = ::mmap(nullptr, byte_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (mapped == MAP_FAILED) {
        last_errno_ = errno;
        ::close(fd);
        name_.clear();
        return false;
    }

    if (zero_and_prefault) {
        prefault_pages_zero(mapped, byte_size);
    }

    ptr_ = mapped;
    size_ = byte_size;
    fd_ = fd;
    last_errno_ = 0;
    return true;
#else
    (void)shm_name;
    (void)byte_size;
    (void)zero_and_prefault;
    last_errno_ = ENOTSUP;
    return false;
#endif
}

bool ShmMapping::open_existing_rw(std::string_view shm_name, std::size_t min_byte_size) {
    close(false);
#ifdef __unix__
    if (shm_name.empty() || min_byte_size == 0U) {
        last_errno_ = EINVAL;
        return false;
    }
    name_ = std::string(shm_name);

    const int fd = ::shm_open(name_.c_str(), O_RDWR, 0660);
    if (fd < 0) {
        last_errno_ = errno;
        name_.clear();
        return false;
    }

    struct stat st {};
    if (::fstat(fd, &st) != 0 || static_cast<std::size_t>(st.st_size) < min_byte_size) {
        last_errno_ = (st.st_size >= 0) ? EINVAL : errno;
        ::close(fd);
        name_.clear();
        return false;
    }

    const auto map_size = static_cast<std::size_t>(st.st_size);
    void* mapped = ::mmap(nullptr, map_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (mapped == MAP_FAILED) {
        last_errno_ = errno;
        ::close(fd);
        name_.clear();
        return false;
    }

    ptr_ = mapped;
    size_ = map_size;
    fd_ = fd;
    last_errno_ = 0;
    return true;
#else
    (void)shm_name;
    (void)min_byte_size;
    last_errno_ = ENOTSUP;
    return false;
#endif
}

void ShmMapping::close(bool unlink_on_close) noexcept {
#ifdef __unix__
    if (ptr_ != nullptr && size_ > 0U) {
        ::munmap(ptr_, size_);
    }
    if (fd_ >= 0) {
        ::close(fd_);
    }
    if (unlink_on_close && !name_.empty()) {
        ::shm_unlink(name_.c_str());
    }
#else
    (void)unlink_on_close;
#endif
    ptr_ = nullptr;
    size_ = 0U;
    fd_ = -1;
    name_.clear();
}

template <typename SlotT>
uint32_t ShmTripleWriter<SlotT>::current_pid() noexcept {
#ifdef __unix__
    return static_cast<uint32_t>(::getpid());
#else
    return 0U;
#endif
}

template <typename SlotT>
uint32_t ShmRingWriter<SlotT>::current_pid() noexcept {
#ifdef __unix__
    return static_cast<uint32_t>(::getpid());
#else
    return 0U;
#endif
}

/* Explicit template instantiations for all normative ABI slot types */
template class ShmTripleWriter<SafetyState>;
template class ShmTripleReader<SafetyState>;
template class ShmTripleWriter<SafetyStatus>;
template class ShmTripleReader<SafetyStatus>;
template class ShmTripleWriter<GpsRtk>;
template class ShmTripleReader<GpsRtk>;
template class ShmTripleWriter<RadarAlt>;
template class ShmTripleReader<RadarAlt>;
template class ShmTripleWriter<MotorImu>;
template class ShmTripleReader<MotorImu>;
template class ShmTripleWriter<LidarScan>;
template class ShmTripleReader<LidarScan>;
template class ShmTripleWriter<VisionTarget>;
template class ShmTripleReader<VisionTarget>;
template class ShmTripleWriter<ModuleIdentity>;
template class ShmTripleReader<ModuleIdentity>;
template class ShmTripleWriter<MavlinkHeartbeat>;
template class ShmTripleReader<MavlinkHeartbeat>;

template class ShmRingWriter<FlightCommand>;
template class ShmRingReader<FlightCommand>;
template class ShmRingWriter<EmergencyOverride>;
template class ShmRingReader<EmergencyOverride>;

}  // namespace gokay
