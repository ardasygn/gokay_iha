#include "gokay/density_filter.hpp"
#include "gokay/clock.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace gokay {

namespace {

constexpr std::size_t source_index(AlgorithmSourceId s) noexcept {
    const auto idx = static_cast<std::size_t>(s);
    return (idx < DensityConsensusFilter::kSourceCount) ? idx : 0U;
}

}  // namespace

DensityConsensusFilter::DensityConsensusFilter(DensityFilterConfig cfg) noexcept : cfg_(cfg) {
    cfg_.window_ns = std::max<uint64_t>(10'000'000ULL, cfg_.window_ns);
    cfg_.velocity_bin_width_mps = std::max(0.01f, cfg_.velocity_bin_width_mps);
    cfg_.yaw_bin_width_dps = std::max(0.1f, cfg_.yaw_bin_width_dps);
    cfg_.unit_bin_width = std::max(0.005f, cfg_.unit_bin_width);
}

void DensityConsensusFilter::reset() noexcept {
    for (auto& r : rings_) {
        r.head = 0U;
        r.tail = 0U;
        r.count = 0U;
    }
    filtered_count_ = 0ULL;
}

void DensityConsensusFilter::purge_expired(SourceRing& ring, uint64_t ref_ts_ns) const noexcept {
    const uint64_t cutoff = (ref_ts_ns > cfg_.window_ns) ? (ref_ts_ns - cfg_.window_ns) : 0ULL;
    while (ring.count > 0U && ring.entries[ring.tail].timestamp_ns < cutoff) {
        ring.tail = (ring.tail + 1U) % kRingCapacity;
        --ring.count;
    }
}

void DensityConsensusFilter::push_sample(SourceRing& ring, const AlgorithmCommand& cmd) noexcept {
    if (ring.count == kRingCapacity) {
        ring.tail = (ring.tail + 1U) % kRingCapacity;
        --ring.count;
    }
    ring.entries[ring.head] = cmd;
    ring.head = (ring.head + 1U) % kRingCapacity;
    ++ring.count;
}

template <typename Extractor>
float DensityConsensusFilter::dominant_bin_mean(const SourceRing& ring,
                                                  Extractor&& extract,
                                                  float bin_width) noexcept {
    if (ring.count == 0U) {
        return 0.0f;
    }
    if (ring.count == 1U) {
        return extract(ring.entries[ring.tail]);
    }

    struct BinAccum {
        bool used{false};
        int64_t bin_idx{0};
        uint32_t freq{0U};
        double sum{0.0};
        std::size_t last_order{0U};
    };

    std::array<BinAccum, kRingCapacity> bins{};
    std::size_t unique_bins = 0U;
    const double inv_bin = 1.0 / static_cast<double>(bin_width);

    for (std::size_t i = 0U; i < ring.count; ++i) {
        const auto& sample = ring.entries[(ring.tail + i) % kRingCapacity];
        const float raw_val = extract(sample);
        const double val = std::isfinite(raw_val) ? static_cast<double>(raw_val) : 0.0;
        const auto bidx = static_cast<int64_t>(std::floor((val * inv_bin) + 0.5));

        std::size_t slot = unique_bins;
        for (std::size_t j = 0U; j < unique_bins; ++j) {
            if (bins[j].bin_idx == bidx) {
                slot = j;
                break;
            }
        }
        if (slot == unique_bins) {
            bins[slot].used = true;
            bins[slot].bin_idx = bidx;
            ++unique_bins;
        }
        bins[slot].freq += 1U;
        bins[slot].sum += val;
        bins[slot].last_order = i;
    }

    std::size_t best = 0U;
    for (std::size_t j = 1U; j < unique_bins; ++j) {
        if (bins[j].freq > bins[best].freq ||
            (bins[j].freq == bins[best].freq && bins[j].last_order > bins[best].last_order)) {
            best = j;
        }
    }

    return static_cast<float>(bins[best].sum / static_cast<double>(bins[best].freq));
}

AlgorithmCommand DensityConsensusFilter::filter(const AlgorithmCommand& raw,
                                                uint64_t now_ns) noexcept {
    SourceRing& ring = rings_[source_index(raw.source)];
    uint64_t ref_ts = (now_ns != 0ULL) ? now_ns : raw.timestamp_ns;
    if (ref_ts == 0ULL) {
        ref_ts = monotonic_now_ns();
    }
    ref_ts = std::max(ref_ts, raw.timestamp_ns);

    AlgorithmCommand sanitized = raw;
    if (sanitized.timestamp_ns == 0ULL) {
        sanitized.timestamp_ns = ref_ts;
    }
    sanitized.braking_damping_factor = std::clamp(sanitized.braking_damping_factor, 0.0f, 1.0f);

    purge_expired(ring, ref_ts);
    push_sample(ring, sanitized);

    AlgorithmCommand out = sanitized;
    out.vx_mps = dominant_bin_mean(
        ring, [](const AlgorithmCommand& c) { return c.vx_mps; }, cfg_.velocity_bin_width_mps);
    out.vy_mps = dominant_bin_mean(
        ring, [](const AlgorithmCommand& c) { return c.vy_mps; }, cfg_.velocity_bin_width_mps);
    out.vz_mps = dominant_bin_mean(
        ring, [](const AlgorithmCommand& c) { return c.vz_mps; }, cfg_.velocity_bin_width_mps);
    out.yaw_rate_dps = dominant_bin_mean(
        ring, [](const AlgorithmCommand& c) { return c.yaw_rate_dps; }, cfg_.yaw_bin_width_dps);
    out.dynamic_multiplier = std::max(
        0.0f,
        dominant_bin_mean(
            ring,
            [](const AlgorithmCommand& c) { return c.dynamic_multiplier; },
            cfg_.unit_bin_width));
    out.braking_damping_factor = std::clamp(
        dominant_bin_mean(
            ring,
            [](const AlgorithmCommand& c) { return c.braking_damping_factor; },
            cfg_.unit_bin_width),
        0.0f,
        1.0f);

    std::size_t act_votes = 0U;
    for (std::size_t i = 0U; i < ring.count; ++i) {
        if (ring.entries[(ring.tail + i) % kRingCapacity].request_payload_actuate) {
            ++act_votes;
        }
    }
    // Fail-closed majority vote: strict > 50% required
    out.request_payload_actuate = (act_votes * 2U) > ring.count;

    ++filtered_count_;
    return out;
}

std::size_t DensityConsensusFilter::window_count(AlgorithmSourceId source,
                                                 uint64_t now_ns) noexcept {
    SourceRing& ring = rings_[source_index(source)];
    purge_expired(ring, now_ns);
    return ring.count;
}

}  // namespace gokay
