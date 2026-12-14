#include "gokay/camera_capture.hpp"
#include "gokay/rtsp_streamer.hpp"

#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <fcntl.h>
#include <memory>
#include <netinet/in.h>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

namespace gokay {
namespace {

int create_loopback_listener(uint16_t requested_port, uint16_t* out_port) {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        return -1;
    }
    const int reuse = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        ::close(fd);
        return -1;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(requested_port);
    if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0 ||
        ::listen(fd, 4) < 0) {
        ::close(fd);
        return -1;
    }

    sockaddr_in bound{};
    socklen_t len = sizeof(bound);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&bound), &len) == 0 && out_port != nullptr) {
        *out_port = ntohs(bound.sin_port);
    }
    return fd;
}

TEST(RtspStreamerTest, PipelineStringsAndEnvConfig) {
    RtspStreamerConfig cfg;
    cfg.mediamtx_host = "10.0.0.5";
    cfg.rtsp_port = 8554U;
    cfg.hls_port = 8888U;
    cfg.stream_path = "live/kamera";
    cfg.width = 1920;
    cfg.height = 1080;
    cfg.fps = 30;
    cfg.use_v4l2_h264 = true;

    EXPECT_EQ(cfg.rtsp_publish_url(), "rtsp://10.0.0.5:8554/live/kamera");
    EXPECT_EQ(cfg.hls_playback_url(), "http://10.0.0.5:8888/live/kamera/index.m3u8");

    const std::string branch1 = build_rtsp_branch_pipeline_string(cfg);
    EXPECT_NE(branch1.find("queue max-size-buffers=2 leaky=downstream"), std::string::npos);
    EXPECT_NE(branch1.find("v4l2convert"), std::string::npos);
    EXPECT_NE(branch1.find("v4l2h264enc"), std::string::npos);
    EXPECT_NE(branch1.find("h264parse"), std::string::npos);
    EXPECT_NE(branch1.find("rtspclientsink location=rtsp://10.0.0.5:8554/live/kamera"),
              std::string::npos);

    CameraCaptureConfig cam_cfg;
    const std::string full = build_full_tee_rtsp_shm_pipeline(cam_cfg, cfg);
    EXPECT_NE(full.find("libcamerasrc af-mode=manual lens-position=0"), std::string::npos);
    EXPECT_NE(full.find("tee name=t"), std::string::npos);
    EXPECT_NE(full.find("shmsink socket-path=/run/gokay/cam_shm.sock"), std::string::npos);

    ::setenv("GOKAY_MEDIAMTX_HOST", "kamera.ardas.online", 1);
    ::setenv("GOKAY_RTSP_PORT", "9554", 1);
    ::setenv("GOKAY_STREAM_PATH", "/test/uav1", 1);
    const auto env_cfg = RtspStreamerConfig::from_env();
    EXPECT_EQ(env_cfg.mediamtx_host, "kamera.ardas.online");
    EXPECT_EQ(env_cfg.rtsp_port, 9554U);
    EXPECT_EQ(env_cfg.stream_path, "test/uav1");
    ::unsetenv("GOKAY_MEDIAMTX_HOST");
    ::unsetenv("GOKAY_RTSP_PORT");
    ::unsetenv("GOKAY_STREAM_PATH");
}

TEST(RtspStreamerTest, AutoReconnectWithin5SecondsWithoutStallingBranch2) {
    uint16_t server_port = 0U;
    int listen_fd = create_loopback_listener(0U, &server_port);
    ASSERT_GE(listen_fd, 0);
    ASSERT_GT(server_port, 0U);

    std::atomic<bool> server_should_run{true};
    std::atomic<int> accepted_fd{-1};
    auto start_server_loop = [&](int lfd) {
        return std::thread([lfd, &server_should_run, &accepted_fd]() {
            char drain[256];
            while (server_should_run.load(std::memory_order_acquire)) {
                if (accepted_fd.load(std::memory_order_acquire) < 0) {
                    const int cfd = ::accept(lfd, nullptr, nullptr);
                    if (cfd >= 0) {
                        const int f = ::fcntl(cfd, F_GETFL, 0);
                        if (f >= 0) {
                            (void)::fcntl(cfd, F_SETFL, f | O_NONBLOCK);
                        }
                        accepted_fd.store(cfd, std::memory_order_release);
                    }
                } else {
                    const int cfd = accepted_fd.load(std::memory_order_acquire);
                    const ssize_t n = ::recv(cfd, drain, sizeof(drain), 0);
                    if (n == 0) {
                        ::close(cfd);
                        accepted_fd.store(-1, std::memory_order_release);
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            const int cfd = accepted_fd.exchange(-1, std::memory_order_acq_rel);
            if (cfd >= 0) {
                ::close(cfd);
            }
            ::close(lfd);
        });
    };

    std::thread server_thread = start_server_loop(listen_fd);

    RtspStreamerConfig rcfg;
    rcfg.mediamtx_host = "127.0.0.1";
    rcfg.rtsp_port = server_port;
    rcfg.reconnect_interval_ms = 100U;
    rcfg.connect_timeout_ms = 200U;
    RtspStreamerController rtsp(rcfg);
    ASSERT_TRUE(rtsp.start());
    EXPECT_TRUE(rtsp.is_connected());

    CameraCaptureConfig ccfg;
    ccfg.source_mode = CameraSourceMode::SyntheticMemory;
    ccfg.branch_queue_capacity = 2U;
    CameraTeePipeline tee(ccfg);
    std::atomic<uint64_t> yolo_frames{0ULL};

    ASSERT_TRUE(tee.start(
        [&](const CameraFrame& f) { rtsp.on_branch1_frame(f); },
        [&](const CameraFrame&) { yolo_frames.fetch_add(1ULL, std::memory_order_relaxed); }));

    uint64_t frame_id = 0ULL;
    auto push_batch = [&](int count) {
        for (int i = 0; i < count; ++i) {
            auto frame = std::make_shared<CameraFrame>();
            frame->frame_id = ++frame_id;
            frame->capture_ts_ns = frame_id * 20'000'000ULL;
            frame->width = 640;
            frame->height = 360;
            frame->channels = 3;
            frame->data.assign(64U, 0x55U);
            ASSERT_TRUE(tee.push_frame(frame));
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    };

    // Phase 1: Healthy streaming
    push_batch(15);
    EXPECT_GT(rtsp.stats().frames_sent, 0ULL);

    // Phase 2: Tear down mock MediaMTX server cleanly and keep producing frames
    server_should_run.store(false, std::memory_order_release);
    server_thread.join();

    push_batch(15);
    EXPECT_EQ(rtsp.stats().state, RtspStreamState::Reconnecting);
    EXPECT_FALSE(rtsp.is_connected());

    // Phase 3: Restart mock MediaMTX on same port; auto-reconnect must finish within <= 5 s
    server_should_run.store(true, std::memory_order_release);
    uint16_t rebound_port = 0U;
    listen_fd = create_loopback_listener(server_port, &rebound_port);
    ASSERT_GE(listen_fd, 0);
    server_thread = start_server_loop(listen_fd);

    bool reconnected = false;
    for (int wait = 0; wait < 200; ++wait) {
        auto frame = std::make_shared<CameraFrame>();
        frame->frame_id = ++frame_id;
        frame->capture_ts_ns = frame_id * 20'000'000ULL;
        frame->width = 640;
        frame->height = 360;
        frame->channels = 3;
        frame->data.assign(64U, 0x55U);
        ASSERT_TRUE(tee.push_frame(frame));

        const auto st = rtsp.stats();
        if (st.connected && st.reconnect_successes >= 1ULL) {
            reconnected = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    EXPECT_TRUE(reconnected);

    push_batch(10);
    for (int wait = 0; wait < 50 && yolo_frames.load() < frame_id; ++wait) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    const auto final_rtsp = rtsp.stats();
    const auto final_tee = tee.stats();
    EXPECT_TRUE(final_rtsp.connected);
    EXPECT_GE(final_rtsp.reconnect_successes, 1ULL);
    EXPECT_LE(final_rtsp.last_reconnect_ms, 5000ULL);
    EXPECT_GT(final_rtsp.frames_sent, 15ULL);
    EXPECT_EQ(final_tee.yolo_delivered, frame_id);
    EXPECT_EQ(final_tee.yolo_dropped, 0ULL);

    tee.stop();
    rtsp.stop();
    server_should_run.store(false, std::memory_order_release);
    server_thread.join();
}

}  // namespace
}  // namespace gokay
