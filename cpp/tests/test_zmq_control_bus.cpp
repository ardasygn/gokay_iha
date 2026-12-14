#include <gtest/gtest.h>

#include "gokay/zmq_control_bus.hpp"

#include <chrono>
#include <filesystem>
#include <set>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

std::string unique_ipc_dir(const char* tag) {
    return "/tmp/gokay_zmq_" + std::to_string(static_cast<unsigned long>(::getpid())) + "_" + tag;
}

TEST(ZmqControlBusTest, ChannelSpecsMatchIpcContract) {
    const auto z01 = gokay::get_zmq_channel_spec(gokay::ZmqChannel::BatteryPdb);
    EXPECT_EQ(z01.pattern, gokay::ZmqPattern::PubSub);
    EXPECT_TRUE(z01.conflate);
    EXPECT_EQ(z01.hwm, 4);

    const auto z02 = gokay::get_zmq_channel_spec(gokay::ZmqChannel::SafetyEvents);
    EXPECT_EQ(z02.pattern, gokay::ZmqPattern::PushPull);
    EXPECT_FALSE(z02.conflate);
    EXPECT_EQ(z02.hwm, 512);

    const auto z03 = gokay::get_zmq_channel_spec(gokay::ZmqChannel::DecisionAudit);
    EXPECT_FALSE(z03.conflate);
    EXPECT_EQ(z03.hwm, 256);

    const auto z05 = gokay::get_zmq_channel_spec(gokay::ZmqChannel::BlackboxSnapshot);
    EXPECT_FALSE(z05.conflate);
    EXPECT_EQ(z05.hwm, 128);

    const auto z06 = gokay::get_zmq_channel_spec(gokay::ZmqChannel::GcsCmd);
    EXPECT_FALSE(z06.conflate);
    EXPECT_EQ(z06.hwm, 64);

    const auto z08 = gokay::get_zmq_channel_spec(gokay::ZmqChannel::SitlTelemetry);
    EXPECT_TRUE(z08.conflate);
    EXPECT_EQ(z08.hwm, 4);
    EXPECT_EQ(gokay::make_zmq_endpoint(gokay::ZmqChannel::SitlTelemetry),
              "tcp://127.0.0.1:5669");
    EXPECT_EQ(gokay::make_zmq_endpoint(gokay::ZmqChannel::SafetyEvents, "/run/gokay"),
              "ipc:///run/gokay/safety_events.sock");
}

TEST(ZmqControlBusTest, SafetyEventsMultiProducerPushToSinglePull) {
    if (!gokay::ZmqContext::is_supported()) {
        GTEST_SKIP() << "libzmq disabled in this build (GOKAY_HAS_ZMQ=0)";
    }

    const std::string dir = unique_ipc_dir("z02");
    std::filesystem::create_directories(dir);
    const std::string ep = gokay::make_zmq_endpoint(gokay::ZmqChannel::SafetyEvents, dir);

    gokay::ZmqContext ctx;
    ASSERT_TRUE(ctx.is_valid());

    gokay::ZmqControlSocket pull_consumer;
    ASSERT_EQ(pull_consumer.open(ctx, gokay::ZmqChannel::SafetyEvents, gokay::ZmqRole::Pull, ep),
              gokay::ZmqStatus::Ok);

    // Non-blocking recv on empty PULL socket must return WouldBlock immediately
    std::string empty_msg;
    EXPECT_EQ(pull_consumer.recv_nonblocking(empty_msg), gokay::ZmqStatus::WouldBlock);

    // Multiple producers connect simultaneously to the single PULL bind (no EADDRINUSE)
    gokay::ZmqControlSocket prod_flight_core;
    gokay::ZmqControlSocket prod_pixhawk;
    gokay::ZmqControlSocket prod_vision;
    ASSERT_EQ(prod_flight_core.open(ctx, gokay::ZmqChannel::SafetyEvents, gokay::ZmqRole::Push, ep),
              gokay::ZmqStatus::Ok);
    ASSERT_EQ(prod_pixhawk.open(ctx, gokay::ZmqChannel::SafetyEvents, gokay::ZmqRole::Push, ep),
              gokay::ZmqStatus::Ok);
    ASSERT_EQ(prod_vision.open(ctx, gokay::ZmqChannel::SafetyEvents, gokay::ZmqRole::Push, ep),
              gokay::ZmqStatus::Ok);

    std::set<std::string> expected{"ev_fc_1", "ev_px_1", "ev_vis_1", "ev_fc_2"};
    EXPECT_EQ(prod_flight_core.send_nonblocking("ev_fc_1"), gokay::ZmqStatus::Ok);
    EXPECT_EQ(prod_pixhawk.send_nonblocking("ev_px_1"), gokay::ZmqStatus::Ok);
    EXPECT_EQ(prod_vision.send_nonblocking("ev_vis_1"), gokay::ZmqStatus::Ok);
    EXPECT_EQ(prod_flight_core.send_nonblocking("ev_fc_2"), gokay::ZmqStatus::Ok);

    std::set<std::string> received;
    for (int attempt = 0; attempt < 200 && received.size() < expected.size(); ++attempt) {
        std::string msg;
        if (pull_consumer.recv_nonblocking(msg) == gokay::ZmqStatus::Ok) {
            received.insert(msg);
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }

    EXPECT_EQ(received, expected);

    prod_flight_core.close();
    prod_pixhawk.close();
    prod_vision.close();
    pull_consumer.close();
    ctx.close();
    std::filesystem::remove_all(dir);
}

TEST(ZmqControlBusTest, PubSubConflateAndNonLossyDelivery) {
    if (!gokay::ZmqContext::is_supported()) {
        GTEST_SKIP() << "libzmq disabled in this build (GOKAY_HAS_ZMQ=0)";
    }

    const std::string dir = unique_ipc_dir("pubsub");
    std::filesystem::create_directories(dir);
    const std::string ep_conflate = gokay::make_zmq_endpoint(gokay::ZmqChannel::BatteryPdb, dir);
    const std::string ep_cmd = gokay::make_zmq_endpoint(gokay::ZmqChannel::GcsCmd, dir);

    gokay::ZmqContext ctx;
    ASSERT_TRUE(ctx.is_valid());

    // 1. Z01 CONFLATE=1 test
    gokay::ZmqControlSocket pub_batt;
    gokay::ZmqControlSocket sub_batt;
    ASSERT_EQ(pub_batt.open(ctx, gokay::ZmqChannel::BatteryPdb, gokay::ZmqRole::Publisher, ep_conflate),
              gokay::ZmqStatus::Ok);
    ASSERT_EQ(sub_batt.open(ctx, gokay::ZmqChannel::BatteryPdb, gokay::ZmqRole::Subscriber, ep_conflate),
              gokay::ZmqStatus::Ok);

    // Wait briefly for IPC PUB/SUB subscription handshake using a probe message
    bool handshake_ok = false;
    for (int i = 0; i < 100 && !handshake_ok; ++i) {
        EXPECT_EQ(pub_batt.send_nonblocking("warmup"), gokay::ZmqStatus::Ok);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        std::string rx;
        if (sub_batt.recv_nonblocking(rx) == gokay::ZmqStatus::Ok) {
            handshake_ok = true;
        }
    }
    ASSERT_TRUE(handshake_ok);

    // Drain any residual warmup frames
    std::string drain;
    while (sub_batt.recv_nonblocking(drain) == gokay::ZmqStatus::Ok) {
    }

    // Burst 20 messages before subscriber reads; CONFLATE=1 retains latest ("batt_19")
    for (int i = 0; i < 20; ++i) {
        EXPECT_EQ(pub_batt.send_nonblocking("batt_" + std::to_string(i)), gokay::ZmqStatus::Ok);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    std::vector<std::string> batt_msgs;
    for (int attempt = 0; attempt < 50; ++attempt) {
        std::string rx;
        const auto st = sub_batt.recv_nonblocking(rx);
        if (st == gokay::ZmqStatus::Ok) {
            batt_msgs.push_back(rx);
        } else if (!batt_msgs.empty()) {
            break;
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }
    ASSERT_FALSE(batt_msgs.empty());
    EXPECT_EQ(batt_msgs.back(), "batt_19");
    EXPECT_LE(batt_msgs.size(), 2U);

    // 2. Z06 GcsCmd (CONFLATE=0, HWM=64) preserves ordered burst
    gokay::ZmqControlSocket pub_cmd;
    gokay::ZmqControlSocket sub_cmd;
    ASSERT_EQ(pub_cmd.open(ctx, gokay::ZmqChannel::GcsCmd, gokay::ZmqRole::Publisher, ep_cmd),
              gokay::ZmqStatus::Ok);
    ASSERT_EQ(sub_cmd.open(ctx, gokay::ZmqChannel::GcsCmd, gokay::ZmqRole::Subscriber, ep_cmd),
              gokay::ZmqStatus::Ok);

    bool cmd_ready = false;
    for (int i = 0; i < 100 && !cmd_ready; ++i) {
        EXPECT_EQ(pub_cmd.send_nonblocking("cmd_probe"), gokay::ZmqStatus::Ok);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        std::string rx;
        if (sub_cmd.recv_nonblocking(rx) == gokay::ZmqStatus::Ok) {
            cmd_ready = true;
        }
    }
    ASSERT_TRUE(cmd_ready);
    while (sub_cmd.recv_nonblocking(drain) == gokay::ZmqStatus::Ok) {
    }

    for (int i = 0; i < 5; ++i) {
        EXPECT_EQ(pub_cmd.send_nonblocking("cmd_" + std::to_string(i)), gokay::ZmqStatus::Ok);
    }
    std::vector<std::string> cmd_msgs;
    for (int attempt = 0; attempt < 100 && cmd_msgs.size() < 5U; ++attempt) {
        std::string rx;
        if (sub_cmd.recv_nonblocking(rx) == gokay::ZmqStatus::Ok) {
            cmd_msgs.push_back(rx);
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }
    ASSERT_EQ(cmd_msgs.size(), 5U);
    EXPECT_EQ(cmd_msgs[0], "cmd_0");
    EXPECT_EQ(cmd_msgs[4], "cmd_4");

    pub_batt.close();
    sub_batt.close();
    pub_cmd.close();
    sub_cmd.close();
    ctx.close();
    std::filesystem::remove_all(dir);
}

}  // namespace
