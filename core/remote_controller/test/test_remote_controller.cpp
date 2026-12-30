#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "remote_controller/remote_controller.hpp"
#include "rm_message/msg/remote_control.hpp"
#include "rm_message/srv/get_chassis_control_source_list.hpp"
#include "rm_message/srv/get_current_chassis_control_source.hpp"
#include "rm_message/srv/set_current_chassis_control_source.hpp"
#include "rclcpp/rclcpp.hpp"

namespace RM_REMOTE_CONTROLLER
{
namespace
{

using namespace std::chrono_literals;

rm_message::msg::RemoteControl MakeNeutralRemoteControl()
{
    rm_message::msg::RemoteControl msg;
    msg.chanal0 = 1024;
    msg.chanal1 = 1024;
    msg.chanal2 = 1024;
    msg.chanal3 = 1024;
    return msg;
}

class RemoteControllerTest : public ::testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        if (!rclcpp::ok()) {
            int argc = 0;
            char ** argv = nullptr;
            rclcpp::init(argc, argv);
        }
    }

    static void TearDownTestSuite()
    {
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
    }

    void SetUp() override
    {
        const std::vector<rclcpp::Parameter> parameters = GetParameterOverrides();

        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides(parameters);

        dut_node_ = std::make_shared<RemoteController>(options);
        helper_node_ = std::make_shared<rclcpp::Node>("remote_controller_test_helper");

        remote_pub_ = helper_node_->create_publisher<rm_message::msg::RemoteControl>(
            "/test/remote_controller/input",
            10);

        get_current_client_ =
            helper_node_->create_client<rm_message::srv::GetCurrentChassisControlSource>(
            "/remote_controller/get_current_chassis_control_source");
        get_list_client_ =
            helper_node_->create_client<rm_message::srv::GetChassisControlSourceList>(
            "/remote_controller/get_chassis_control_source_list");
        set_current_client_ =
            helper_node_->create_client<rm_message::srv::SetCurrentChassisControlSource>(
            "/remote_controller/set_current_chassis_control_source");

        executor_.add_node(dut_node_);
        executor_.add_node(helper_node_);

        ASSERT_TRUE(SpinUntil(
            [this]() {
                return remote_pub_->get_subscription_count() > 0 &&
                       get_current_client_->service_is_ready() &&
                       get_list_client_->service_is_ready() &&
                       set_current_client_->service_is_ready();
            },
            2s));
    }

    virtual std::vector<rclcpp::Parameter> GetParameterOverrides()
    {
        return {
            rclcpp::Parameter("remote_controller_topic", "/test/remote_controller/input"),
            rclcpp::Parameter("cmd_vel_topic", "/test/remote_controller/cmd_vel"),
            rclcpp::Parameter("chasis_enable_topic", "/test/remote_controller/chassis_enable"),
            rclcpp::Parameter("arm_enable_topic", "/test/remote_controller/arm_enable"),
            rclcpp::Parameter(
                "bridge_topics",
                std::vector<std::string>{
                    "/test/remote_controller/bridge_a",
                    "/test/remote_controller/bridge_b"}),
            rclcpp::Parameter("watchdog_enabled", false),
        };
    }

    void TearDown() override
    {
        executor_.remove_node(helper_node_);
        executor_.remove_node(dut_node_);

        set_current_client_.reset();
        get_list_client_.reset();
        get_current_client_.reset();
        remote_pub_.reset();
        helper_node_.reset();
        dut_node_.reset();
    }

    bool SpinUntil(
        const std::function<bool()> & predicate,
        std::chrono::milliseconds timeout)
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            executor_.spin_some();
            if (predicate()) {
                return true;
            }
            std::this_thread::sleep_for(10ms);
        }

        executor_.spin_some();
        return predicate();
    }

    template<typename ServiceT>
    std::shared_ptr<typename ServiceT::Response> CallService(
        const typename rclcpp::Client<ServiceT>::SharedPtr & client,
        const std::shared_ptr<typename ServiceT::Request> & request)
    {
        auto future = client->async_send_request(request);
        EXPECT_EQ(
            executor_.spin_until_future_complete(future, 2s),
            rclcpp::FutureReturnCode::SUCCESS);
        return future.get();
    }

    std::string GetCurrentSource()
    {
        auto request =
            std::make_shared<rm_message::srv::GetCurrentChassisControlSource::Request>();
        auto response = CallService<rm_message::srv::GetCurrentChassisControlSource>(
            get_current_client_,
            request);
        return response->source;
    }

    std::vector<std::string> GetSourceList()
    {
        auto request =
            std::make_shared<rm_message::srv::GetChassisControlSourceList::Request>();
        auto response = CallService<rm_message::srv::GetChassisControlSourceList>(
            get_list_client_,
            request);
        return response->sources;
    }

    std::shared_ptr<rm_message::srv::SetCurrentChassisControlSource::Response> SetCurrentSource(
        const std::string & source)
    {
        auto request =
            std::make_shared<rm_message::srv::SetCurrentChassisControlSource::Request>();
        request->source = source;
        return CallService<rm_message::srv::SetCurrentChassisControlSource>(
            set_current_client_,
            request);
    }

    void PublishRemoteControl(const rm_message::msg::RemoteControl & msg)
    {
        remote_pub_->publish(msg);
        executor_.spin_some();
        std::this_thread::sleep_for(20ms);
        executor_.spin_some();
    }

    void PressControlSourceSwitch()
    {
        PressKeyL();
    }

    void PressKeyL()
    {
        auto pressed_msg = MakeNeutralRemoteControl();
        pressed_msg.keyl = 1;
        PublishRemoteControl(pressed_msg);

        auto released_msg = MakeNeutralRemoteControl();
        released_msg.keyl = 0;
        PublishRemoteControl(released_msg);
    }

    void PressKeyR()
    {
        auto pressed_msg = MakeNeutralRemoteControl();
        pressed_msg.keyr = 1;
        PublishRemoteControl(pressed_msg);

        auto released_msg = MakeNeutralRemoteControl();
        released_msg.keyr = 0;
        PublishRemoteControl(released_msg);
    }

    void PressKeyLAndKeyR()
    {
        auto pressed_msg = MakeNeutralRemoteControl();
        pressed_msg.keyl = 1;
        pressed_msg.keyr = 1;
        PublishRemoteControl(pressed_msg);

        auto released_msg = MakeNeutralRemoteControl();
        released_msg.keyl = 0;
        released_msg.keyr = 0;
        PublishRemoteControl(released_msg);
    }

    rclcpp::executors::SingleThreadedExecutor executor_;
    std::shared_ptr<RemoteController> dut_node_;
    rclcpp::Node::SharedPtr helper_node_;
    rclcpp::Publisher<rm_message::msg::RemoteControl>::SharedPtr remote_pub_;
    rclcpp::Client<rm_message::srv::GetCurrentChassisControlSource>::SharedPtr get_current_client_;
    rclcpp::Client<rm_message::srv::GetChassisControlSourceList>::SharedPtr get_list_client_;
    rclcpp::Client<rm_message::srv::SetCurrentChassisControlSource>::SharedPtr set_current_client_;
};

class RemoteControllerSwitchListTest : public RemoteControllerTest
{
protected:
    std::vector<rclcpp::Parameter> GetParameterOverrides() override
    {
        auto parameters = RemoteControllerTest::GetParameterOverrides();
        parameters.emplace_back(
            "control_source_switch_list",
            std::vector<std::string>{
                "KEYBOARD_MOUSE",
                "/test/remote_controller/bridge_b"});
        return parameters;
    }
};

class RemoteControllerMultiSwitchKeysTest : public RemoteControllerTest
{
protected:
    std::vector<rclcpp::Parameter> GetParameterOverrides() override
    {
        auto parameters = RemoteControllerTest::GetParameterOverrides();
        parameters.emplace_back(
            "control_source_switch_keys",
            std::vector<std::string>{"KEYL", "KEYR"});
        return parameters;
    }
};

class RemoteControllerDuplicateSwitchKeysTest : public RemoteControllerTest
{
protected:
    std::vector<rclcpp::Parameter> GetParameterOverrides() override
    {
        auto parameters = RemoteControllerTest::GetParameterOverrides();
        parameters.emplace_back(
            "control_source_switch_keys",
            std::vector<std::string>{"KEYL", "KEYL", "KEYR"});
        return parameters;
    }
};

class RemoteControllerLegacySwitchKeyTest : public RemoteControllerTest
{
protected:
    std::vector<rclcpp::Parameter> GetParameterOverrides() override
    {
        auto parameters = RemoteControllerTest::GetParameterOverrides();
        parameters.emplace_back("control_source_switch_key", "KEYR");
        return parameters;
    }
};

class RemoteControllerSwitchKeysPriorityTest : public RemoteControllerTest
{
protected:
    std::vector<rclcpp::Parameter> GetParameterOverrides() override
    {
        auto parameters = RemoteControllerTest::GetParameterOverrides();
        parameters.emplace_back("control_source_switch_key", "KEYR");
        parameters.emplace_back(
            "control_source_switch_keys",
            std::vector<std::string>{"KEYL"});
        return parameters;
    }
};

class RemoteControllerParamValidationTest : public ::testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        if (!rclcpp::ok()) {
            int argc = 0;
            char ** argv = nullptr;
            rclcpp::init(argc, argv);
        }
    }

    static void TearDownTestSuite()
    {
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
    }
};

class RemoteControllerWatchdogTest : public ::testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        if (!rclcpp::ok()) {
            int argc = 0;
            char ** argv = nullptr;
            rclcpp::init(argc, argv);
        }
    }

    static void TearDownTestSuite()
    {
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
    }

    void SetUp() override
    {
        const std::vector<rclcpp::Parameter> parameters = {
            rclcpp::Parameter("remote_controller_topic", "/test/remote_controller/watchdog/input"),
            rclcpp::Parameter("cmd_vel_topic", "/test/remote_controller/watchdog/cmd_vel"),
            rclcpp::Parameter(
                "chasis_enable_topic",
                "/test/remote_controller/watchdog/chassis_enable"),
            rclcpp::Parameter("arm_enable_topic", "/test/remote_controller/watchdog/arm_enable"),
            rclcpp::Parameter(
                "bridge_topics",
                std::vector<std::string>{"/test/remote_controller/watchdog/bridge_a"}),
            rclcpp::Parameter("watchdog_enabled", true),
            rclcpp::Parameter("watchdog_timeout", 0.2),
        };

        rclcpp::NodeOptions options;
        options.use_global_arguments(false);
        options.parameter_overrides(parameters);

        dut_node_ = std::make_shared<RemoteController>(options);
        helper_node_ = std::make_shared<rclcpp::Node>("remote_controller_watchdog_test_helper");

        bridge_pub_ = helper_node_->create_publisher<geometry_msgs::msg::TwistStamped>(
            "/test/remote_controller/watchdog/bridge_a",
            10);
        chassis_enable_sub_ = helper_node_->create_subscription<std_msgs::msg::Bool>(
            "/test/remote_controller/watchdog/chassis_enable",
            10,
            [this](const std_msgs::msg::Bool::SharedPtr msg) {
                if (!msg->data) {
                    chassis_disable_received_ = true;
                }
            });
        set_current_client_ =
            helper_node_->create_client<rm_message::srv::SetCurrentChassisControlSource>(
            "/remote_controller/set_current_chassis_control_source");

        executor_.add_node(dut_node_);
        executor_.add_node(helper_node_);

        ASSERT_TRUE(SpinUntil(
            [this]() {
                return bridge_pub_->get_subscription_count() > 0 &&
                       set_current_client_->service_is_ready();
            },
            2s));
    }

    void TearDown() override
    {
        executor_.remove_node(helper_node_);
        executor_.remove_node(dut_node_);

        set_current_client_.reset();
        chassis_enable_sub_.reset();
        bridge_pub_.reset();
        helper_node_.reset();
        dut_node_.reset();
        chassis_disable_received_ = false;
    }

    bool SpinUntil(
        const std::function<bool()> & predicate,
        std::chrono::milliseconds timeout)
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            executor_.spin_some();
            if (predicate()) {
                return true;
            }
            std::this_thread::sleep_for(10ms);
        }

        executor_.spin_some();
        return predicate();
    }

    void SpinFor(std::chrono::milliseconds duration)
    {
        const auto deadline = std::chrono::steady_clock::now() + duration;
        while (std::chrono::steady_clock::now() < deadline) {
            executor_.spin_some();
            std::this_thread::sleep_for(10ms);
        }
        executor_.spin_some();
    }

    std::shared_ptr<rm_message::srv::SetCurrentChassisControlSource::Response> SetCurrentSource(
        const std::string & source)
    {
        auto request =
            std::make_shared<rm_message::srv::SetCurrentChassisControlSource::Request>();
        request->source = source;

        auto future = set_current_client_->async_send_request(request);
        EXPECT_EQ(
            executor_.spin_until_future_complete(future, 2s),
            rclcpp::FutureReturnCode::SUCCESS);
        return future.get();
    }

    void PublishBridgeCommand()
    {
        geometry_msgs::msg::TwistStamped msg;
        msg.header.stamp = helper_node_->now();
        msg.header.frame_id = "base_link";
        msg.twist.linear.x = 0.1;
        bridge_pub_->publish(msg);
        SpinFor(40ms);
    }

    rclcpp::executors::SingleThreadedExecutor executor_;
    std::shared_ptr<RemoteController> dut_node_;
    rclcpp::Node::SharedPtr helper_node_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr bridge_pub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr chassis_enable_sub_;
    rclcpp::Client<rm_message::srv::SetCurrentChassisControlSource>::SharedPtr set_current_client_;
    bool chassis_disable_received_ = false;
};

class DockRemoteTest : public RemoteControllerTest
{
    std::vector<rclcpp::Parameter> GetParameterOverrides() override
    {
        auto params = RemoteControllerTest::GetParameterOverrides();
        params.emplace_back("dock_enabled", true);
        params.emplace_back("dock_motor_ready", true);
        params.emplace_back("gimbal_motor_ready", true);
        return params;
    }
};

class HoldRemoteTest : public RemoteControllerTest
{
    std::vector<rclcpp::Parameter> GetParameterOverrides() override
    {
        auto params = RemoteControllerTest::GetParameterOverrides();
        for (auto name : {"dock_enabled", "dock_motor_ready", "gimbal_motor_ready", "chassis_imu_hold", "inhibit_middle_chassis", "yaw_follow.enabled"})
            params.emplace_back(name, true);
        params.emplace_back("yaw_follow.direction", -1.);
        params.emplace_back("yaw_follow.center", -.14744);
        return params;
    }
};

TEST(YawFollow, RateFeedbackLimitsAndStaleStop)
{
    struct Config {
        bool independent_rate_limit = false;
        double timeout = .15, center = 0, direction = 1, deadband = .03, position_kp = 1;
        double speed_kp = .2, max_rate = .5, max_accel = 1, position_kd = 0;
    } cfg;
    YawFollow f;
    double out = 99;
    ASSERT_FALSE(f.update(cfg, 1, 1, out));
    EXPECT_EQ(out, 0);
    auto tick = [&](double t, double yaw, double rate) {
        f.yaw = yaw;
        f.rate = rate;
        f.yaw_time = f.rate_time = t;
        return f.update(cfg, t, 1, out);
    };
    ASSERT_TRUE(tick(1, -4, 0));
    EXPECT_EQ(out, 0);
    ASSERT_TRUE(tick(1.1, -4, 0));
    EXPECT_NEAR(out, -.1, 1e-8);
    for (int i = 2; i <= 8; ++i) ASSERT_TRUE(tick(1 + i * .1, -4, 0));
    EXPECT_EQ(out, -.5);
    EXPECT_FALSE(f.update(cfg, 2, 1, out));
    EXPECT_EQ(out, 0);
    ASSERT_TRUE(tick(3, .01, 0));
    ASSERT_TRUE(tick(3.1, .01, 0));
    EXPECT_EQ(out, 0);
    ASSERT_TRUE(tick(3.2, .08, 0));
    EXPECT_NEAR(out, .06, 1e-8);
    ASSERT_TRUE(tick(3.3, .08, .1));
    EXPECT_NEAR(out, .04, 1e-8);
    cfg.timeout = .06;
    EXPECT_FALSE(tick(3.4, .08, .1));
    ASSERT_TRUE(tick(3.41, .08, .1));
    EXPECT_FALSE(tick(3.42, NAN, 0));
    EXPECT_EQ(out, 0);
}

TEST(YawFollow, DerivativeDampsApproachAndRejectsInvalidSamples)
{
    struct Config {
        bool independent_rate_limit = false;
        double timeout = .15, center = 0, direction = -1, deadband = 0, position_kp = 1;
        double position_kd = .3, speed_kp = 0, max_rate = 1, max_accel = 10;
    } cfg;
    YawFollow f;
    f.yaw = -.4;
    f.relative_rate = 1;
    f.yaw_time = f.rate_time = 1;
    double out = 0;
    ASSERT_TRUE(f.update(cfg, 1, 1, out));
    EXPECT_EQ(out, 0);
    f.yaw_time = f.rate_time = 1.05;
    ASSERT_TRUE(f.update(cfg, 1.05, 1, out));
    EXPECT_NEAR(out, .4 - .3 * .05 / .07, 1e-8);
    const double old = out;
    ASSERT_TRUE(f.update(cfg, 1.06, 1, out));
    EXPECT_EQ(out, old);
    cfg.position_kd = 0;
    ASSERT_TRUE(f.update(cfg, 1.1, 1, out));
    EXPECT_EQ(out, .4);
    f.relative_rate = NAN;
    EXPECT_FALSE(f.update(cfg, 1.11, 1, out));
    EXPECT_EQ(out, 0);
}

TEST(YawFollow, IndependentFollowLimitPreservesManualScaleAndZeroInhibit)
{
    remote_controller::Params params;
    auto &cfg = params.yaw_follow;
    cfg.position_kp = 6;
    cfg.position_kd = 0;
    cfg.speed_kp = .2;
    cfg.max_rate = 4;
    cfg.max_accel = 5;
    cfg.direction = 1;
    cfg.center = 0;
    cfg.timeout = .15;
    for (bool independent : {false, true}) {
        cfg.independent_rate_limit = independent;
        YawFollow f;
        f.yaw = -1;
        double out = 0;
        for (int i = 0; i <= 20; ++i) {
            f.yaw_time = f.rate_time = 1 + .05 * i;
            ASSERT_TRUE(f.update(cfg, f.yaw_time, 1, out));
        }
        EXPECT_DOUBLE_EQ(out, independent ? -4. : -1.);
        EXPECT_FALSE(f.update(cfg, 2.01, 0, out));
        EXPECT_EQ(out, 0);
    }
}

TEST_F(HoldRemoteTest, MiddleOnlyFollowAndPresetEdges)
{
    using Bool = std_msgs::msg::Bool;
    using State = rm_diagnostics::msg::DiagnosticArray;
    using Odom = nav_msgs::msg::Odometry;
    int toggles = 0, chassis = -1;
    using Twist = geometry_msgs::msg::TwistStamped;
    Twist velocity;
    auto vel = helper_node_->create_subscription<Twist>("/test/remote_controller/cmd_vel", 1,
        [&](const Twist & m) { velocity = m; });
    auto toggle = helper_node_->create_subscription<Bool>("/gimbal_controller/toggle_pid", 1,
        [&](const Bool & m) { if (m.data) ++toggles; });
    auto gate = helper_node_->create_subscription<Bool>("/test/remote_controller/chassis_enable", 1,
        [&](const Bool & m) { chassis = m.data; });
    auto state = helper_node_->create_publisher<State>("/gimbal_controller/diagnostics", 1);
    auto odom = helper_node_->create_publisher<Odom>("/mcknum_controller/odometry", 1);
    ASSERT_TRUE(SpinUntil([&] { return vel->get_publisher_count() && toggle->get_publisher_count() && gate->get_publisher_count() &&
        state->get_subscription_count() && odom->get_subscription_count(); }, 2s));
    auto msg = MakeNeutralRemoteControl();
    auto send = [&](int cut, int key, int stop, int expected) {
        chassis = -1;
        msg.cut = cut;
        msg.keyl = key;
        msg.stop = stop;
        remote_pub_->publish(msg);
        return SpinUntil([&] { return chassis == expected; }, 300ms);
    };
    ASSERT_TRUE(send(2, 0, 1, 1));
    ASSERT_TRUE(send(1, 0, 0, 0));
    ASSERT_TRUE(send(1, 1, 1, 0));
    ASSERT_TRUE(send(1, 0, 1, 0));
    EXPECT_EQ(toggles, 1);
    State diag;
    diag.status.resize(2);
    diag.status[0].name = "gimbal_controller";
    diag.status[1].name = "gimbal_controller/yaw_joint";
    for (auto k : {"follow_ready", "imu_active", "imu_healthy", "motor_enabled",
                   "unlocked", "input_timeout", "gimbal_state", "state_velocity", "state_position"}) {
        auto &v = diag.status[std::string(k).find("state_") == 0].values.emplace_back();
        v.key = k;
        v.float_value = v.key == "gimbal_state" ? 5 : v.key == "input_timeout" ? 0 : 1;
    }
    Odom feedback;
    feedback.child_frame_id = "base_link";
    diag.header.stamp = feedback.header.stamp = helper_node_->now();
    state->publish(diag);
    odom->publish(feedback);
    SpinUntil([] { return false; }, 25ms);
    msg.chanal0 = msg.chanal2 = msg.chanal3 = 1684;
    ASSERT_TRUE(send(1, 1, 0, 1));
    ASSERT_TRUE(send(1, 1, 0, 1));
    EXPECT_GT(velocity.twist.linear.x, 0);
    EXPECT_LT(velocity.twist.linear.y, 0);
    EXPECT_LT(velocity.twist.angular.z, 0);
    ASSERT_TRUE(send(1, 0, 0, 1));
    ASSERT_TRUE(send(1, 1, 0, 0));
    EXPECT_EQ(velocity.twist.linear.x, 0);
    EXPECT_EQ(velocity.twist.linear.y, 0);
    EXPECT_EQ(velocity.twist.angular.z, 0);
    ASSERT_TRUE(send(0, 0, 0, 0));
    ASSERT_TRUE(send(1, 1, 1, 0));
    EXPECT_EQ(toggles, 1);
    EXPECT_TRUE(dut_node_->set_parameter(rclcpp::Parameter("yaw_follow.position_kp", 1.2)).successful);
    EXPECT_TRUE(dut_node_->set_parameter(rclcpp::Parameter("yaw_follow.timeout", .12)).successful);
    EXPECT_FALSE(dut_node_->set_parameter(rclcpp::Parameter("yaw_follow.timeout", .21)).successful);
    EXPECT_TRUE(dut_node_->set_parameter(rclcpp::Parameter("yaw_follow.position_kd", .4)).successful);
    EXPECT_TRUE(dut_node_->set_parameter(rclcpp::Parameter("yaw_follow.max_rate", 4.)).successful);
    EXPECT_FALSE(dut_node_->set_parameter(rclcpp::Parameter("yaw_follow.max_rate", 4.01)).successful);
    EXPECT_FALSE(dut_node_->set_parameter(rclcpp::Parameter("yaw_follow.max_rate", -1.)).successful);
}

TEST_F(HoldRemoteTest, InhibitMiddleDriveAndResumeCutTwo)
{
    using Bool = std_msgs::msg::Bool;
    using Twist = geometry_msgs::msg::TwistStamped;
    int chassis = -1;
    double x = -1, y = -1, yaw = -1;
    auto gate = helper_node_->create_subscription<Bool>(
        "/test/remote_controller/chassis_enable", 1, [&](const Bool & m) { chassis = m.data; });
    auto vel = helper_node_->create_subscription<Twist>(
        "/test/remote_controller/cmd_vel", 1, [&](const Twist & m) {
            x = m.twist.linear.x;
            y = m.twist.linear.y;
            yaw = m.twist.angular.z;
        });
    ASSERT_TRUE(SpinUntil([&] { return gate->get_publisher_count() && vel->get_publisher_count(); }, 2s));
    auto msg = MakeNeutralRemoteControl();
    msg.chanal0 = msg.chanal2 = msg.chanal3 = 1684;
    msg.cut = 1;
    remote_pub_->publish(msg);
    ASSERT_TRUE(SpinUntil([&] { return chassis == 0 && x == 0 && y == 0 && yaw == 0; }, 1s));
    msg.cut = 2;
    remote_pub_->publish(msg);
    ASSERT_TRUE(SpinUntil([&] { return chassis == 1 && yaw > 0; }, 1s));
    msg.cut = 1;
    remote_pub_->publish(msg);
    ASSERT_TRUE(SpinUntil([&] { return chassis == 0 && x == 0 && y == 0 && yaw == 0; }, 1s));
}

TEST_F(HoldRemoteTest, MiddleHoldOverridesKeyrSemiAndDock)
{
    using Bool = std_msgs::msg::Bool;
    int master=-1, dock=-1, gimbal=-1, request=-1;
    double yaw = 0, pitch = 0;
    auto stick = helper_node_->create_subscription<geometry_msgs::msg::Twist>(
        "/gimbal_controller/hold_input", 1, [&](const geometry_msgs::msg::Twist & m) {
            yaw = m.angular.z;
            pitch = m.angular.y;
        });
    auto a = helper_node_->create_subscription<Bool>("/test/remote_controller/arm_enable", 1,
        [&](const Bool & m) { master=m.data; });
    auto d = helper_node_->create_subscription<Bool>("/enable_dock", 1,
        [&](const Bool & m) { dock=m.data; });
    auto g = helper_node_->create_subscription<Bool>("/enable_gimbal", 1,
        [&](const Bool & m) { gimbal=m.data; });
    auto r = helper_node_->create_subscription<std_msgs::msg::UInt8>("/gimbal_controller/request", 1,
        [&](const std_msgs::msg::UInt8 & m) { request=m.data; });
    ASSERT_TRUE(SpinUntil([&] { return a->get_publisher_count() && d->get_publisher_count() &&
        g->get_publisher_count() && r->get_publisher_count(); }, 2s));
    auto msg = MakeNeutralRemoteControl();
    ASSERT_TRUE(SpinUntil([&] { return stick->get_publisher_count() > 0; }, 2s));
    msg.cut=1;
    msg.chanal0=1684;
    msg.chanal1=1354;
    remote_pub_->publish(msg);
    ASSERT_TRUE(SpinUntil([&] { return master==1 && dock==0 && gimbal==1 && request==1 && yaw==-1 && pitch==.5; }, 1s));
    int mode = -1;
    auto modes = helper_node_->create_subscription<std_msgs::msg::UInt8>("/dock_controller/mode", 1,
        [&](const std_msgs::msg::UInt8 & m) { mode = m.data; });
    ASSERT_TRUE(SpinUntil([&] { return modes->get_publisher_count() > 0; }, 2s));
    auto check = [&](int cut, int key, int expected) {
        mode = master = dock = gimbal = request = -1;
        msg.cut = cut;
        msg.keyr = key;
        remote_pub_->publish(msg);
        return SpinUntil([&] { return mode == expected && master == 1 &&
            dock == (cut == 2) && gimbal == 1 && request == cut; }, 1s);
    };
    ASSERT_TRUE(check(1, 1, 0));
    for (int depth : {1, 2}) {
        for (int i = 0; i < depth; ++i) {
            ASSERT_TRUE(check(2, 0, i));
            ASSERT_TRUE(check(2, 1, i + 1));
        }
        ASSERT_TRUE(check(1, 1, 0));
    }
}

TEST_F(DockRemoteTest, KeyrRoutesStickAndPreservesMaster)
{
    using Bool = std_msgs::msg::Bool;
    using Input = std_msgs::msg::Float64;
    int mode = -1, advances = 0;
    auto msub = helper_node_->create_subscription<std_msgs::msg::UInt8>("/dock_controller/mode", 1,
        [&](const std_msgs::msg::UInt8 & m) { mode = m.data; });
    auto bsub = helper_node_->create_subscription<std_msgs::msg::UInt32>("/dock_controller/advance", 1,
        [&](const std_msgs::msg::UInt32 & m) { advances = m.data; });
    int dock = -1, chassis = -1, master = -1;
    int gimbal = -1;
    double yaw = 0, pitch = 0;
    auto gate = helper_node_->create_subscription<Bool>("/enable_gimbal", 1,
        [&](const Bool & m) { gimbal = m.data; });
    auto stick = helper_node_->create_subscription<geometry_msgs::msg::Twist>("/gimbal_controller/input", 1,
        [&](const geometry_msgs::msg::Twist & m) { yaw = m.angular.z; pitch = m.angular.y; });
    double input = -2;
    auto d = helper_node_->create_subscription<Bool>("/enable_dock", 1,
        [&](const Bool & m) { dock = m.data; });
    auto c = helper_node_->create_subscription<Bool>("/test/remote_controller/chassis_enable", 1,
        [&](const Bool & m) { chassis = m.data; });
    auto a = helper_node_->create_subscription<Bool>("/test/remote_controller/arm_enable", 1,
        [&](const Bool & m) { master = m.data; });
    auto j = helper_node_->create_subscription<Input>("/dock_controller/input", 1,
        [&](const Input & m) { input = m.data; });
    ASSERT_TRUE(SpinUntil([&] { return msub->get_publisher_count() && bsub->get_publisher_count() && d->get_publisher_count() && c->get_publisher_count()
        && a->get_publisher_count() && j->get_publisher_count() && gate->get_publisher_count() && stick->get_publisher_count(); }, 2s));
    auto msg = MakeNeutralRemoteControl();
    msg.cut = 1;
    msg.keyr = 1;
    msg.chanal2 = 1684;
    remote_pub_->publish(msg);
    ASSERT_TRUE(SpinUntil([&] { return gimbal == 0 && dock == 0 && chassis == 0 && master == 0 && mode == 1 && input == -2; }, 1s));
    msg.cut = 2;
    remote_pub_->publish(msg);
    ASSERT_TRUE(SpinUntil([&] { return dock == 1 && mode == 1; }, 1s));
    msg.keyr = 0;
    msg.keyb = 1;
    remote_pub_->publish(msg);
    ASSERT_TRUE(SpinUntil([&] { return advances == 1; }, 1s));
    remote_pub_->publish(msg);
    msg.keyr = 1;
    remote_pub_->publish(msg);
    ASSERT_TRUE(SpinUntil([&] { return mode == 2; }, 1s));
    EXPECT_EQ(advances, 1);
    msg.keyb = 0;
    ASSERT_TRUE(SpinUntil([&] { return dock == 1 && chassis == 0 && master == 1 && input == 1; }, 1s));
    msg.chanal0 = 1684;
    msg.chanal1 = 1354;
    remote_pub_->publish(msg);
    ASSERT_TRUE(SpinUntil([&] { return gimbal == 1 && yaw == -1 && pitch == 0.5; }, 1s));
    msg.chanal0 = msg.chanal1 = 1024;
    msg.chanal2 = 1024;
    remote_pub_->publish(msg);
    ASSERT_TRUE(SpinUntil([&] { return input == 0; }, 1s));
    msg.keyr = 0;
    remote_pub_->publish(msg);
    ASSERT_TRUE(SpinUntil([&] { return yaw == 0 && pitch == 0; }, 1s));
    msg.keyr = 1;
    msg.chanal0 = msg.chanal2 = 1684;
    remote_pub_->publish(msg);
    ASSERT_TRUE(SpinUntil([&] { return gimbal == 1 && dock == 1 && chassis == 1 && master == 1; }, 1s));
    msg.cut = 1;
    remote_pub_->publish(msg);
    ASSERT_TRUE(SpinUntil([&] { return gimbal == 0 && dock == 0 && master == 0; }, 1s));
    EXPECT_EQ(yaw, 0);
    EXPECT_EQ(input, 0);
}

TEST_F(RemoteControllerTest, ExposesInitialControlSourceAndSourceList)
{
    const std::vector<std::string> expected_sources = {
        "REMOTE_CHANNEL",
        "KEYBOARD_MOUSE",
        "/test/remote_controller/bridge_a",
        "/test/remote_controller/bridge_b",
    };

    EXPECT_EQ(GetCurrentSource(), "REMOTE_CHANNEL");
    EXPECT_EQ(GetSourceList(), expected_sources);
}

TEST_F(RemoteControllerTest, SetsCurrentControlSourceViaService)
{
    auto response = SetCurrentSource("/test/remote_controller/bridge_b");

    ASSERT_TRUE(response->success);
    EXPECT_EQ(response->current_source, "/test/remote_controller/bridge_b");
    EXPECT_EQ(response->message, "Current control source: /test/remote_controller/bridge_b");
    EXPECT_EQ(GetCurrentSource(), "/test/remote_controller/bridge_b");
}

TEST_F(RemoteControllerTest, RejectsUnknownControlSourceViaService)
{
    auto response = SetCurrentSource("/test/remote_controller/missing");

    EXPECT_FALSE(response->success);
    EXPECT_EQ(response->current_source, "REMOTE_CHANNEL");
    EXPECT_EQ(response->message, "Unknown control source: /test/remote_controller/missing");
    EXPECT_EQ(GetCurrentSource(), "REMOTE_CHANNEL");
}

TEST_F(RemoteControllerTest, CyclesControlSourcesWithSwitchButton)
{
    const std::vector<std::string> expected_sources = {
        "KEYBOARD_MOUSE",
        "/test/remote_controller/bridge_a",
        "/test/remote_controller/bridge_b",
        "REMOTE_CHANNEL",
    };

    for (const auto & expected_source : expected_sources) {
        PressControlSourceSwitch();
        ASSERT_TRUE(SpinUntil([this, &expected_source]() { return GetCurrentSource() == expected_source; }, 2s));
    }
}

TEST_F(RemoteControllerMultiSwitchKeysTest, CyclesControlSourcesWithMultipleSwitchKeys)
{
    PressKeyL();
    ASSERT_TRUE(SpinUntil([this]() { return GetCurrentSource() == "KEYBOARD_MOUSE"; }, 2s));

    PressKeyR();
    ASSERT_TRUE(SpinUntil(
        [this]() { return GetCurrentSource() == "/test/remote_controller/bridge_a"; },
        2s));
}

TEST_F(RemoteControllerDuplicateSwitchKeysTest, DeduplicatesSwitchKeys)
{
    PressKeyL();
    ASSERT_TRUE(SpinUntil([this]() { return GetCurrentSource() == "KEYBOARD_MOUSE"; }, 2s));
}

TEST_F(RemoteControllerMultiSwitchKeysTest, SimultaneousSwitchKeyEdgesCycleOnlyOnce)
{
    PressKeyLAndKeyR();
    ASSERT_TRUE(SpinUntil([this]() { return GetCurrentSource() == "KEYBOARD_MOUSE"; }, 2s));
}

TEST_F(RemoteControllerLegacySwitchKeyTest, UsesLegacySwitchKeyWhenPluralKeyIsNotConfigured)
{
    PressKeyL();
    EXPECT_EQ(GetCurrentSource(), "REMOTE_CHANNEL");

    PressKeyR();
    ASSERT_TRUE(SpinUntil([this]() { return GetCurrentSource() == "KEYBOARD_MOUSE"; }, 2s));
}

TEST_F(RemoteControllerSwitchKeysPriorityTest, PluralSwitchKeysOverrideLegacySwitchKey)
{
    PressKeyR();
    EXPECT_EQ(GetCurrentSource(), "REMOTE_CHANNEL");

    PressKeyL();
    ASSERT_TRUE(SpinUntil([this]() { return GetCurrentSource() == "KEYBOARD_MOUSE"; }, 2s));
}

TEST_F(RemoteControllerSwitchListTest, CyclesOnlyAllowedSourcesWithSwitchButton)
{
    const std::vector<std::string> expected_sources = {
        "KEYBOARD_MOUSE",
        "/test/remote_controller/bridge_b",
        "KEYBOARD_MOUSE",
    };

    EXPECT_EQ(GetCurrentSource(), "REMOTE_CHANNEL");

    for (const auto & expected_source : expected_sources) {
        PressControlSourceSwitch();
        ASSERT_TRUE(SpinUntil([this, &expected_source]() { return GetCurrentSource() == expected_source; }, 2s));
    }
}

TEST_F(RemoteControllerSwitchListTest, ServiceCanSelectSourceSkippedBySwitchButton)
{
    auto response = SetCurrentSource("/test/remote_controller/bridge_a");

    ASSERT_TRUE(response->success);
    EXPECT_EQ(GetCurrentSource(), "/test/remote_controller/bridge_a");

    PressControlSourceSwitch();
    ASSERT_TRUE(SpinUntil(
        [this]() { return GetCurrentSource() == "/test/remote_controller/bridge_b"; },
        2s));
}

TEST_F(RemoteControllerParamValidationTest, RejectsDuplicateBridgeTopics)
{
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    options.parameter_overrides({
        rclcpp::Parameter("bridge_topics", std::vector<std::string>{"/test/bridge", "/test/bridge"}),
        rclcpp::Parameter("watchdog_enabled", false),
    });

    EXPECT_THROW(
        {
            auto node = std::make_shared<RemoteController>(options);
            (void)node;
        },
        std::exception);
}

TEST_F(RemoteControllerParamValidationTest, RejectsEmptyBridgeTopic)
{
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    options.parameter_overrides({
        rclcpp::Parameter("bridge_topics", std::vector<std::string>{""}),
        rclcpp::Parameter("watchdog_enabled", false),
    });

    EXPECT_THROW(
        {
            auto node = std::make_shared<RemoteController>(options);
            (void)node;
        },
        std::exception);
}

TEST_F(RemoteControllerParamValidationTest, RejectsUnknownControlSourceSwitchEntry)
{
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    options.parameter_overrides({
        rclcpp::Parameter(
            "bridge_topics",
            std::vector<std::string>{"/test/bridge"}),
        rclcpp::Parameter(
            "control_source_switch_list",
            std::vector<std::string>{"/test/missing"}),
        rclcpp::Parameter("watchdog_enabled", false),
    });

    EXPECT_THROW(
        {
            auto node = std::make_shared<RemoteController>(options);
            (void)node;
        },
        std::exception);
}

TEST_F(RemoteControllerParamValidationTest, RejectsDuplicateControlSourceSwitchEntry)
{
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    options.parameter_overrides({
        rclcpp::Parameter(
            "control_source_switch_list",
            std::vector<std::string>{"KEYBOARD_MOUSE", "KEYBOARD_MOUSE"}),
        rclcpp::Parameter("watchdog_enabled", false),
    });

    EXPECT_THROW(
        {
            auto node = std::make_shared<RemoteController>(options);
            (void)node;
        },
        std::exception);
}

TEST_F(RemoteControllerParamValidationTest, RejectsEmptyControlSourceSwitchEntry)
{
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    options.parameter_overrides({
        rclcpp::Parameter(
            "control_source_switch_list",
            std::vector<std::string>{""}),
        rclcpp::Parameter("watchdog_enabled", false),
    });

    EXPECT_THROW(
        {
            auto node = std::make_shared<RemoteController>(options);
            (void)node;
        },
        std::exception);
}

TEST_F(RemoteControllerParamValidationTest, RejectsEmptyControlSourceSwitchKeys)
{
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    options.parameter_overrides({
        rclcpp::Parameter(
            "control_source_switch_keys",
            std::vector<std::string>{}),
        rclcpp::Parameter("watchdog_enabled", false),
    });

    EXPECT_THROW(
        {
            auto node = std::make_shared<RemoteController>(options);
            (void)node;
        },
        std::exception);
}

TEST_F(RemoteControllerWatchdogTest, BridgeTrafficKeepsWatchdogAliveUntilBridgeStops)
{
    auto response = SetCurrentSource("/test/remote_controller/watchdog/bridge_a");
    ASSERT_TRUE(response->success);

    for (size_t i = 0; i < 8; ++i) {
        PublishBridgeCommand();
    }
    EXPECT_FALSE(chassis_disable_received_);

    SpinFor(300ms);
    EXPECT_TRUE(chassis_disable_received_);
}

TEST_F(RemoteControllerTest, ChassisYawFollowsRightStickChannel)
{
    using Twist = geometry_msgs::msg::TwistStamped;
    double yaw = 0;
    auto sub = helper_node_->create_subscription<Twist>(
        "/test/remote_controller/cmd_vel", 1,
        [&](const Twist & msg) { yaw = msg.twist.angular.z; });
    ASSERT_TRUE(SpinUntil([&] { return sub->get_publisher_count() > 0; }, 2s));
    auto msg = MakeNeutralRemoteControl();
    msg.cut = 2;
    msg.chanal0 = 1684;
    remote_pub_->publish(msg);
    ASSERT_TRUE(SpinUntil([&] { return yaw > 0; }, 1s));
    msg.chanal0 = 1024;
    remote_pub_->publish(msg);
    ASSERT_TRUE(SpinUntil([&] { return yaw == 0; }, 1s));
    msg.chanal0 = 364;
    remote_pub_->publish(msg);
    EXPECT_TRUE(SpinUntil([&] { return yaw < 0; }, 1s));
}

}  // namespace
}  // namespace RM_REMOTE_CONTROLLER
