// Copyright 2017 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <ostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/create_subscription.hpp"
#include "rclcpp/event_handler.hpp"
#include "rclcpp/exceptions.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/intra_process_setting.hpp"
#include "rclcpp/message_info.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/publisher_options.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rclcpp/subscription_base.hpp"
#include "rclcpp/subscription_options.hpp"
#include "rclcpp/utilities.hpp"

#include "../mocking_utils/patch.hpp"
#include "../utils/rclcpp_gtest_macros.hpp"

#include "test_msgs/msg/empty.hpp"
#include "test_msgs/msg/basic_types.hpp"

using namespace std::chrono_literals;

class TestSubscription : public ::testing::Test
{
public:
  void on_message([[maybe_unused]] test_msgs::msg::Empty::ConstSharedPtr msg)
  {
    // This function is intentionally left empty.
  }

protected:
  static void SetUpTestCase()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestCase()
  {
    rclcpp::shutdown();
  }

  void initialize(const rclcpp::NodeOptions & node_options = rclcpp::NodeOptions())
  {
    node_ = std::make_shared<rclcpp::Node>("test_subscription", "/ns", node_options);
  }

  rclcpp::Node::SharedPtr node_;
};

/*
   Testing subscription construction and destruction.
 */
TEST_F(TestSubscription, construction_and_destruction) {
  initialize();
  using test_msgs::msg::Empty;
  auto callback = []([[maybe_unused]] Empty::ConstSharedPtr msg) {
    // This function is intentionally left empty.
    };
  {
    constexpr size_t depth = 10u;
    auto sub = node_->create_subscription<Empty>("topic", depth, callback);

    EXPECT_NE(nullptr, sub->get_subscription_handle());
    // Converting to base class was necessary for the compiler to choose the const version of
    // get_subscription_handle()
    const rclcpp::SubscriptionBase * const_sub = sub.get();
    EXPECT_NE(nullptr, const_sub->get_subscription_handle());
    EXPECT_TRUE(sub->use_take_shared_method());

    EXPECT_NE(nullptr, sub->get_message_type_support_handle().typesupport_identifier);
    EXPECT_NE(nullptr, sub->get_message_type_support_handle().data);
    EXPECT_EQ(depth, sub->get_actual_qos().get_rmw_qos_profile().depth);
  }

  {
    ASSERT_THROW(
    {
      auto sub = node_->create_subscription<Empty>("invalid_topic?", 10, callback);
    }, rclcpp::exceptions::InvalidTopicNameError);
  }
}

/*
   Testing subscription creation signatures.
 */
TEST_F(TestSubscription, various_creation_signatures) {
  initialize();
  using test_msgs::msg::Empty;
  auto cb = [](test_msgs::msg::Empty::ConstSharedPtr) {};
  {
    auto sub = node_->create_subscription<Empty>("topic", 1, cb);
    (void)sub;
  }
  {
    auto sub = node_->create_subscription<Empty>("topic", rclcpp::QoS(1), cb);
    (void)sub;
  }
  {
    auto sub =
      node_->create_subscription<Empty>("topic", rclcpp::QoS(rclcpp::KeepLast(1)), cb);
    (void)sub;
  }
  {
    auto sub =
      node_->create_subscription<Empty>("topic", rclcpp::QoS(rclcpp::KeepAll()), cb);
    (void)sub;
  }
  {
    auto sub = node_->create_subscription<Empty>(
      "topic", 42, cb, rclcpp::SubscriptionOptions());
    (void)sub;
  }
  {
    auto sub = rclcpp::create_subscription<Empty>(
      node_, "topic", 42, cb, rclcpp::SubscriptionOptions());
    (void)sub;
  }
  {
    rclcpp::SubscriptionOptionsWithAllocator<std::allocator<void>> options;
    options.allocator = std::make_shared<std::allocator<void>>();
    EXPECT_NE(nullptr, options.get_allocator());
    auto sub = rclcpp::create_subscription<Empty>(
      node_, "topic", 42, cb, options);
    (void)sub;
  }
  {
    rclcpp::SubscriptionOptionsBase options_base;
    rclcpp::SubscriptionOptionsWithAllocator<std::allocator<void>> options(options_base);
    auto sub = rclcpp::create_subscription<Empty>(
      node_, "topic", 42, cb, options);
    (void)sub;
  }
}

class SubscriptionClass final
{
public:
  void custom_create_subscription()
  {
    auto node = std::make_shared<rclcpp::Node>("test_subscription_member_callback", "/ns");
    auto callback = std::bind(&SubscriptionClass::on_message, this, std::placeholders::_1);
    auto sub = node->create_subscription<test_msgs::msg::Empty>("topic", 10, callback);
  }

private:
  void on_message([[maybe_unused]] test_msgs::msg::Empty::ConstSharedPtr msg)
  {
    // This function is intentionally left empty.
  }
};

class SubscriptionClassNodeInheritance final : public rclcpp::Node
{
public:
  SubscriptionClassNodeInheritance()
  : Node("subscription_class_node_inheritance")
  {
  }

  void custom_create_subscription()
  {
    auto callback = std::bind(
      &SubscriptionClassNodeInheritance::on_message, this, std::placeholders::_1);
    auto sub = this->create_subscription<test_msgs::msg::Empty>("topic", 10, callback);
  }

private:
  void on_message([[maybe_unused]] test_msgs::msg::Empty::ConstSharedPtr msg)
  {
    // This function is intentionally left empty.
  }
};

/*
   Testing subscriptions using std::bind.
 */
TEST_F(TestSubscription, callback_bind) {
  initialize();
  {
    // Member callback for plain class
    SubscriptionClass subscription_object;
    subscription_object.custom_create_subscription();
  }
  {
    // Member callback for class inheriting from rclcpp::Node
    SubscriptionClassNodeInheritance subscription_object;
    subscription_object.custom_create_subscription();
  }
  {
    // Member callback for class inheriting from testing::Test
    // Regression test for https://github.com/ros2/rclcpp/issues/479 where the TEST_F GTest macro
    // was interfering with rclcpp's `function_traits`.
    auto callback = std::bind(&TestSubscription::on_message, this, std::placeholders::_1);
    auto sub = node_->create_subscription<test_msgs::msg::Empty>("topic", 1, callback);
  }
}

/*
   Testing take.
 */
TEST_F(TestSubscription, take) {
  initialize();
  auto do_nothing = [](std::shared_ptr<const test_msgs::msg::Empty>) {FAIL();};
  {
    auto sub = node_->create_subscription<test_msgs::msg::Empty>("~/test_take", 1, do_nothing);
    test_msgs::msg::Empty msg;
    rclcpp::MessageInfo msg_info;
    EXPECT_FALSE(sub->take(msg, msg_info));
  }
  {
    rclcpp::SubscriptionOptions so;
    so.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    auto sub = node_->create_subscription<test_msgs::msg::Empty>("~/test_take", 1, do_nothing, so);
    rclcpp::PublisherOptions po;
    po.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    auto pub = node_->create_publisher<test_msgs::msg::Empty>("~/test_take", 1, po);
    {
      test_msgs::msg::Empty msg;
      pub->publish(msg);
    }
    test_msgs::msg::Empty msg;
    rclcpp::MessageInfo msg_info;
    bool message_received = false;
    auto start = std::chrono::steady_clock::now();
    do {
      message_received = sub->take(msg, msg_info);
      std::this_thread::sleep_for(100ms);
    } while (!message_received && std::chrono::steady_clock::now() - start < 10s);
    EXPECT_TRUE(message_received);
  }
  // TODO(wjwwood): figure out a good way to test the intra-process exclusion behavior.
}

/*
   Testing take_serialized.
 */
TEST_F(TestSubscription, take_serialized) {
  initialize();
  auto do_nothing = [](std::shared_ptr<const rclcpp::SerializedMessage>) {FAIL();};
  {
    auto sub = node_->create_subscription<test_msgs::msg::Empty>("~/test_take", 1, do_nothing);
    std::shared_ptr<rclcpp::SerializedMessage> msg = sub->create_serialized_message();
    rclcpp::MessageInfo msg_info;
    EXPECT_FALSE(sub->take_serialized(*msg, msg_info));
  }
  {
    rclcpp::SubscriptionOptions so;
    so.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    auto sub = node_->create_subscription<test_msgs::msg::Empty>("~/test_take", 1, do_nothing, so);
    rclcpp::PublisherOptions po;
    po.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    auto pub = node_->create_publisher<test_msgs::msg::Empty>("~/test_take", 1, po);
    {
      test_msgs::msg::Empty msg;
      pub->publish(msg);
    }
    std::shared_ptr<rclcpp::SerializedMessage> msg = sub->create_serialized_message();
    rclcpp::MessageInfo msg_info;
    bool message_received = false;
    auto start = std::chrono::steady_clock::now();
    do {
      message_received = sub->take_serialized(*msg, msg_info);
      std::this_thread::sleep_for(100ms);
    } while (!message_received && std::chrono::steady_clock::now() - start < 10s);
    EXPECT_TRUE(message_received);
  }
}

TEST_F(TestSubscription, rcl_subscription_init_error) {
  initialize();
  auto callback = [](std::shared_ptr<const test_msgs::msg::Empty>) {};
  auto mock = mocking_utils::patch_and_return(
    "lib:rclcpp", rcl_subscription_init, RCL_RET_TOPIC_NAME_INVALID);

  // reset() is not needed for triggering exception, just to avoid an unused return value warning
  EXPECT_THROW(
    node_->create_subscription<test_msgs::msg::Empty>("topic", 10, callback).reset(),
    rclcpp::exceptions::RCLError);
}

TEST_F(TestSubscription, rcl_subscription_fini_error) {
  initialize();
  auto callback = [](std::shared_ptr<const test_msgs::msg::Empty>) {};
  auto mock = mocking_utils::inject_on_return(
    "lib:rclcpp", rcl_subscription_fini, RCL_RET_ERROR);

  // Cleanup just fails, no exception expected
  EXPECT_NO_THROW(
    node_->create_subscription<test_msgs::msg::Empty>("topic", 10, callback).reset());
}

TEST_F(TestSubscription, rcl_subscription_get_actual_qos_error) {
  initialize();
  auto callback = [](std::shared_ptr<const test_msgs::msg::Empty>) {};
  auto mock = mocking_utils::patch_and_return(
    "lib:rclcpp", rcl_subscription_get_actual_qos, nullptr);

  auto sub = node_->create_subscription<test_msgs::msg::Empty>("topic", 10, callback);
  RCLCPP_EXPECT_THROW_EQ(
    sub->get_actual_qos(), std::runtime_error("failed to get qos settings: error not set"));
}

TEST_F(TestSubscription, rcl_take_type_erased_error) {
  initialize();
  auto callback = [](std::shared_ptr<const test_msgs::msg::Empty>) {};
  auto mock = mocking_utils::patch_and_return(
    "lib:rclcpp", rcl_take, RCL_RET_ERROR);

  auto sub = node_->create_subscription<test_msgs::msg::Empty>("topic", 10, callback);
  test_msgs::msg::Empty msg;
  rclcpp::MessageInfo message_info;

  EXPECT_THROW(sub->take_type_erased(&msg, message_info), rclcpp::exceptions::RCLError);
}

TEST_F(TestSubscription, rcl_take_serialized_message_error) {
  initialize();
  auto callback = [](std::shared_ptr<const test_msgs::msg::Empty>) {};
  auto mock = mocking_utils::patch_and_return(
    "lib:rclcpp", rcl_take_serialized_message, RCL_RET_ERROR);

  auto sub = node_->create_subscription<test_msgs::msg::Empty>("topic", 10, callback);
  rclcpp::SerializedMessage msg;
  rclcpp::MessageInfo message_info;

  EXPECT_THROW(sub->take_serialized(msg, message_info), rclcpp::exceptions::RCLError);
}

TEST_F(TestSubscription, rcl_subscription_get_publisher_count_error) {
  initialize();
  auto callback = [](std::shared_ptr<const test_msgs::msg::Empty>) {};
  auto mock = mocking_utils::patch_and_return(
    "lib:rclcpp", rcl_subscription_get_publisher_count, RCL_RET_ERROR);

  auto sub = node_->create_subscription<test_msgs::msg::Empty>("topic", 10, callback);
  EXPECT_THROW(sub->get_publisher_count(), rclcpp::exceptions::RCLError);
}

/*
   Testing on_new_message callbacks.
 */
TEST_F(TestSubscription, on_new_message_callback) {
  initialize(rclcpp::NodeOptions().use_intra_process_comms(false));
  using test_msgs::msg::Empty;

  auto do_nothing = [](std::shared_ptr<const test_msgs::msg::Empty>) {FAIL();};
  auto sub = node_->create_subscription<test_msgs::msg::Empty>("~/test_take", 10, do_nothing);

  std::atomic<size_t> c1 {0};
  auto increase_c1_cb = [&c1](size_t count_msgs) {c1 += count_msgs;};
  sub->set_on_new_message_callback(increase_c1_cb);

  auto pub = node_->create_publisher<test_msgs::msg::Empty>("~/test_take", 3);
  {
    test_msgs::msg::Empty msg;
    pub->publish(msg);
  }

  auto start = std::chrono::steady_clock::now();
  do {
    std::this_thread::sleep_for(100ms);
  } while (c1 == 0 && std::chrono::steady_clock::now() - start < 10s);

  EXPECT_EQ(c1.load(), 1u);

  std::atomic<size_t> c2 {0};
  auto increase_c2_cb = [&c2](size_t count_msgs) {c2 += count_msgs;};
  sub->set_on_new_message_callback(increase_c2_cb);

  {
    test_msgs::msg::Empty msg;
    pub->publish(msg);
  }

  start = std::chrono::steady_clock::now();
  do {
    std::this_thread::sleep_for(100ms);
  } while (c2 == 0 && std::chrono::steady_clock::now() - start < 10s);

  EXPECT_EQ(c1.load(), 1u);
  EXPECT_EQ(c2.load(), 1u);

  sub->clear_on_new_message_callback();

  {
    test_msgs::msg::Empty msg;
    pub->publish(msg);
    pub->publish(msg);
    pub->publish(msg);
  }

  std::atomic<size_t> c3 {0};
  auto increase_c3_cb = [&c3](size_t count_msgs) {c3 += count_msgs;};
  sub->set_on_new_message_callback(increase_c3_cb);

  start = std::chrono::steady_clock::now();
  do {
    std::this_thread::sleep_for(100ms);
  } while (c3 < 3 && std::chrono::steady_clock::now() - start < 10s);

  EXPECT_EQ(c1.load(), 1u);
  EXPECT_EQ(c2.load(), 1u);
  EXPECT_EQ(c3.load(), 3u);

  std::function<void(size_t)> invalid_cb = nullptr;
  EXPECT_THROW(sub->set_on_new_message_callback(invalid_cb), std::invalid_argument);
}

TEST_F(TestSubscription, intra_process_comm_state_subscription) {
  initialize();
  {
    // intra-process comm is explicitly disabled
    auto do_nothing = [](std::shared_ptr<const test_msgs::msg::Empty>) {FAIL();};
    rclcpp::SubscriptionOptionsWithAllocator<std::allocator<void>> options;
    options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    auto subscription = node_->create_subscription<test_msgs::msg::Empty>(
      "topic", 10,
      do_nothing, options);
    EXPECT_FALSE(subscription->is_intra_process_comm_enabled());
  }
  {
    // intra-process comm is explicitly enabled
    auto do_nothing = [](std::shared_ptr<const test_msgs::msg::Empty>) {FAIL();};
    rclcpp::SubscriptionOptionsWithAllocator<std::allocator<void>> options;
    options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;
    auto subscription = node_->create_subscription<test_msgs::msg::Empty>(
      "topic", 10,
      do_nothing, options);
    EXPECT_TRUE(subscription->is_intra_process_comm_enabled());
  }
  {
    initialize();
    // intra-process comm is found through node default
    auto do_nothing = [](std::shared_ptr<const test_msgs::msg::Empty>) {FAIL();};
    rclcpp::SubscriptionOptionsWithAllocator<std::allocator<void>> options;
    options.use_intra_process_comm = rclcpp::IntraProcessSetting::NodeDefault;
    auto subscription = node_->create_subscription<test_msgs::msg::Empty>(
      "topic", 10,
      do_nothing, options);
    EXPECT_FALSE(subscription->is_intra_process_comm_enabled());
  }
}

/*
   Testing on_new_intra_process_message callbacks.
 */
TEST_F(TestSubscription, on_new_intra_process_message_callback) {
  initialize(rclcpp::NodeOptions().use_intra_process_comms(true));
  using test_msgs::msg::Empty;

  auto do_nothing = [](std::shared_ptr<const test_msgs::msg::Empty>) {FAIL();};
  auto sub = node_->create_subscription<test_msgs::msg::Empty>("~/test_take", 10, do_nothing);

  std::atomic<size_t> c1 {0};
  auto increase_c1_cb = [&c1](size_t count_msgs) {c1 += count_msgs;};
  sub->set_on_new_intra_process_message_callback(increase_c1_cb);

  auto pub = node_->create_publisher<test_msgs::msg::Empty>("~/test_take", 1);
  {
    test_msgs::msg::Empty msg;
    pub->publish(msg);
  }

  auto start = std::chrono::steady_clock::now();
  do {
    std::this_thread::sleep_for(100ms);
  } while (c1 == 0 && std::chrono::steady_clock::now() - start < 10s);

  EXPECT_EQ(c1.load(), 1u);

  std::atomic<size_t> c2 {0};
  auto increase_c2_cb = [&c2](size_t count_msgs) {c2 += count_msgs;};
  sub->set_on_new_intra_process_message_callback(increase_c2_cb);

  {
    test_msgs::msg::Empty msg;
    pub->publish(msg);
  }

  start = std::chrono::steady_clock::now();
  do {
    std::this_thread::sleep_for(100ms);
  } while (c2 == 0 && std::chrono::steady_clock::now() - start < 10s);

  EXPECT_EQ(c1.load(), 1u);
  EXPECT_EQ(c2.load(), 1u);

  sub->clear_on_new_intra_process_message_callback();

  {
    test_msgs::msg::Empty msg;
    pub->publish(msg);
    pub->publish(msg);
    pub->publish(msg);
  }

  std::atomic<size_t> c3 {0};
  auto increase_c3_cb = [&c3](size_t count_msgs) {c3 += count_msgs;};
  sub->set_on_new_intra_process_message_callback(increase_c3_cb);

  start = std::chrono::steady_clock::now();
  do {
    std::this_thread::sleep_for(100ms);
  } while (c3 == 0 && std::chrono::steady_clock::now() - start < 10s);

  EXPECT_EQ(c1.load(), 1u);
  EXPECT_EQ(c2.load(), 1u);
  EXPECT_EQ(c3.load(), 3u);

  std::function<void(size_t)> invalid_cb = nullptr;
  EXPECT_THROW(sub->set_on_new_intra_process_message_callback(invalid_cb), std::invalid_argument);
}

TEST_F(TestSubscription, get_network_flow_endpoints_errors) {
  initialize();
  const rclcpp::QoS subscription_qos(1);
  auto subscription_callback = []([[maybe_unused]] test_msgs::msg::Empty::ConstSharedPtr msg) {
      // This function is intentionally left empty.
    };
  auto subscription = node_->create_subscription<test_msgs::msg::Empty>(
    "topic", subscription_qos, subscription_callback);

  {
    auto mock = mocking_utils::patch_and_return(
      "lib:rclcpp", rcl_subscription_get_network_flow_endpoints, RCL_RET_ERROR);
    auto mock_network_flow_endpoint_array_fini = mocking_utils::inject_on_return(
      "lib:rclcpp", rcl_network_flow_endpoint_array_fini, RCL_RET_ERROR);
    EXPECT_THROW(
      subscription->get_network_flow_endpoints(),
      rclcpp::exceptions::RCLError);
  }
  {
    auto mock_network_flow_endpoint_array_fini = mocking_utils::inject_on_return(
      "lib:rclcpp", rcl_network_flow_endpoint_array_fini, RCL_RET_ERROR);
    EXPECT_THROW(
      subscription->get_network_flow_endpoints(),
      rclcpp::exceptions::RCLError);
  }
  {
    auto mock = mocking_utils::patch_and_return(
      "lib:rclcpp", rcl_subscription_get_network_flow_endpoints, RCL_RET_OK);
    auto mock_network_flow_endpoint_array_fini = mocking_utils::patch_and_return(
      "lib:rclcpp", rcl_network_flow_endpoint_array_fini, RCL_RET_OK);
    EXPECT_NO_THROW(subscription->get_network_flow_endpoints());
  }
}

class TestSubscriptionSub : public ::testing::Test
{
protected:
  static void SetUpTestCase()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestCase()
  {
    rclcpp::shutdown();
  }

  void SetUp()
  {
    node_ = std::make_shared<rclcpp::Node>("test_subscription", "/ns");
    subnode_ = node_->create_sub_node("sub_ns");
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Node::SharedPtr subnode_;
};

/*
   Testing subscription construction and destruction for subnodes.
 */
TEST_F(TestSubscriptionSub, construction_and_destruction) {
  auto callback = []([[maybe_unused]] test_msgs::msg::Empty::ConstSharedPtr msg) {
    // This function is intentionally left empty.
    };
  {
    auto sub = subnode_->create_subscription<test_msgs::msg::Empty>("topic", 1, callback);
    EXPECT_STREQ(sub->get_topic_name(), "/ns/sub_ns/topic");
  }

  {
    auto sub = subnode_->create_subscription<test_msgs::msg::Empty>("/topic", 1, callback);
    EXPECT_STREQ(sub->get_topic_name(), "/topic");
  }

  {
    auto sub = subnode_->create_subscription<test_msgs::msg::Empty>("~/topic", 1, callback);
    std::string expected_topic_name =
      std::string(node_->get_namespace()) + "/" + node_->get_name() + "/topic";
    EXPECT_STREQ(sub->get_topic_name(), expected_topic_name.c_str());
  }

  {
    ASSERT_THROW(
    {
      auto sub = node_->create_subscription<test_msgs::msg::Empty>("invalid_topic?", 1, callback);
    }, rclcpp::exceptions::InvalidTopicNameError);
  }
}

struct TestParameters final
{
  TestParameters(rclcpp::QoS qos, std::string description)
  : qos(qos), description(description) {}
  rclcpp::QoS qos;
  std::string description;
};

std::ostream & operator<<(std::ostream & out, const TestParameters & params)
{
  out << params.description;
  return out;
}

class TestSubscriptionInvalidIntraprocessQos
  : public TestSubscription,
  public ::testing::WithParamInterface<TestParameters>
{};

static std::vector<TestParameters> invalid_qos_profiles()
{
  std::vector<TestParameters> parameters;

  parameters.reserve(1);
  parameters.push_back(
    TestParameters(
      rclcpp::QoS(rclcpp::KeepAll()),
      "keep_all_qos"));

  return parameters;
}

INSTANTIATE_TEST_SUITE_P(
  TestSubscriptionThrows, TestSubscriptionInvalidIntraprocessQos,
  ::testing::ValuesIn(invalid_qos_profiles()),
  ::testing::PrintToStringParamName());

/*
   Testing subscription with intraprocess enabled and invalid QoS
 */
TEST_P(TestSubscriptionInvalidIntraprocessQos, test_subscription_throws) {
  initialize(rclcpp::NodeOptions().use_intra_process_comms(true));
  rclcpp::QoS qos = GetParam().qos;
  {
    auto callback = std::bind(
      &TestSubscriptionInvalidIntraprocessQos::on_message,
      this,
      std::placeholders::_1);

    ASSERT_THROW(
      {auto subscription = node_->create_subscription<test_msgs::msg::Empty>(
          "topic",
          qos,
          callback);},
      std::invalid_argument);
  }
}

/*
   Testing subscription with invalid use_intra_process_comm
 */
TEST_P(TestSubscriptionInvalidIntraprocessQos, test_subscription_throws_intraprocess) {
  rclcpp::SubscriptionOptionsWithAllocator<std::allocator<void>> options;
  options.use_intra_process_comm = static_cast<rclcpp::IntraProcessSetting>(5);

  initialize();
  rclcpp::QoS qos = GetParam().qos;
  auto callback = std::bind(
    &TestSubscriptionInvalidIntraprocessQos::on_message,
    this,
    std::placeholders::_1);

  RCLCPP_EXPECT_THROW_EQ(
    {auto subscription = node_->create_subscription<test_msgs::msg::Empty>(
        "topic",
        qos,
        callback,
        options);},
    std::runtime_error("Unrecognized IntraProcessSetting value"));
}

/*
   Testing disable and enable callbacks on subscriptions
 */
TEST_F(TestSubscription, disable_enable_callbacks)
{
  const std::string topic_name = "~/test_disable";
  initialize();
  std::atomic<int> callback_count{0};

  auto callback = [&callback_count](test_msgs::msg::Empty::ConstSharedPtr) {
      ++callback_count;
    };

  rclcpp::SubscriptionOptions sub_options;
  sub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  auto sub = node_->create_subscription<test_msgs::msg::Empty>(
    topic_name, 10U, callback, sub_options);

  rclcpp::PublisherOptions pub_options;
  pub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  auto pub = node_->create_publisher<test_msgs::msg::Empty>(topic_name, 10U, pub_options);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);

  // Wait for discovery
  auto start = std::chrono::steady_clock::now();
  while ((pub->get_subscription_count() == 0U || sub->get_publisher_count() == 0U) &&
    std::chrono::steady_clock::now() - start < 10s)
  {
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }

  // Publish and verify callback is called
  {
    test_msgs::msg::Empty msg;
    pub->publish(msg);
  }

  start = std::chrono::steady_clock::now();
  while (callback_count.load() == 0 && std::chrono::steady_clock::now() - start < 30s) {
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_EQ(1, callback_count.load());

  // Disable callbacks
  sub->disable_callbacks();

  // Publish again and verify callback is NOT called
  {
    test_msgs::msg::Empty msg;
    pub->publish(msg);
  }

  start = std::chrono::steady_clock::now();
  auto initial_count = callback_count.load();
  while (std::chrono::steady_clock::now() - start < 500ms) {
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_EQ(initial_count, callback_count.load());  // Should not increase

  // Enable callbacks
  sub->enable_callbacks();

  // Publish again and verify callback IS called
  {
    test_msgs::msg::Empty msg;
    pub->publish(msg);
  }

  start = std::chrono::steady_clock::now();
  while (callback_count.load() == initial_count && std::chrono::steady_clock::now() - start < 30s) {
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_EQ(callback_count.load(), initial_count + 1);
}

TEST_F(TestSubscription, disable_enable_callbacks_intra_process)
{
  const std::string topic_name = "~/test_disable_ipc";
  initialize(rclcpp::NodeOptions().use_intra_process_comms(true));
  std::atomic<int> callback_count{0};

  auto callback = [&callback_count](test_msgs::msg::Empty::ConstSharedPtr) {
      ++callback_count;
    };

  auto sub = node_->create_subscription<test_msgs::msg::Empty>(topic_name, 10U, callback);
  auto pub = node_->create_publisher<test_msgs::msg::Empty>(topic_name, 10U);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);

  // Publish and verify callback is called
  {
    test_msgs::msg::Empty msg;
    pub->publish(msg);
  }

  auto start = std::chrono::steady_clock::now();
  while (callback_count.load() == 0 && std::chrono::steady_clock::now() - start < 30s) {
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_EQ(1, callback_count.load());

  // Disable callbacks
  sub->disable_callbacks();

  // Publish again and verify callback is NOT called
  {
    test_msgs::msg::Empty msg;
    pub->publish(msg);
  }

  start = std::chrono::steady_clock::now();
  auto initial_count = callback_count.load();
  while (std::chrono::steady_clock::now() - start < 500ms) {
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_EQ(initial_count, callback_count.load());

  // Enable callbacks
  sub->enable_callbacks();

  // Publish again and verify callback IS called
  {
    test_msgs::msg::Empty msg;
    pub->publish(msg);
  }

  start = std::chrono::steady_clock::now();
  while (callback_count.load() == initial_count && std::chrono::steady_clock::now() - start < 30s) {
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_EQ(callback_count.load(), initial_count + 1);
}

TEST_F(TestSubscription, disable_enable_event_callbacks)
{
  initialize();
  std::atomic<int> deadline_callback_count{0};
  std::atomic<int> liveliness_callback_count{0};

  rclcpp::SubscriptionOptions subscription_options;
  subscription_options.event_callbacks.deadline_callback =
    [&deadline_callback_count](rclcpp::QOSDeadlineRequestedInfo &) {
      ++deadline_callback_count;
    };

  subscription_options.event_callbacks.liveliness_callback =
    [&liveliness_callback_count](rclcpp::QOSLivelinessChangedInfo &) {
      ++liveliness_callback_count;
    };

  auto do_nothing = [](std::shared_ptr<const test_msgs::msg::Empty>) {};

  const auto qos = rclcpp::QoS(10U).deadline(100ms);

  auto subscription = node_->create_subscription<test_msgs::msg::Empty>(
    "test_event_callbacks_topic", qos, do_nothing, subscription_options);

  const auto & event_handlers = subscription->get_event_handlers();
  // rclcpp creates no handler (and warns) for an event type the RMW doesn't support.
  const int deadline_step =
    event_handlers.count(RCL_SUBSCRIPTION_REQUESTED_DEADLINE_MISSED) ? 1 : 0;
  const int liveliness_step = event_handlers.count(RCL_SUBSCRIPTION_LIVELINESS_CHANGED) ? 1 : 0;
  if (deadline_step + liveliness_step == 0) {
    GTEST_SKIP() << "the RMW supports neither deadline nor liveliness events";
  }

  // Initially, both callbacks counters should be zero
  EXPECT_EQ(deadline_callback_count, 0);
  EXPECT_EQ(liveliness_callback_count, 0);

  // Execute events and disable all event handlers
  for (const auto & [event_type, handler] : event_handlers) {
    if (handler) {
      const std::shared_ptr<void> data = handler->take_data();
      handler->execute(data);
      EXPECT_NO_THROW(handler->disable());
    }
  }
  // Expect each handler that exists to have called back once, since handlers start enabled
  EXPECT_EQ(deadline_callback_count, deadline_step);
  EXPECT_EQ(liveliness_callback_count, liveliness_step);

  // Execute events one more time and enable all event handlers
  for (const auto & [event_type, handler] : event_handlers) {
    if (handler) {
      const std::shared_ptr<void> data = handler->take_data();
      handler->execute(data);
      EXPECT_NO_THROW(handler->enable());
    }
  }
  // Expect no change since they were disabled
  EXPECT_EQ(deadline_callback_count, deadline_step);
  EXPECT_EQ(liveliness_callback_count, liveliness_step);

  // Execute events one more time
  for (const auto & [event_type, handler] : event_handlers) {
    if (handler) {
      const std::shared_ptr<void> data = handler->take_data();
      handler->execute(data);
    }
  }
  EXPECT_EQ(deadline_callback_count, 2 * deadline_step);
  EXPECT_EQ(liveliness_callback_count, 2 * liveliness_step);
}

/*
   Testing behavior when the queue size of the subscriber is reached.
   See https://github.com/ros2/rclcpp/issues/421
 */
TEST_F(TestSubscription, queue_size_behavior) {
  initialize();
  using test_msgs::msg::BasicTypes;

  constexpr size_t depth = 3;
  // Explicitly use Reliable reliability to ensure deterministic behavior across all RMW
  // implementations. With Best Effort, samples could be lost or arrive out of order,
  // making the assertions non-deterministic.
  rclcpp::QoS sub_qos = rclcpp::QoS(depth).reliable();

  std::vector<int32_t> received_values;
  auto callback = [&received_values](BasicTypes::ConstSharedPtr msg) {
      received_values.push_back(msg->int32_value);
    };

  auto sub = node_->create_subscription<BasicTypes>("test_queue_size", sub_qos, callback);

  // Publisher with larger queue size and Reliable reliability to match subscriber
  rclcpp::QoS pub_qos = rclcpp::QoS(10).reliable();
  auto pub = node_->create_publisher<BasicTypes>("test_queue_size", pub_qos);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);

  // Wait for discovery (no need to spin executor for discovery)
  auto start_time = std::chrono::steady_clock::now();
  while (pub->get_subscription_count() == 0 &&
    (std::chrono::steady_clock::now() - start_time) < 10s)
  {
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_GT(pub->get_subscription_count(), 0u);

  // Publish more messages than the subscriber's queue size
  for (int32_t i = 1; i <= 5; ++i) {
    BasicTypes msg;
    msg.int32_value = i;
    pub->publish(msg);
  }

  // Now spin to receive messages
  start_time = std::chrono::steady_clock::now();
  while ((std::chrono::steady_clock::now() - start_time) < 1s) {
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }

  // We expect to have received exactly `depth` messages, and they should be the LAST 3 messages.
  ASSERT_EQ(received_values.size(), depth);
  EXPECT_EQ(received_values[0], 3);
  EXPECT_EQ(received_values[1], 4);
  EXPECT_EQ(received_values[2], 5);
}
