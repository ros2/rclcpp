// Copyright 2021 Open Source Robotics Foundation, Inc.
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
#include <cstddef>
#include <memory>
#include <new>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>

#include "rclcpp/exceptions.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/message_info.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/type_adapter.hpp"
#include "rclcpp/utilities.hpp"

#include "rclcpp/msg/string.hpp"
#include "std_msgs/msg/float64.hpp"

static const int g_max_loops = 200;
static const std::chrono::milliseconds g_sleep_per_loop(10);

class test_intra_process_within_one_node : public ::testing::Test
{
public:
  static void SetUpTestCase()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestCase()
  {
    rclcpp::shutdown();
  }
};

namespace rclcpp
{

template<>
struct TypeAdapter<std::string, rclcpp::msg::String>
{
  using is_specialized = std::true_type;
  using custom_type = std::string;
  using ros_message_type = rclcpp::msg::String;

  static void
  convert_to_ros_message(
    [[maybe_unused]] const custom_type & source,
    [[maybe_unused]] ros_message_type & destination)
  {
    throw std::runtime_error("This should not happen");
  }

  static void
  convert_to_custom(
    [[maybe_unused]] const ros_message_type & source,
    [[maybe_unused]] custom_type & destination)
  {
    throw std::runtime_error("This should not happen");
  }
};

template<>
struct TypeAdapter<double, std_msgs::msg::Float64>
{
  using is_specialized = std::true_type;
  using custom_type = double;
  using ros_message_type = std_msgs::msg::Float64;

  static void
  convert_to_ros_message(
    const custom_type & source,
    ros_message_type & destination)
  {
    destination.data = source;
  }

  static void
  convert_to_custom(
    const ros_message_type & source,
    custom_type & destination)
  {
    destination = source.data;
  }
};

}  // namespace rclcpp

struct OverloadedNewString
{
  static inline std::atomic<int> news{0};
  static inline std::atomic<int> deletes{0};
  static inline std::atomic<int> mismatches{0};
  static constexpr std::size_t kMagic = 0x52434c4350504e45ULL;

  static void reset_counters()
  {
    news.store(0);
    deletes.store(0);
    mismatches.store(0);
  }

  static void * operator new(std::size_t n)
  {
    news.fetch_add(1);
    auto * raw = static_cast<unsigned char *>(::operator new(n + sizeof(std::size_t)));
    *reinterpret_cast<std::size_t *>(raw) = kMagic;
    return raw + sizeof(std::size_t);
  }

  static void operator delete(void * p)
  {
    deletes.fetch_add(1);
    if (p == nullptr) {
      return;
    }
    auto * raw = static_cast<unsigned char *>(p) - sizeof(std::size_t);
    if (*reinterpret_cast<std::size_t *>(raw) != kMagic) {
      mismatches.fetch_add(1);
      return;
    }
    ::operator delete(raw);
  }

  std::string data;
};

namespace rclcpp
{

template<>
struct TypeAdapter<OverloadedNewString, rclcpp::msg::String>
{
  using is_specialized = std::true_type;
  using custom_type = OverloadedNewString;
  using ros_message_type = rclcpp::msg::String;

  static void
  convert_to_ros_message(
    const custom_type & source,
    ros_message_type & destination)
  {
    destination.data = source.data;
  }

  static void
  convert_to_custom(
    const ros_message_type & source,
    custom_type & destination)
  {
    destination.data = source.data;
  }
};

}  // namespace rclcpp

void wait_for_message_to_be_received(
  bool & is_received,
  const std::shared_ptr<rclcpp::Node> & node)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.spin_once(std::chrono::milliseconds(0));
  int i = 0;
  while (!is_received && i < g_max_loops) {
    printf("spin_node_once() - callback (1) expected - try %d/%d\n", ++i, g_max_loops);
    executor.spin_once(g_sleep_per_loop);
  }
}

/*
 * Testing that subscriber receives type adapted types and ROS message types with intra proccess communications.
 */
TEST_F(
  test_intra_process_within_one_node,
  type_adapted_messages_unique_pub_received_by_intra_process_subscription)
{
  using StringTypeAdapter = rclcpp::TypeAdapter<std::string, rclcpp::msg::String>;
  const std::string message_data = "Message Data";
  const std::string topic_name = "topic_name";

  auto node = rclcpp::Node::make_shared(
    "test_intra_process",
    rclcpp::NodeOptions().use_intra_process_comms(true));

  auto pub = node->create_publisher<StringTypeAdapter>(topic_name, 1);

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback const std::string &, publish with unique_ptr
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      const std::string & msg) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), msg.c_str());
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    auto pu_message = std::make_unique<std::string>(message_data);
    pub->publish(std::move(pu_message));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback const std::string & with message info, publish with unique_ptr
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      const std::string & msg, const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), msg.c_str());
        EXPECT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    auto pu_message = std::make_unique<std::string>(message_data);
    pub->publish(std::move(pu_message));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::unique_ptr<std::string>, publish with unique_ptr
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::unique_ptr<std::string> msg) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), (*msg).c_str());
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    auto pu_message = std::make_unique<std::string>(message_data);
    pub->publish(std::move(pu_message));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::unique_ptr<std::string> with message info, publish with unique_ptr
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::unique_ptr<std::string> msg,
      const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), (*msg).c_str());
        EXPECT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    auto pu_message = std::make_unique<std::string>(message_data);
    pub->publish(std::move(pu_message));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::shared_ptr<std::string>, publish with unique_ptr
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::shared_ptr<const std::string> msg) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), (*msg).c_str());
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    auto pu_message = std::make_unique<std::string>(message_data);
    pub->publish(std::move(pu_message));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::shared_ptr<std::string> with message info, publish with unique_ptr
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::shared_ptr<const std::string> msg,
      const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), (*msg).c_str());
        EXPECT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    auto pu_message = std::make_unique<std::string>(message_data);
    pub->publish(std::move(pu_message));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::shared_ptr<const std::string>, publish with unique_ptr
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::shared_ptr<const std::string> msg) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), (*msg).c_str());
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    auto pu_message = std::make_unique<std::string>(message_data);
    pub->publish(std::move(pu_message));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::shared_ptr<const std::string> with message info, publish with unique_ptr
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::shared_ptr<const std::string> msg,
      const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), (*msg).c_str());
        EXPECT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    auto pu_message = std::make_unique<std::string>(message_data);
    pub->publish(std::move(pu_message));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback const std::shared_ptr<const std::string> &, publish with unique_ptr
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      const std::shared_ptr<const std::string> & msg) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), (*msg).c_str());
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    auto pu_message = std::make_unique<std::string>(message_data);
    pub->publish(std::move(pu_message));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback const std::shared_ptr<const std::string> & with message info,
    // publish with unique_ptr
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      const std::shared_ptr<const std::string> & msg,
      const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), (*msg).c_str());
        EXPECT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    auto pu_message = std::make_unique<std::string>(message_data);
    pub->publish(std::move(pu_message));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
}

TEST_F(
  test_intra_process_within_one_node,
  type_adapted_messages_const_ref_pub_received_by_intra_process_subscription)
{
  using StringTypeAdapter = rclcpp::TypeAdapter<std::string, rclcpp::msg::String>;
  const std::string message_data = "Message Data";
  const std::string topic_name = "topic_name";

  auto node = rclcpp::Node::make_shared(
    "test_intra_process",
    rclcpp::NodeOptions().use_intra_process_comms(true));

  auto pub = node->create_publisher<StringTypeAdapter>(topic_name, 1);

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback const std::string &, publish with const std::string &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      const std::string & msg) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), msg.c_str());
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    std::string pu_message(message_data);
    pub->publish(pu_message);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback const std::string & with message info, publish with const std::string &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      const std::string & msg, const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), msg.c_str());
        EXPECT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    std::string pu_message(message_data);
    pub->publish(pu_message);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::unique_ptr<std::string>, publish with const std::string &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::unique_ptr<std::string> msg) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), (*msg).c_str());
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    std::string pu_message(message_data);
    pub->publish(pu_message);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::unique_ptr<std::string> with message info, publish with const std::string &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::unique_ptr<std::string> msg,
      const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), (*msg).c_str());
        EXPECT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    std::string pu_message(message_data);
    pub->publish(pu_message);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::shared_ptr<std::string>, publish with const std::string &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::shared_ptr<const std::string> msg) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), (*msg).c_str());
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    std::string pu_message(message_data);
    pub->publish(pu_message);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::shared_ptr<std::string> with message info, publish with const std::string &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::shared_ptr<const std::string> msg,
      const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), (*msg).c_str());
        EXPECT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    std::string pu_message(message_data);
    pub->publish(pu_message);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::shared_ptr<const std::string>, publish with const std::string &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::shared_ptr<const std::string> msg) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), (*msg).c_str());
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    std::string pu_message(message_data);
    pub->publish(pu_message);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::shared_ptr<const std::string> with message info,
    // publish with const std::string &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::shared_ptr<const std::string> msg,
      const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), (*msg).c_str());
        EXPECT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    std::string pu_message(message_data);
    pub->publish(pu_message);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback const std::shared_ptr<const std::string> &, publish with const std::string &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      const std::shared_ptr<const std::string> & msg) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), (*msg).c_str());
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    std::string pu_message(message_data);
    pub->publish(pu_message);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback const std::shared_ptr<const std::string> & with message info,
    // publish with const std::string &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      const std::shared_ptr<const std::string> & msg,
      const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        EXPECT_STREQ(message_data.c_str(), (*msg).c_str());
        EXPECT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<StringTypeAdapter>(topic_name, 1, callback);

    std::string pu_message(message_data);
    pub->publish(pu_message);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
}

TEST_F(
  test_intra_process_within_one_node,
  type_adapted_messages_ros_message_ref_pub_received_by_intra_process_subscription)
{
  using DoubleTypeAdapter = rclcpp::TypeAdapter<double, std_msgs::msg::Float64>;
  const double message_data = 0.894;
  const std::string topic_name = "topic_name";

  auto node = rclcpp::Node::make_shared(
    "test_intra_process",
    rclcpp::NodeOptions().use_intra_process_comms(true));

  auto pub = node->create_publisher<DoubleTypeAdapter>(topic_name, 1);

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback const std::string &, publish with rclcpp::msg::String &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      const double & msg) -> void {
        is_received = true;
        ASSERT_EQ(message_data, msg);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    std_msgs::msg::Float64 msg;
    msg.data = message_data;
    pub->publish(msg);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback const std::string & with message info, publish with rclcpp::msg::String &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      const double & msg, const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        ASSERT_EQ(message_data, msg);
        ASSERT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    std_msgs::msg::Float64 msg;
    msg.data = message_data;
    pub->publish(msg);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::unique_ptr<std::string>, publish with rclcpp::msg::String &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::unique_ptr<double> msg) -> void {
        is_received = true;
        ASSERT_EQ(message_data, *msg);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    std_msgs::msg::Float64 msg;
    msg.data = message_data;
    pub->publish(msg);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::unique_ptr<std::string> with message info, publish with rclcpp::msg::String &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::unique_ptr<double> msg,
      const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        ASSERT_EQ(message_data, *msg);
        ASSERT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    std_msgs::msg::Float64 msg;
    msg.data = message_data;
    pub->publish(msg);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::shared_ptr<std::string>, publish with rclcpp::msg::String &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::shared_ptr<const double> msg) -> void {
        is_received = true;
        ASSERT_EQ(message_data, *msg);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    std_msgs::msg::Float64 msg;
    msg.data = message_data;
    pub->publish(msg);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::shared_ptr<std::string> with message info, publish with rclcpp::msg::String &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::shared_ptr<const double> msg,
      const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        ASSERT_EQ(message_data, *msg);
        ASSERT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    std_msgs::msg::Float64 msg;
    msg.data = message_data;
    pub->publish(msg);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::shared_ptr<const std::string>, publish with rclcpp::msg::String &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::shared_ptr<const double> msg) -> void {
        is_received = true;
        ASSERT_EQ(message_data, *msg);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    std_msgs::msg::Float64 msg;
    msg.data = message_data;
    pub->publish(msg);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::shared_ptr<const std::string> with message info,
    // publish with rclcpp::msg::String &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::shared_ptr<const double> msg,
      const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        ASSERT_EQ(message_data, *msg);
        ASSERT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    std_msgs::msg::Float64 msg;
    msg.data = message_data;
    pub->publish(msg);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback const std::shared_ptr<const std::string> &, publish with rclcpp::msg::String &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      const std::shared_ptr<const double> & msg) -> void {
        is_received = true;
        ASSERT_EQ(message_data, *msg);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    std_msgs::msg::Float64 msg;
    msg.data = message_data;
    pub->publish(msg);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback const std::shared_ptr<const std::string> & with message info,
    // publish with rclcpp::msg::String &
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      const std::shared_ptr<const double> & msg,
      const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        ASSERT_EQ(message_data, *msg);
        ASSERT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    std_msgs::msg::Float64 msg;
    msg.data = message_data;
    pub->publish(msg);

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
}

TEST_F(
  test_intra_process_within_one_node,
  type_adapted_messages_unique_ptr_ros_message_pub_received_by_intra_process_subscription)
{
  using DoubleTypeAdapter = rclcpp::TypeAdapter<double, std_msgs::msg::Float64>;
  const double message_data = 0.7508;
  const std::string topic_name = "topic_name";

  auto node = rclcpp::Node::make_shared(
    "test_intra_process",
    rclcpp::NodeOptions().use_intra_process_comms(true));

  auto pub = node->create_publisher<DoubleTypeAdapter>(topic_name, 1);

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback const std::string &, publish with unique std_msgs::msg::Float64
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      const double & msg) -> void {
        is_received = true;
        ASSERT_EQ(message_data, msg);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    auto pu_msg = std::make_unique<std_msgs::msg::Float64>();
    pu_msg->data = message_data;
    pub->publish(std::move(pu_msg));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback const std::string & with message info, publish with unique
    // std_msgs::msg::Float64
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      const double & msg, const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        ASSERT_EQ(message_data, msg);
        ASSERT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    auto pu_msg = std::make_unique<std_msgs::msg::Float64>();
    pu_msg->data = message_data;
    pub->publish(std::move(pu_msg));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::unique_ptr<std::string>, publish with unique
    // std_msgs::msg::Float64
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::unique_ptr<double> msg) -> void {
        is_received = true;
        ASSERT_EQ(message_data, *msg);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    auto pu_msg = std::make_unique<std_msgs::msg::Float64>();
    pu_msg->data = message_data;
    pub->publish(std::move(pu_msg));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::unique_ptr<std::string> with message info, publish with unique
    // std_msgs::msg::Float64
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::unique_ptr<double> msg,
      const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        ASSERT_EQ(message_data, *msg);
        ASSERT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    auto pu_msg = std::make_unique<std_msgs::msg::Float64>();
    pu_msg->data = message_data;
    pub->publish(std::move(pu_msg));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::shared_ptr<std::string>, publish with unique
    // std_msgs::msg::Float64
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::shared_ptr<const double> msg) -> void {
        is_received = true;
        ASSERT_EQ(message_data, *msg);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    auto pu_msg = std::make_unique<std_msgs::msg::Float64>();
    pu_msg->data = message_data;
    pub->publish(std::move(pu_msg));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::shared_ptr<std::string> with message info, publish with unique
    // std_msgs::msg::Float64
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::shared_ptr<const double> msg,
      const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        ASSERT_EQ(message_data, *msg);
        ASSERT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    auto pu_msg = std::make_unique<std_msgs::msg::Float64>();
    pu_msg->data = message_data;
    pub->publish(std::move(pu_msg));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::shared_ptr<const std::string>, publish with unique
    // std_msgs::msg::Float64
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::shared_ptr<const double> msg) -> void {
        is_received = true;
        ASSERT_EQ(message_data, *msg);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    auto pu_msg = std::make_unique<std_msgs::msg::Float64>();
    pu_msg->data = message_data;
    pub->publish(std::move(pu_msg));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback std::shared_ptr<const std::string> with message info, publish with unique
    // std_msgs::msg::Float64
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      std::shared_ptr<const double> msg,
      const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        ASSERT_EQ(message_data, *msg);
        ASSERT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    auto pu_msg = std::make_unique<std_msgs::msg::Float64>();
    pu_msg->data = message_data;
    pub->publish(std::move(pu_msg));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }

  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback const std::shared_ptr<const std::string> &, publish with unique
    // std_msgs::msg::Float64
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      const std::shared_ptr<const double> & msg) -> void {
        is_received = true;
        ASSERT_EQ(message_data, *msg);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    auto pu_msg = std::make_unique<std_msgs::msg::Float64>();
    pu_msg->data = message_data;
    pub->publish(std::move(pu_msg));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
  { // create_publisher with TypeAdapt struct, create_subscription with TypeAdapt struct,
    // callback const std::shared_ptr<const std::string> & with message info, publish with unique
    // std_msgs::msg::Float64
    bool is_received = false;
    auto callback =
      [message_data, &is_received](
      const std::shared_ptr<const double> & msg,
      const rclcpp::MessageInfo & message_info) -> void {
        is_received = true;
        ASSERT_EQ(message_data, *msg);
        ASSERT_TRUE(message_info.get_rmw_message_info().from_intra_process);
      };
    auto sub = node->create_subscription<DoubleTypeAdapter>(topic_name, 1, callback);

    auto pu_msg = std::make_unique<std_msgs::msg::Float64>();
    pu_msg->data = message_data;
    pub->publish(std::move(pu_msg));

    ASSERT_FALSE(is_received);
    wait_for_message_to_be_received(is_received, node);
    ASSERT_TRUE(is_received);
  }
}

TEST_F(
  test_intra_process_within_one_node,
  type_adapted_overloaded_new_delete_unique_and_shared_buffers)
{
  using Adapted = rclcpp::TypeAdapter<OverloadedNewString, rclcpp::msg::String>;

  auto run_scenario = [](
    rclcpp::IntraProcessBufferType buffer_type,
    bool two_subs,
    bool publish_ros_msg)
    {
      OverloadedNewString::reset_counters();
      {
        auto node = rclcpp::Node::make_shared(
          "test_overloaded_new_delete",
          rclcpp::NodeOptions().use_intra_process_comms(true));
        const std::string topic = "overloaded_new_topic";

        rclcpp::SubscriptionOptions sub_opts;
        sub_opts.intra_process_buffer_type = buffer_type;

        bool received_1 = false;
        bool received_2 = !two_subs;
        auto sub1 = node->create_subscription<Adapted>(
          topic, 10,
          [&received_1](std::unique_ptr<OverloadedNewString> msg) {
            EXPECT_EQ(msg->data, "hello");
            received_1 = true;
          },
          sub_opts);

        rclcpp::Subscription<Adapted>::SharedPtr sub2;
        if (two_subs) {
          sub2 = node->create_subscription<Adapted>(
            topic, 10,
            [&received_2](std::unique_ptr<OverloadedNewString> msg) {
              EXPECT_EQ(msg->data, "hello");
              received_2 = true;
            },
            sub_opts);
        }

        if (publish_ros_msg) {
          auto ros_pub = node->create_publisher<rclcpp::msg::String>(topic, 10);
          auto msg = std::make_unique<rclcpp::msg::String>();
          msg->data = "hello";
          ros_pub->publish(std::move(msg));
        } else {
          auto pub = node->create_publisher<Adapted>(topic, 10);
          auto msg = std::make_unique<OverloadedNewString>();
          msg->data = "hello";
          pub->publish(std::move(msg));
        }

        wait_for_message_to_be_received(received_1, node);
        if (two_subs) {
          wait_for_message_to_be_received(received_2, node);
        }
        EXPECT_TRUE(received_1);
        EXPECT_TRUE(received_2);
      }
      EXPECT_EQ(OverloadedNewString::mismatches.load(), 0);
      EXPECT_GT(OverloadedNewString::news.load(), 0);
      EXPECT_EQ(OverloadedNewString::news.load(), OverloadedNewString::deletes.load());
    };

  // Multi-subscriber UniquePtr buffer (exercises intra_process_manager copy path)
  run_scenario(rclcpp::IntraProcessBufferType::UniquePtr, true, false);
  // SharedPtr buffer with unique_ptr callback (exercises TypedIntraProcessBuffer::consume_unique)
  run_scenario(rclcpp::IntraProcessBufferType::SharedPtr, false, false);
  run_scenario(rclcpp::IntraProcessBufferType::SharedPtr, true, false);
  // ROS message publisher -> TypeAdapter unique_ptr subscriber with both buffer types
  run_scenario(rclcpp::IntraProcessBufferType::UniquePtr, false, true);
  run_scenario(rclcpp::IntraProcessBufferType::SharedPtr, false, true);
}
