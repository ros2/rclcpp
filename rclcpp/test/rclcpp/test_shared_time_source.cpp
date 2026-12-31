// Copyright 2026 Open Source Robotics Foundation, Inc.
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

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

using namespace std::chrono_literals;

class TestSharedTimeSource : public ::testing::Test
{
protected:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}

  static rclcpp::NodeOptions sim_time_options()
  {
    return rclcpp::NodeOptions().parameter_overrides({{"use_sim_time", true}});
  }

  static size_t count_clock_subscriptions(const rclcpp::Node::SharedPtr & node, size_t expected)
  {
    // Graph discovery is asynchronous: wait a bit for the expected count.
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    size_t n = 0;
    do {
      n = node->get_subscriptions_info_by_topic("/clock").size();
      if (n == expected) {
        break;
      }
      std::this_thread::sleep_for(20ms);
    } while (std::chrono::steady_clock::now() < deadline);
    return n;
  }

  // Publish /clock until every node reports the published time.
  static bool publish_until_all_follow(
    const rclcpp::Node::SharedPtr & publisher_node,
    const std::vector<rclcpp::Node::SharedPtr> & nodes,
    int32_t sec)
  {
    auto pub = publisher_node->create_publisher<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS());
    rosgraph_msgs::msg::Clock msg;
    msg.clock.sec = sec;
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline) {
      pub->publish(msg);
      std::this_thread::sleep_for(20ms);
      bool all = true;
      for (auto & n : nodes) {
        all = all && n->now().seconds() == static_cast<double>(sec);
      }
      if (all) {
        return true;
      }
    }
    return false;
  }
};

// Without a shared time source a node must still attach its own clock.
TEST_F(TestSharedTimeSource, default_node_attaches_own_clock) {
  auto node = std::make_shared<rclcpp::Node>("plain", sim_time_options());
  EXPECT_TRUE(node->get_clock()->ros_time_is_active());
}

TEST_F(TestSharedTimeSource, shared_source_single_clock_subscription) {
  auto owner = std::make_shared<rclcpp::Node>("owner", sim_time_options());
  std::vector<rclcpp::Node::SharedPtr> subs;
  for (int i = 0; i < 3; ++i) {
    subs.push_back(
      std::make_shared<rclcpp::Node>(
        "sub" + std::to_string(i),
        rclcpp::NodeOptions().time_source(owner->get_node_time_source_interface())));
  }
  for (auto & s : subs) {
    EXPECT_TRUE(s->get_clock()->ros_time_is_active()) << s->get_name();
  }
  EXPECT_EQ(1u, count_clock_subscriptions(owner, 1u));

  // Time published on /clock reaches every node through the single subscription.
  auto pub = owner->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
  rosgraph_msgs::msg::Clock msg;
  msg.clock.sec = 42;
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  bool all = false;
  while (!all && std::chrono::steady_clock::now() < deadline) {
    pub->publish(msg);
    std::this_thread::sleep_for(20ms);
    all = owner->now().seconds() == 42.0;
    for (auto & s : subs) {
      all = all && s->now().seconds() == 42.0;
    }
  }
  EXPECT_TRUE(all);
}

// A node that is destroyed must not leave its clock attached to the shared source.
TEST_F(TestSharedTimeSource, subordinate_destruction_releases_clock) {
  auto owner = std::make_shared<rclcpp::Node>("owner", sim_time_options());
  auto sub = std::make_shared<rclcpp::Node>(
    "sub", rclcpp::NodeOptions().time_source(owner->get_node_time_source_interface()));
  std::weak_ptr<rclcpp::Clock> sub_clock = sub->get_clock();
  sub.reset();
  EXPECT_TRUE(sub_clock.expired()) << "clock of a destroyed node is still held by the time source";
}

// Getting the time source from a node that shares one must not keep that node's clock attached.
TEST_F(TestSharedTimeSource, chained_sharing_does_not_pin_clock) {
  auto owner = std::make_shared<rclcpp::Node>("owner", sim_time_options());
  auto a = std::make_shared<rclcpp::Node>(
    "a", rclcpp::NodeOptions().time_source(owner->get_node_time_source_interface()));
  auto b = std::make_shared<rclcpp::Node>(
    "b", rclcpp::NodeOptions().time_source(a->get_node_time_source_interface()));
  std::weak_ptr<rclcpp::Clock> a_clock = a->get_clock();
  a.reset();
  EXPECT_TRUE(a_clock.expired());
  EXPECT_TRUE(publish_until_all_follow(owner, {owner, b}, 7));
}

// Destroying a sub-node must not detach the clock of its parent.
TEST_F(TestSharedTimeSource, sub_node_keeps_parent_clock_attached) {
  auto owner = std::make_shared<rclcpp::Node>("owner", sim_time_options());
  auto a = std::make_shared<rclcpp::Node>(
    "a", rclcpp::NodeOptions().time_source(owner->get_node_time_source_interface()));
  {
    auto sub_node = a->create_sub_node("sub");
  }
  EXPECT_TRUE(publish_until_all_follow(owner, {owner, a}, 9));
}

// Nodes sharing a time source keep simulated time when the owner node is destroyed first.
TEST_F(TestSharedTimeSource, owner_destroyed_first) {
  auto owner = std::make_shared<rclcpp::Node>("owner", sim_time_options());
  auto sub = std::make_shared<rclcpp::Node>(
    "sub", rclcpp::NodeOptions().time_source(owner->get_node_time_source_interface()));
  owner.reset();
  EXPECT_TRUE(sub->get_clock()->ros_time_is_active());
  auto publisher_node = std::make_shared<rclcpp::Node>("publisher");
  EXPECT_TRUE(publish_until_all_follow(publisher_node, {sub}, 11));
}

TEST_F(TestSharedTimeSource, use_sim_time_follows_owner) {
  auto owner = std::make_shared<rclcpp::Node>("owner", sim_time_options());
  auto shared = rclcpp::NodeOptions().time_source(owner->get_node_time_source_interface());
  auto sub = std::make_shared<rclcpp::Node>("sub", shared);
  ASSERT_TRUE(sub->has_parameter("use_sim_time"));
  EXPECT_TRUE(sub->get_parameter("use_sim_time").as_bool());

  // Can not diverge from the shared time source.
  EXPECT_FALSE(sub->set_parameter({"use_sim_time", false}).successful);
  EXPECT_TRUE(sub->set_parameter({"use_sim_time", true}).successful);
  EXPECT_TRUE(sub->get_clock()->ros_time_is_active());

  // Follows the owner.
  ASSERT_TRUE(owner->set_parameter({"use_sim_time", false}).successful);
  EXPECT_FALSE(sub->get_parameter("use_sim_time").as_bool());
  EXPECT_FALSE(sub->get_clock()->ros_time_is_active());
  ASSERT_TRUE(owner->set_parameter({"use_sim_time", true}).successful);
  EXPECT_TRUE(sub->get_parameter("use_sim_time").as_bool());
  EXPECT_TRUE(sub->get_clock()->ros_time_is_active());
}

TEST_F(TestSharedTimeSource, use_sim_time_without_sim_time) {
  auto owner = std::make_shared<rclcpp::Node>("owner");
  auto sub = std::make_shared<rclcpp::Node>(
    "sub", rclcpp::NodeOptions().time_source(owner->get_node_time_source_interface()));
  EXPECT_FALSE(sub->get_parameter("use_sim_time").as_bool());
  EXPECT_FALSE(sub->set_parameter({"use_sim_time", true}).successful);
}

TEST_F(TestSharedTimeSource, use_sim_time_override) {
  auto owner = std::make_shared<rclcpp::Node>("owner", sim_time_options());
  auto ts = owner->get_node_time_source_interface();
  for (bool auto_declare : {false, true}) {
    SCOPED_TRACE(auto_declare ? "auto-declare" : "no auto-declare");
    auto options = rclcpp::NodeOptions().time_source(ts)
      .automatically_declare_parameters_from_overrides(auto_declare);
    EXPECT_NO_THROW(
      rclcpp::Node(
        "match", rclcpp::NodeOptions(options).parameter_overrides({{"use_sim_time", true}})));
    EXPECT_THROW(
      rclcpp::Node(
        "conflict", rclcpp::NodeOptions(options).parameter_overrides({{"use_sim_time", false}})),
      std::invalid_argument);
    EXPECT_THROW(
      rclcpp::Node(
        "bad_type", rclcpp::NodeOptions(options).parameter_overrides({{"use_sim_time", "yes"}})),
      std::invalid_argument);
  }
}
