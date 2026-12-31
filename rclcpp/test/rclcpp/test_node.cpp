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

#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_set>
#include <vector>

#include "rclcpp/callback_group.hpp"
#include "rclcpp/context.hpp"
#include "rclcpp/exceptions.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_interfaces/node_graph_interface.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/subscription.hpp"

#include "rmw/validate_namespace.h"

#include "test_msgs/msg/empty.hpp"

#include "../mocking_utils/patch.hpp"
#include "./test_node_fixture.hpp"

/*
   Testing node construction and destruction.
 */
TEST_F(TestNode, construction_and_destruction) {
  {
    auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
    EXPECT_NE(nullptr, node->get_node_base_interface());
    EXPECT_NE(nullptr, node->get_node_clock_interface());
    EXPECT_NE(nullptr, node->get_node_graph_interface());
    EXPECT_NE(nullptr, node->get_node_logging_interface());
    EXPECT_NE(nullptr, node->get_node_time_source_interface());
    EXPECT_NE(nullptr, node->get_node_timers_interface());
    EXPECT_NE(nullptr, node->get_node_topics_interface());
    EXPECT_NE(nullptr, node->get_node_services_interface());
    EXPECT_NE(nullptr, node->get_node_parameters_interface());
    EXPECT_NE(nullptr, node->get_node_waitables_interface());
    EXPECT_NE(nullptr, node->get_node_options().get_rcl_node_options());
    EXPECT_NE(nullptr, node->get_graph_event());
    EXPECT_NE(nullptr, node->get_clock());
    EXPECT_NE(nullptr, node->get_node_type_descriptions_interface());
  }

  {
    ASSERT_THROW(
    {
      auto node = std::make_shared<rclcpp::Node>("invalid_node?", "/ns");
      (void)node;
    }, rclcpp::exceptions::InvalidNodeNameError);
  }

  {
    ASSERT_THROW(
    {
      auto node = std::make_shared<rclcpp::Node>("my_node", "/invalid_ns?");
      (void)node;
    }, rclcpp::exceptions::InvalidNamespaceError);
  }

  {
    rclcpp::NodeOptions options;
    ASSERT_NO_THROW(
    {
      const auto node = std::make_shared<rclcpp::Node>("my_node", "/ns", options);
      EXPECT_EQ(RCL_ROS_TIME, node->get_clock()->get_clock_type());
    });
  }

  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
    {
      {"use_sim_time", true},
    });
    ASSERT_NO_THROW(
    {
      const auto node = std::make_shared<rclcpp::Node>("my_node", "/ns", options);
      EXPECT_EQ(RCL_ROS_TIME, node->get_clock()->get_clock_type());
    });
  }

  {
    rclcpp::NodeOptions options;
    options.clock_type(RCL_SYSTEM_TIME);
    ASSERT_NO_THROW(
    {
      const auto node = std::make_shared<rclcpp::Node>("my_node", "/ns", options);
      EXPECT_EQ(RCL_SYSTEM_TIME, node->get_clock()->get_clock_type());
    });
  }

  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
    {
      {"use_sim_time", true},
    });
    options.clock_type(RCL_SYSTEM_TIME);
    ASSERT_THROW(
      const auto node = std::make_shared<rclcpp::Node>(
        "my_node", "/ns",
        options), std::invalid_argument);
  }

  {
    rclcpp::NodeOptions options;
    options.clock_type(RCL_STEADY_TIME);
    ASSERT_NO_THROW(
    {
      const auto node = std::make_shared<rclcpp::Node>("my_node", "/ns", options);
      EXPECT_EQ(RCL_STEADY_TIME, node->get_clock()->get_clock_type());
    });
  }

  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
    {
      {"use_sim_time", true},
    });
    options.clock_type(RCL_STEADY_TIME);
    ASSERT_THROW(
      const auto node = std::make_shared<rclcpp::Node>(
        "my_node", "/ns",
        options), std::invalid_argument);
  }
}

/*
   Testing lifecycles of subscriptions and publishers after node dies
 */
TEST_F(TestNode, pub_and_sub_lifecycles) {
  using test_msgs::msg::Empty;
  rclcpp::Publisher<Empty>::SharedPtr pub;
  rclcpp::Subscription<Empty>::SharedPtr sub;
  const auto callback = [](Empty::ConstSharedPtr) {};

  {
    // Create the node and context in a nested scope so that their
    // std::shared_ptrs expire before we use pub and sub
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    rclcpp::NodeOptions options;
    options.context(context);

    const auto node = std::make_shared<rclcpp::Node>("my_node", "/ns", options);
    pub = node->create_publisher<Empty>("topic", 10);
    sub = node->create_subscription<Empty>("topic", 10, callback);
  }

  pub->publish(Empty());
}

TEST_F(TestNode, get_name_and_namespace) {
  {
    auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
    EXPECT_STREQ("my_node", node->get_name());
    EXPECT_STREQ("/ns", node->get_namespace());
    EXPECT_STREQ("/ns", node->get_effective_namespace().c_str());
    EXPECT_STREQ("/ns/my_node", node->get_fully_qualified_name());
  }
  {
    auto options = rclcpp::NodeOptions()
      .arguments({"--ros-args", "-r", "__ns:=/another_ns"});
    auto node = std::make_shared<rclcpp::Node>("my_node", "/ns", options);
    EXPECT_STREQ("my_node", node->get_name());
    EXPECT_STREQ("/another_ns", node->get_namespace());
    EXPECT_STREQ("/another_ns/my_node", node->get_fully_qualified_name());
  }
  {
    auto node = std::make_shared<rclcpp::Node>("my_node", "ns");
    EXPECT_STREQ("my_node", node->get_name());
    EXPECT_STREQ("/ns", node->get_namespace());
    EXPECT_STREQ("/ns", node->get_effective_namespace().c_str());
    EXPECT_STREQ("/ns/my_node", node->get_fully_qualified_name());
  }
  {
    auto node = std::make_shared<rclcpp::Node>("my_node");
    EXPECT_STREQ("my_node", node->get_name());
    EXPECT_STREQ("/", node->get_namespace());
    EXPECT_STREQ("/", node->get_effective_namespace().c_str());
    EXPECT_STREQ("/my_node", node->get_fully_qualified_name());
  }
  {
    auto node = std::make_shared<rclcpp::Node>("my_node", "");
    EXPECT_STREQ("my_node", node->get_name());
    EXPECT_STREQ("/", node->get_namespace());
    EXPECT_STREQ("/", node->get_effective_namespace().c_str());
    EXPECT_STREQ("/my_node", node->get_fully_qualified_name());
  }
  {
    auto node = std::make_shared<rclcpp::Node>("my_node", "/my/ns");
    EXPECT_STREQ("my_node", node->get_name());
    EXPECT_STREQ("/my/ns", node->get_namespace());
    EXPECT_STREQ("/my/ns", node->get_effective_namespace().c_str());
    EXPECT_STREQ("/my/ns/my_node", node->get_fully_qualified_name());
  }
  {
    auto node = std::make_shared<rclcpp::Node>("my_node", "my/ns");
    EXPECT_STREQ("my_node", node->get_name());
    EXPECT_STREQ("/my/ns", node->get_namespace());
    EXPECT_STREQ("/my/ns", node->get_effective_namespace().c_str());
    EXPECT_STREQ("/my/ns/my_node", node->get_fully_qualified_name());
  }
  {
    auto node1 = std::make_shared<rclcpp::Node>("my_node1", "my/ns");
    auto node2 = std::make_shared<rclcpp::Node>("my_node2", "my/ns");
    auto node3 = std::make_shared<rclcpp::Node>("my_node3", "/ns2");
    auto node4 = std::make_shared<rclcpp::Node>("my_node4", "my/ns3");
    auto names_and_namespaces = node1->get_node_names();
    auto name_namespace_set = std::unordered_set<std::string>(
      names_and_namespaces.begin(),
      names_and_namespaces.end());
    std::function<bool(std::string)> Set_Contains = [&](std::string string_key)
      {
        return name_namespace_set.find(string_key) != name_namespace_set.end();
      };
    EXPECT_TRUE(Set_Contains("/my/ns/my_node1"));
    EXPECT_TRUE(Set_Contains("/my/ns/my_node2"));
    EXPECT_TRUE(Set_Contains("/ns2/my_node3"));
    EXPECT_TRUE(Set_Contains("/my/ns3/my_node4"));
  }
}

TEST_F(TestNode, subnode_get_name_and_namespace) {
  {
    auto node = std::make_shared<rclcpp::Node>("my_node", "ns");
    auto subnode = node->create_sub_node("sub_ns");
    EXPECT_STREQ("my_node", subnode->get_name());
    EXPECT_STREQ("/ns", subnode->get_namespace());
    EXPECT_STREQ("sub_ns", subnode->get_sub_namespace().c_str());
    EXPECT_STREQ("/ns/sub_ns", subnode->get_effective_namespace().c_str());
  }
  {
    auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
    auto subnode = node->create_sub_node("sub_ns");
    EXPECT_STREQ("my_node", subnode->get_name());
    EXPECT_STREQ("/ns", subnode->get_namespace());
    EXPECT_STREQ("sub_ns", subnode->get_sub_namespace().c_str());
    EXPECT_STREQ("/ns/sub_ns", subnode->get_effective_namespace().c_str());
    auto subnode2 = subnode->create_sub_node("sub_ns2");
    EXPECT_STREQ("my_node", subnode2->get_name());
    EXPECT_STREQ("/ns", subnode2->get_namespace());
    EXPECT_STREQ("sub_ns/sub_ns2", subnode2->get_sub_namespace().c_str());
    EXPECT_STREQ("/ns/sub_ns/sub_ns2", subnode2->get_effective_namespace().c_str());
  }
  {
    auto node = std::make_shared<rclcpp::Node>("my_node");
    auto subnode = node->create_sub_node("sub_ns");
    EXPECT_STREQ("my_node", subnode->get_name());
    EXPECT_STREQ("/", subnode->get_namespace());
    EXPECT_STREQ("sub_ns", subnode->get_sub_namespace().c_str());
    EXPECT_STREQ("/sub_ns", subnode->get_effective_namespace().c_str());
    auto subnode2 = subnode->create_sub_node("sub_ns2");
    EXPECT_STREQ("my_node", subnode2->get_name());
    EXPECT_STREQ("/", subnode2->get_namespace());
    EXPECT_STREQ("sub_ns/sub_ns2", subnode2->get_sub_namespace().c_str());
    EXPECT_STREQ("/sub_ns/sub_ns2", subnode2->get_effective_namespace().c_str());
  }
  {
    auto node = std::make_shared<rclcpp::Node>("my_node");
    ASSERT_THROW(
    {
      auto subnode = node->create_sub_node("/sub_ns");
    }, rclcpp::exceptions::NameValidationError);
  }
}

TEST_F(TestNode, subnode_parameter_operation) {
  auto node = std::make_shared<rclcpp::Node>("my_node", "ns");
  auto subnode = node->create_sub_node("sub_ns");

  auto value = subnode->declare_parameter("param", 5);
  EXPECT_EQ(value, 5);
  // node and sub-node shares NodeParametersInterface, so expecting the exception.
  EXPECT_THROW(
    node->declare_parameter("param", 0),
    rclcpp::exceptions::ParameterAlreadyDeclaredException);
  rclcpp::Parameter param;

  node->get_parameter("param", param);
  EXPECT_EQ(param.get_value<int>(), 5);
  subnode->get_parameter("param", param);
  EXPECT_EQ(param.get_value<int>(), 5);

  int param_int;
  node->get_parameter("param", param_int);
  EXPECT_EQ(param_int, 5);
  subnode->get_parameter("param", param_int);
  EXPECT_EQ(param_int, 5);

  EXPECT_EQ(node->get_parameter_or("param", 333), 5);
  EXPECT_EQ(subnode->get_parameter_or("param", 666), 5);

  node->get_parameter_or("param", param_int, 333);
  EXPECT_EQ(param_int, 5);
  subnode->get_parameter_or("param", param_int, 666);
  EXPECT_EQ(param_int, 5);
}

/*
   Testing node construction and destruction.
 */
TEST_F(TestNode, subnode_construction_and_destruction) {
  {
    ASSERT_NO_THROW(
    {
      auto node = std::make_shared<rclcpp::Node>("my_node", "ns");
      auto subnode = node->create_sub_node("sub_ns");
    });
  }
  {
    ASSERT_THROW(
    {
      auto node = std::make_shared<rclcpp::Node>("my_node", "ns");
      auto subnode = node->create_sub_node("invalid_ns?");
    }, rclcpp::exceptions::InvalidNamespaceError);
  }
  {
    ASSERT_THROW(
    {
      auto node = std::make_shared<rclcpp::Node>("my_node", "ns/");
    }, rclcpp::exceptions::InvalidNamespaceError);
  }
  {
    ASSERT_THROW(
    {
      auto node = std::make_shared<rclcpp::Node>("my_node", "ns/");
      auto subnode = node->create_sub_node("/sub_ns");
    }, rclcpp::exceptions::InvalidNamespaceError);
  }
  {
    ASSERT_THROW(
    {
      auto node = std::make_shared<rclcpp::Node>("my_node", "ns");
      auto subnode = node->create_sub_node("/sub_ns");
    }, rclcpp::exceptions::NameValidationError);
  }
  {
    ASSERT_THROW(
    {
      auto node = std::make_shared<rclcpp::Node>("my_node", "ns");
      auto subnode = node->create_sub_node("~sub_ns");
    }, rclcpp::exceptions::InvalidNamespaceError);
  }
  {
    ASSERT_THROW(
    {
      auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
      auto subnode = node->create_sub_node("invalid_ns?");
    }, rclcpp::exceptions::InvalidNamespaceError);
  }
  {
    ASSERT_NO_THROW(
    {
      auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
      auto subnode = node->create_sub_node("sub_ns");
    });
  }
  {
    ASSERT_THROW(
    {
      auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
      auto subnode = node->create_sub_node("/sub_ns");
    }, rclcpp::exceptions::NameValidationError);
  }
  {
    ASSERT_THROW(
    {
      auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
      auto subnode = node->create_sub_node("~sub_ns");
    }, rclcpp::exceptions::InvalidNamespaceError);
  }
  {
    ASSERT_THROW(
    {
      auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
      auto subnode = node->create_sub_node("");
    }, rclcpp::exceptions::NameValidationError);
  }
}

TEST_F(TestNode, get_logger) {
  {
    auto node = std::make_shared<rclcpp::Node>("my_node");
    EXPECT_STREQ("my_node", node->get_logger().get_name());
  }
  {
    auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
    EXPECT_STREQ("ns.my_node", node->get_logger().get_name());
  }
  {
    auto node = std::make_shared<rclcpp::Node>("my_node", "ns");
    EXPECT_STREQ("ns.my_node", node->get_logger().get_name());
  }
  {
    auto node = std::make_shared<rclcpp::Node>("my_node", "/my/ns");
    EXPECT_STREQ("my.ns.my_node", node->get_logger().get_name());
  }
  {
    auto node = std::make_shared<rclcpp::Node>("my_node", "my/ns");
    EXPECT_STREQ("my.ns.my_node", node->get_logger().get_name());
  }
}

TEST_F(TestNode, get_clock) {
  auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
  auto ros_clock = node->get_clock();
  EXPECT_NE(nullptr, ros_clock);
  EXPECT_EQ(ros_clock->get_clock_type(), RCL_ROS_TIME);

  const rclcpp::Node & const_node = *node.get();
  EXPECT_NE(nullptr, const_node.get_clock());
}

TEST_F(TestNode, now) {
  auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
  auto clock = node->get_clock();
  auto now_builtin = node->now().nanoseconds();
  auto now_external = clock->now().nanoseconds();
  EXPECT_GE(now_external, now_builtin);
  EXPECT_LT(now_external - now_builtin, 5000000L);
}

TEST_F(TestNode, callback_groups) {
  auto node = std::make_shared<rclcpp::Node>("node", "ns");
  size_t num_callback_groups_in_basic_node = 0;
  node->for_each_callback_group(
    [&num_callback_groups_in_basic_node](rclcpp::CallbackGroup::SharedPtr group)
    {
      (void)group;
      num_callback_groups_in_basic_node++;
    });

  auto group1 = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  size_t num_callback_groups = 0;
  node->for_each_callback_group(
    [&num_callback_groups](rclcpp::CallbackGroup::SharedPtr group)
    {
      (void)group;
      num_callback_groups++;
    });
  EXPECT_EQ(1u + num_callback_groups_in_basic_node, num_callback_groups);

  auto group2 = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  size_t num_callback_groups2 = 0;
  node->for_each_callback_group(
    [&num_callback_groups2](rclcpp::CallbackGroup::SharedPtr group)
    {
      (void)group;
      num_callback_groups2++;
    });
  EXPECT_EQ(2u + num_callback_groups_in_basic_node, num_callback_groups2);
}

// This is tested more thoroughly in node_interfaces/test_node_graph
TEST_F(TestNode, get_entity_names) {
  auto node = std::make_shared<rclcpp::Node>("node", "ns");
  const auto node_names = node->get_node_names();
  EXPECT_NE(
    node_names.end(),
    std::find(node_names.begin(), node_names.end(), node->get_fully_qualified_name()));

  const auto topic_names_and_types = node->get_topic_names_and_types();
  EXPECT_EQ(topic_names_and_types.end(), topic_names_and_types.find("topic"));

  EXPECT_EQ(0u, node->count_publishers("topic"));
  EXPECT_EQ(0u, node->count_subscribers("topic"));

  const auto service_names_and_types = node->get_service_names_and_types();
  EXPECT_EQ(service_names_and_types.end(), service_names_and_types.find("service"));

  EXPECT_EQ(0u, node->count_clients("service"));
  EXPECT_EQ(0u, node->count_services("service"));

  const auto service_names_and_types_by_node =
    node->get_service_names_and_types_by_node("node", "/ns");
  EXPECT_EQ(
    service_names_and_types_by_node.end(),
    service_names_and_types_by_node.find("service"));
}

TEST_F(TestNode, wait_for_graph_event) {
  // Even though this node is only used in the std::thread below, it's here to ensure there is no
  // race condition in its destruction and modification of the node_graph
  auto node = std::make_shared<rclcpp::Node>("node", "ns");

  constexpr std::chrono::seconds timeout(10);
  auto thread_start = std::chrono::steady_clock::now();
  auto thread_completion = thread_start;

  // This runs until the graph is updated
  std::thread graph_event_wait_thread([&thread_completion, node, timeout]() {
      auto event = node->get_graph_event();
      EXPECT_NO_THROW(node->wait_for_graph_change(event, timeout));
      thread_completion = std::chrono::steady_clock::now();
    });

  // Start creating nodes until at least one event triggers in graph_event_wait_thread or until 100
  // nodes have been created (at which point this is a failure)
  std::vector<std::shared_ptr<rclcpp::Node>> nodes;
  while (thread_completion == thread_start && nodes.size() < 100) {
    nodes.emplace_back(std::make_shared<rclcpp::Node>("node"_unq, "ns"));
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  graph_event_wait_thread.join();
  // Nodes will probably only be of size 1
  EXPECT_LT(0u, nodes.size());
  EXPECT_GT(100u, nodes.size());
  EXPECT_NE(thread_start, thread_completion);
  EXPECT_GT(timeout, thread_completion - thread_start);
}

TEST_F(TestNode, create_sub_node_rmw_validate_namespace_error) {
  auto node = std::make_shared<rclcpp::Node>("node", "ns");
  {
    auto mock = mocking_utils::patch_and_return(
      "lib:rclcpp", rmw_validate_namespace, RMW_RET_INVALID_ARGUMENT);

    // reset() is not necessary for this exception, but it handles unused return value warning
    EXPECT_THROW(
      node->create_sub_node("ns").reset(),
      rclcpp::exceptions::RCLInvalidArgument);
  }
  {
    auto mock = mocking_utils::patch_and_return(
      "lib:rclcpp", rmw_validate_namespace, RMW_RET_ERROR);
    EXPECT_THROW(
      node->create_sub_node("ns").reset(),
      rclcpp::exceptions::RCLError);
  }
}
