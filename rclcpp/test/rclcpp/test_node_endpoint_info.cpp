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

#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/event.hpp"
#include "rclcpp/exceptions.hpp"
#include "rclcpp/expand_topic_or_service_name.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_interfaces/node_graph_interface.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/subscription.hpp"

#include "test_msgs/msg/basic_types.hpp"
#include "test_msgs/srv/empty.hpp"

#include "./test_node_fixture.hpp"

void expect_qos_profile_eq(
  const rmw_qos_profile_t & qos1, const rmw_qos_profile_t & qos2, bool is_publisher)
{
  // Depth and history are skipped because they are not retrieved.
  EXPECT_EQ(qos1.reliability, qos2.reliability);
  EXPECT_EQ(qos1.durability, qos2.durability);
  EXPECT_EQ(qos1.deadline.sec, qos2.deadline.sec);
  EXPECT_EQ(qos1.deadline.nsec, qos2.deadline.nsec);
  if (is_publisher) {
    EXPECT_EQ(qos1.lifespan.sec, qos2.lifespan.sec);
    EXPECT_EQ(qos1.lifespan.nsec, qos2.lifespan.nsec);
  }
  EXPECT_EQ(qos1.liveliness, qos2.liveliness);
  EXPECT_EQ(qos1.liveliness_lease_duration.sec, qos2.liveliness_lease_duration.sec);
  EXPECT_EQ(qos1.liveliness_lease_duration.nsec, qos2.liveliness_lease_duration.nsec);
}

namespace
{

constexpr std::chrono::nanoseconds DEFAULT_EVENT_TIMEOUT = std::chrono::seconds(3);

constexpr std::chrono::nanoseconds DEFAULT_EVENT_SLEEP_PERIOD = std::chrono::milliseconds(100);

bool wait_for_event(
  std::shared_ptr<rclcpp::Node> node,
  std::function<bool()> predicate,
  std::chrono::nanoseconds timeout = DEFAULT_EVENT_TIMEOUT,
  std::chrono::nanoseconds sleep_period = DEFAULT_EVENT_SLEEP_PERIOD)
{
  auto start = std::chrono::steady_clock::now();
  std::chrono::nanoseconds time_slept(0);

  bool predicate_result;
  while (!(predicate_result = predicate()) && time_slept < timeout) {
    rclcpp::Event::SharedPtr graph_event = node->get_graph_event();
    node->wait_for_graph_change(graph_event, sleep_period);
    time_slept = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now() - start);
  }
  return predicate_result;
}

}  // namespace

// test that calling get_publishers_info_by_topic and get_subscriptions_info_by_topic
TEST_F(TestNode, get_publishers_subscriptions_info_by_topic) {
  auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
  std::string topic_name = "test_topic_info";
  std::string fq_topic_name = rclcpp::expand_topic_or_service_name(
    topic_name, node->get_name(), node->get_namespace());

  // Lists should be empty
  EXPECT_TRUE(node->get_publishers_info_by_topic(fq_topic_name).empty());
  EXPECT_TRUE(node->get_subscriptions_info_by_topic(fq_topic_name).empty());

  // Add a publisher
  rclcpp::QoSInitialization qos_initialization =
  {
    RMW_QOS_POLICY_HISTORY_KEEP_ALL,
    10
  };
  rmw_qos_profile_t rmw_qos_profile_default =
  {
    RMW_QOS_POLICY_HISTORY_KEEP_ALL,
    10,
    RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
    RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL,
    {1, 12345},
    {20, 9887665},
    RMW_QOS_POLICY_LIVELINESS_MANUAL_BY_TOPIC,
    {5, 23456},
    false
  };
  rclcpp::QoS qos = rclcpp::QoS(qos_initialization, rmw_qos_profile_default);
  auto publisher = node->create_publisher<test_msgs::msg::BasicTypes>(topic_name, qos);
  // Wait for the underlying RMW implementation to catch up with graph changes
  auto topic_is_published =
    [&]() {return node->get_publishers_info_by_topic(fq_topic_name).size() > 0u;};
  ASSERT_TRUE(wait_for_event(node, topic_is_published));
  // List should have one item
  auto publisher_list = node->get_publishers_info_by_topic(fq_topic_name);
  ASSERT_EQ(publisher_list.size(), (size_t)1);
  // Subscription list should be empty
  EXPECT_TRUE(node->get_subscriptions_info_by_topic(fq_topic_name).empty());
  // Verify publisher list has the right data.
  EXPECT_EQ(node->get_name(), publisher_list[0].node_name());
  EXPECT_EQ(node->get_namespace(), publisher_list[0].node_namespace());
  EXPECT_EQ("test_msgs/msg/BasicTypes", publisher_list[0].topic_type());
  EXPECT_EQ(rclcpp::EndpointType::Publisher, publisher_list[0].endpoint_type());
  auto actual_qos_profile = publisher_list[0].qos_profile().get_rmw_qos_profile();
  {
    SCOPED_TRACE("Publisher QOS 1");
    expect_qos_profile_eq(qos.get_rmw_qos_profile(), actual_qos_profile, true);
  }

  // Add a subscription
  rclcpp::QoSInitialization qos_initialization2 =
  {
    RMW_QOS_POLICY_HISTORY_KEEP_LAST,
    0
  };
  rmw_qos_profile_t rmw_qos_profile_default2 =
  {
    RMW_QOS_POLICY_HISTORY_KEEP_LAST,
    0,
    RMW_QOS_POLICY_RELIABILITY_RELIABLE,
    RMW_QOS_POLICY_DURABILITY_VOLATILE,
    {15, 1678},
    {29, 2345},
    RMW_QOS_POLICY_LIVELINESS_AUTOMATIC,
    {5, 23456},
    false
  };
  rclcpp::QoS qos2 = rclcpp::QoS(qos_initialization2, rmw_qos_profile_default2);
  auto callback = [](test_msgs::msg::BasicTypes::ConstSharedPtr msg) {
      (void)msg;
    };
  auto subscriber =
    node->create_subscription<test_msgs::msg::BasicTypes>(topic_name, qos2, callback);
  // Wait for the underlying RMW implementation to catch up with graph changes
  auto topic_is_subscribed =
    [&]() {return node->get_subscriptions_info_by_topic(fq_topic_name).size() > 0u;};
  ASSERT_TRUE(wait_for_event(node, topic_is_subscribed));
  // Both lists should have one item
  publisher_list = node->get_publishers_info_by_topic(fq_topic_name);
  auto subscription_list = node->get_subscriptions_info_by_topic(fq_topic_name);
  EXPECT_EQ(publisher_list.size(), (size_t)1);
  EXPECT_EQ(subscription_list.size(), (size_t)1);

  // Verify publisher and subscription list has the right data.
  EXPECT_EQ(node->get_name(), publisher_list[0].node_name());
  EXPECT_EQ(node->get_namespace(), publisher_list[0].node_namespace());
  EXPECT_EQ("test_msgs/msg/BasicTypes", publisher_list[0].topic_type());
  EXPECT_EQ(rclcpp::EndpointType::Publisher, publisher_list[0].endpoint_type());
  auto publisher_qos_profile = publisher_list[0].qos_profile().get_rmw_qos_profile();
  {
    SCOPED_TRACE("Publisher QOS 2");
    expect_qos_profile_eq(qos.get_rmw_qos_profile(), publisher_qos_profile, true);
  }

  EXPECT_EQ(node->get_name(), subscription_list[0].node_name());
  EXPECT_EQ(node->get_namespace(), subscription_list[0].node_namespace());
  EXPECT_EQ("test_msgs/msg/BasicTypes", subscription_list[0].topic_type());
  EXPECT_EQ(rclcpp::EndpointType::Subscription, subscription_list[0].endpoint_type());
  auto subscription_qos_profile = subscription_list[0].qos_profile().get_rmw_qos_profile();
  {
    SCOPED_TRACE("Subscription QOS");
    expect_qos_profile_eq(qos2.get_rmw_qos_profile(), subscription_qos_profile, false);
  }

  // Error cases
  EXPECT_THROW(
  {
    publisher_list = node->get_publishers_info_by_topic("13");
  }, rclcpp::exceptions::InvalidTopicNameError);
  EXPECT_THROW(
  {
    subscription_list = node->get_subscriptions_info_by_topic("13");
  }, rclcpp::exceptions::InvalidTopicNameError);
}

// test that calling get_clients_info_by_service and get_servers_info_by_service
TEST_F(TestNode, get_clients_servers_info_by_service) {
  auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
  std::string service_name = "test_service_info";
  std::string fq_service_name = rclcpp::expand_topic_or_service_name(
    service_name, node->get_name(), node->get_namespace(), true);

  // Lists should be empty
  EXPECT_TRUE(node->get_clients_info_by_service(fq_service_name).empty());
  EXPECT_TRUE(node->get_servers_info_by_service(fq_service_name).empty());

  // Add a client
  rclcpp::QoSInitialization qos_initialization =
  {
    RMW_QOS_POLICY_HISTORY_KEEP_ALL,
    10
  };
  rmw_qos_profile_t rmw_qos_profile_default =
  {
    RMW_QOS_POLICY_HISTORY_KEEP_ALL,
    10,
    RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
    RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL,
    {1, 12345},
    {20, 9887665},
    RMW_QOS_POLICY_LIVELINESS_MANUAL_BY_TOPIC,
    {5, 23456},
    false
  };
  rclcpp::QoS qos = rclcpp::QoS(qos_initialization, rmw_qos_profile_default);
  auto client = node->create_client<test_msgs::srv::Empty>(service_name, qos);

  // Wait for the underlying RMW implementation to catch up with graph changes
  auto client_is_generated =
    [&]() {return node->get_clients_info_by_service(fq_service_name).size() == 1u;};
  ASSERT_TRUE(wait_for_event(node, client_is_generated));

  // List should have one item
  auto clients_info = node->get_clients_info_by_service(fq_service_name);
  ASSERT_EQ(clients_info.size(), (size_t) 1);
  // Server list should be empty
  EXPECT_TRUE(node->get_servers_info_by_service(fq_service_name).empty());

  // Verify client info has the right data.
  EXPECT_EQ(node->get_name(), clients_info[0].node_name());
  EXPECT_EQ(node->get_namespace(), clients_info[0].node_namespace());
  EXPECT_EQ("test_msgs/srv/Empty", clients_info[0].service_type());
  EXPECT_EQ(rclcpp::EndpointType::Client, clients_info[0].endpoint_type());
  EXPECT_TRUE(clients_info[0].endpoint_count() == 1 || clients_info[0].endpoint_count() == 2);
  for(size_t i = 0; i < clients_info[0].endpoint_count(); i++) {
    auto qos_profile = clients_info[0].qos_profiles()[i].get_rmw_qos_profile();
    expect_qos_profile_eq(qos.get_rmw_qos_profile(), qos_profile, false);
  }

  // Add a service server
  rclcpp::QoSInitialization qos_initialization2 =
  {
    RMW_QOS_POLICY_HISTORY_KEEP_LAST,
    0
  };
  rmw_qos_profile_t rmw_qos_profile_default2 =
  {
    RMW_QOS_POLICY_HISTORY_KEEP_LAST,
    0,
    RMW_QOS_POLICY_RELIABILITY_RELIABLE,
    RMW_QOS_POLICY_DURABILITY_VOLATILE,
    {15, 1678},
    {29, 2345},
    RMW_QOS_POLICY_LIVELINESS_AUTOMATIC,
    {5, 23456},
    false
  };
  rclcpp::QoS qos2 = rclcpp::QoS(qos_initialization2, rmw_qos_profile_default2);
  auto callback = [](test_msgs::srv::Empty_Request::ConstSharedPtr req,
    test_msgs::srv::Empty_Response::ConstSharedPtr resp) {
      (void)req;
      (void)resp;
    };
  auto server = node->create_service<test_msgs::srv::Empty>(service_name, callback, qos2);
  // Wait for the underlying RMW implementation to catch up with graph changes
  auto server_is_generated =
    [&]() {return node->get_servers_info_by_service(fq_service_name).size() == 1u;};
  ASSERT_TRUE(wait_for_event(node, server_is_generated));

  // List should have one item
  auto servers_info = node->get_servers_info_by_service(fq_service_name);
  ASSERT_EQ(servers_info.size(), (size_t) 1);
  // Verify server info has the right data.
  EXPECT_EQ(node->get_name(), servers_info[0].node_name());
  EXPECT_EQ(node->get_namespace(), servers_info[0].node_namespace());
  EXPECT_EQ("test_msgs/srv/Empty", servers_info[0].service_type());
  EXPECT_EQ(rclcpp::EndpointType::Server, servers_info[0].endpoint_type());
  EXPECT_TRUE(servers_info[0].endpoint_count() == 1 || servers_info[0].endpoint_count() == 2);
  for(size_t i = 0; i < servers_info[0].endpoint_count(); i++) {
    auto qos_profile = servers_info[0].qos_profiles()[i].get_rmw_qos_profile();
    expect_qos_profile_eq(qos2.get_rmw_qos_profile(), qos_profile, false);
  }

  // Error cases
  EXPECT_THROW(
  {
    clients_info = node->get_clients_info_by_service("13");
  }, rclcpp::exceptions::InvalidServiceNameError);
  EXPECT_THROW(
  {
    servers_info = node->get_servers_info_by_service("13");
  }, rclcpp::exceptions::InvalidServiceNameError);
}
