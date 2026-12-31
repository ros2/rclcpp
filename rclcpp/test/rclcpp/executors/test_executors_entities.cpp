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
#include <future>
#include <memory>
#include <string>
#include <thread>

#include "rclcpp/callback_group.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp/subscription_base.hpp"
#include "rclcpp/subscription_options.hpp"
#include "rclcpp/utilities.hpp"

#include "test_msgs/msg/empty.hpp"
#include "test_msgs/srv/empty.hpp"

#include "./executor_types.hpp"
#include "./test_executors_fixture.hpp"

using namespace std::chrono_literals;

TYPED_TEST_SUITE(TestExecutors, ExecutorTypes, ExecutorTypeNames);

TYPED_TEST(TestExecutors, releaseOwnershipEntityAfterSpinningCancel)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;

  auto future = std::async(std::launch::async, [&executor] {executor.spin();});

  auto node = std::make_shared<rclcpp::Node>("test_node");
  auto callback = [](
    const test_msgs::srv::Empty::Request::SharedPtr, test_msgs::srv::Empty::Response::SharedPtr) {
    };
  auto server = node->create_service<test_msgs::srv::Empty>("test_service", callback);
  while (!executor.is_spinning()) {
    std::this_thread::sleep_for(50ms);
  }
  executor.add_node(node);
  std::this_thread::sleep_for(50ms);
  executor.cancel();
  std::future_status future_status = future.wait_for(1s);
  EXPECT_EQ(future_status, std::future_status::ready);

  EXPECT_EQ(server.use_count(), 1);
}

TYPED_TEST(TestExecutors, testRaceDropCallbackGroupFromSecondThread)
{
  using ExecutorType = TypeParam;

  // Create an executor
  ExecutorType executor;
  executor.add_node(this->node);

  // Start spinning
  auto executor_thread = std::thread(
    [&executor]() {
      executor.spin();
    });

  // As the problem is a race, we do this multiple times,
  // to raise our chances of hitting the problem
  for (size_t i = 0; i < 10; i++) {
    auto cg = this->node->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);
    auto timer = this->node->create_timer(1s, [] {}, cg);
    // sleep a bit, so that the spin thread can pick up the callback group
    // and add it to the executor
    std::this_thread::sleep_for(5ms);

    // At this point the callbackgroup should be used within the waitset of the executor
    // as we leave the scope, the reference to cg will be dropped.
    // If the executor has a race, we will experience a segfault at this point.
  }

  executor.cancel();
  executor_thread.join();
}

TYPED_TEST(TestExecutors, dropSomeTimer)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;

  auto node = std::make_shared<rclcpp::Node>("test_node");

  bool timer1_works = false;
  bool timer2_works = false;

  auto timer1 = node->create_timer(std::chrono::milliseconds(10), [&timer1_works]() {
        timer1_works = true;
  });
  auto timer2 = node->create_timer(std::chrono::milliseconds(10), [&timer2_works]() {
        timer2_works = true;
  });

  executor.add_node(node);

  // first let's make sure that both timers work
  auto max_end_time = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  while(!timer1_works || !timer2_works) {
    // let the executor pick up the node and the timers
    executor.spin_all(std::chrono::milliseconds(10));

    const auto cur_time = std::chrono::steady_clock::now();
    ASSERT_LT(cur_time, max_end_time);
  }

  // delete timer 2. Note, the executor uses an unordered map internally, to order
  // the entities added to the rcl waitset therefore the order is kind of undefined,
  // and this test may be flaky. In case it triggers, something is most likely
  // really broken.
  timer2.reset();

  timer1_works = false;
  timer2_works = false;
  max_end_time = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  while(!timer1_works && !timer2_works) {
    // let the executor pick up the node and the timers
    executor.spin_all(std::chrono::milliseconds(10));

    const auto cur_time = std::chrono::steady_clock::now();
    ASSERT_LT(cur_time, max_end_time);
  }

  ASSERT_TRUE(timer1_works || timer2_works);
}

TYPED_TEST(TestExecutors, dropSomeNodeWithTimer)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;

  auto node1 = std::make_shared<rclcpp::Node>("test_node_1");
  auto node2 = std::make_shared<rclcpp::Node>("test_node_2");

  bool timer1_works = false;
  bool timer2_works = false;

  auto timer1 = node1->create_timer(std::chrono::milliseconds(10), [&timer1_works]() {
        timer1_works = true;
  });
  auto timer2 = node2->create_timer(std::chrono::milliseconds(10), [&timer2_works]() {
        timer2_works = true;
  });

  executor.add_node(node1);
  executor.add_node(node2);

  // first let's make sure that both timers work
  auto max_end_time = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  while(!timer1_works || !timer2_works) {
    // let the executor pick up the node and the timers
    executor.spin_all(std::chrono::milliseconds(10));

    const auto cur_time = std::chrono::steady_clock::now();
    ASSERT_LT(cur_time, max_end_time);
  }

  // delete node 1.
  node1 = nullptr;

  timer2_works = false;
  max_end_time = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  while(!timer2_works) {
    // let the executor pick up the node and the timer
    executor.spin_all(std::chrono::milliseconds(10));

    const auto cur_time = std::chrono::steady_clock::now();
    ASSERT_LT(cur_time, max_end_time);
  }

  ASSERT_TRUE(timer2_works);
}

TYPED_TEST(TestExecutors, dropSomeSubscription)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;

  auto node = std::make_shared<rclcpp::Node>("test_node");

  bool sub1_works = false;
  bool sub2_works = false;

  auto sub1 = node->create_subscription<test_msgs::msg::Empty>("/test_drop", 10,
      [&sub1_works](const test_msgs::msg::Empty &) {
        sub1_works = true;
  });
  auto sub2 = node->create_subscription<test_msgs::msg::Empty>("/test_drop", 10,
      [&sub2_works](const test_msgs::msg::Empty &) {
        sub2_works = true;
  });

  auto pub = node->create_publisher<test_msgs::msg::Empty>("/test_drop", 10);

  executor.add_node(node);

  // first let's make sure that both timers work
  auto max_end_time = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  while(!sub1_works || !sub2_works) {
    pub->publish(test_msgs::msg::Empty());

    // let the executor pick up the node and the timers
    executor.spin_all(std::chrono::milliseconds(10));

    const auto cur_time = std::chrono::steady_clock::now();
    ASSERT_LT(cur_time, max_end_time);
  }

  // delete subscription 2. Note, the executor uses an unordered map internally, to order
  // the entities added to the rcl waitset therefore the order is kind of undefined,
  // and this test may be flaky. In case it triggers, something is most likely
  // really broken.
  sub2.reset();

  sub1_works = false;
  sub2_works = false;
  max_end_time = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  while(!sub1_works && !sub2_works) {
    pub->publish(test_msgs::msg::Empty());

    // let the executor pick up the node and the timers
    executor.spin_all(std::chrono::milliseconds(10));

    const auto cur_time = std::chrono::steady_clock::now();
    ASSERT_LT(cur_time, max_end_time);
  }

  ASSERT_TRUE(sub1_works || sub2_works);
}

TYPED_TEST(TestExecutors, dropSomeNodesWithSubscription)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;

  auto node = std::make_shared<rclcpp::Node>("test_node");
  auto node1 = std::make_shared<rclcpp::Node>("test_node_1");
  auto node2 = std::make_shared<rclcpp::Node>("test_node_2");

  bool sub1_works = false;
  bool sub2_works = false;

  auto sub1 = node1->create_subscription<test_msgs::msg::Empty>("/test_drop", 10,
      [&sub1_works](const test_msgs::msg::Empty &) {
        sub1_works = true;
  });
  auto sub2 = node2->create_subscription<test_msgs::msg::Empty>("/test_drop", 10,
      [&sub2_works](const test_msgs::msg::Empty &) {
        sub2_works = true;
  });

  auto pub = node->create_publisher<test_msgs::msg::Empty>("/test_drop", 10);

  executor.add_node(node);
  executor.add_node(node1);
  executor.add_node(node2);

  // first let's make sure that both subscribers work
  auto max_end_time = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  while(!sub1_works || !sub2_works) {
    pub->publish(test_msgs::msg::Empty());

    // let the executor pick up the node and the timers
    executor.spin_all(std::chrono::milliseconds(10));

    const auto cur_time = std::chrono::steady_clock::now();
    ASSERT_LT(cur_time, max_end_time);
  }

  // delete node 2.
  node2 = nullptr;

  sub1_works = false;
  max_end_time = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  while(!sub1_works) {
    pub->publish(test_msgs::msg::Empty());

    // let the executor pick up the node and the timers
    executor.spin_all(std::chrono::milliseconds(10));

    const auto cur_time = std::chrono::steady_clock::now();
    ASSERT_LT(cur_time, max_end_time);
  }

  ASSERT_TRUE(sub1_works);
}

TYPED_TEST(TestExecutors, dropSubscriptionDuringCallback)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;


  auto node = std::make_shared<rclcpp::Node>("test_node");

  bool sub1_works = false;
  bool sub2_works = false;

  auto cbg = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, true);
  rclcpp::SubscriptionOptions sub_ops;
  sub_ops.callback_group = cbg;

  rclcpp::SubscriptionBase::SharedPtr sub1;
  rclcpp::SubscriptionBase::SharedPtr sub2;

  // Note, the executor uses an unordered map internally, to order
  // the entities added to the rcl waitset therefore the order of the subscriptions
  // is kind of undefined. Therefore each sub deletes the other one.
  sub1 = node->create_subscription<test_msgs::msg::Empty>("/test_drop", 10,
      [&sub1_works, &sub2](const test_msgs::msg::Empty &) {
        sub1_works = true;
        // delete the other subscriber
        sub2.reset();
  }, sub_ops);
  sub2 = node->create_subscription<test_msgs::msg::Empty>("/test_drop", 10,
      [&sub2_works, &sub1](const test_msgs::msg::Empty &) {
        sub2_works = true;
        // delete the other subscriber
        sub1.reset();
  }, sub_ops);

  auto pub = node->create_publisher<test_msgs::msg::Empty>("/test_drop", 10);

  // wait for both subs to be connected
  auto max_end_time = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
  while ((sub1->get_publisher_count() == 0) || (sub2->get_publisher_count() == 0)) {
    const auto cur_time = std::chrono::steady_clock::now();
    ASSERT_LT(cur_time, max_end_time);
  }

  executor.add_node(node);

  // publish some messages, until one subscriber fired. As both subscribers are
  // connected to the same topic, they should fire in the same wait.
  max_end_time = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  while (!sub1_works && !sub2_works) {
    pub->publish(test_msgs::msg::Empty());

    // let the executor pick up the node and the timers
    executor.spin_all(std::chrono::milliseconds(10));

    const auto cur_time = std::chrono::steady_clock::now();
    ASSERT_LT(cur_time, max_end_time);
  }

  // only one subscriber must have worked, as the other
  // one was deleted during the callback
  ASSERT_TRUE(!sub1_works || !sub2_works);
}

// Check if services work as expected
TYPED_TEST(TestExecutors, testService)
{
  using ExecutorType = TypeParam;

  ExecutorType executor;
  executor.add_node(this->node);

  bool spin_exited = false;

  rclcpp::Node::SharedPtr node = this->node;

  const std::string service_name("/test/test_service");

  using Service = test_msgs::srv::Empty;

  std::atomic<bool> gotCallback = false;

  auto service_cb = [&gotCallback](const std::shared_ptr<Service::Request>/*request*/,
    std::shared_ptr<Service::Response>/*response*/)
    {
      gotCallback = true;
    };

  auto service = node->create_service<Service>(service_name, service_cb, rclcpp::ServicesQoS());

  // Long timeout
  std::thread spinner([&spin_exited, &executor]() {
      executor.spin();
      spin_exited = true;
    });

  std::this_thread::sleep_for(1ms);

  const std::shared_ptr<Service::Request> req = std::make_shared<Service::Request>();

  auto client = node->create_client<Service>(service_name);

  EXPECT_TRUE(client->wait_for_service(30ms));

  auto handle = client->async_send_request(req);

  auto retCode = handle.wait_for(500ms);
  EXPECT_EQ(retCode, std::future_status::ready);

  EXPECT_TRUE(gotCallback);

  // Force interruption
  rclcpp::shutdown();

  // Give it time to exit
  auto start = std::chrono::steady_clock::now();
  while (!spin_exited && (std::chrono::steady_clock::now() - start) < 1s) {
    std::this_thread::sleep_for(1ms);
  }

  EXPECT_TRUE(spin_exited);
  spinner.join();
}
