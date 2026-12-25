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

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>

#include "rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp"
#include "rclcpp/node.hpp"

#include "../../utils/address_reuse.hpp"

using namespace std::chrono_literals;

using address_reuse::CountingWaitable;
using address_reuse::ObjectSlot;
using rclcpp::executors::EventsCBGExecutor;

// The executor doesn't look at its callback groups between the destruction of an entity and the
// creation of the next one, as it is not spinning.
class TestEventsCBGExecutorAddressReuse : public ::testing::Test
{
public:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}

  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(TestEventsCBGExecutorAddressReuse, waitable_at_reused_address_is_registered)
{
  ObjectSlot<CountingWaitable> slot;
  auto node = std::make_shared<rclcpp::Node>("node");
  auto node_waitables = node->get_node_waitables_interface();
  auto first = slot.emplace();
  const rclcpp::Waitable * address = first.get();
  node_waitables->add_waitable(first, nullptr);
  EventsCBGExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(first->has_callback());
  first->trigger();
  executor.spin_all(1s);
  ASSERT_EQ(1u, first->execute_count);
  first.reset();
  ASSERT_TRUE(slot.empty());

  auto second = slot.emplace();
  ASSERT_EQ(address, static_cast<const rclcpp::Waitable *>(second.get()));
  node_waitables->add_waitable(second, nullptr);
  executor.spin_all(1s);
  ASSERT_TRUE(second->has_callback());
  second->trigger();
  executor.spin_all(1s);
  EXPECT_EQ(1u, second->execute_count);
}

TEST_F(TestEventsCBGExecutorAddressReuse, timer_at_reused_address_is_registered)
{
  using TimerT = rclcpp::WallTimer<std::function<void()>>;
  ObjectSlot<TimerT> slot;
  std::atomic_size_t calls{0};
  auto context = rclcpp::contexts::get_global_default_context();
  auto node = std::make_shared<rclcpp::Node>("node");
  auto node_timers = node->get_node_timers_interface();
  auto first = slot.emplace(1h, []() {}, context);
  const rclcpp::TimerBase * address = first.get();
  node_timers->add_timer(first, nullptr);
  EventsCBGExecutor executor;
  executor.add_node(node);
  executor.spin_all(1s);
  first.reset();
  ASSERT_TRUE(slot.empty());

  auto second = slot.emplace(1ms, [&calls]() {++calls;}, context);
  ASSERT_EQ(address, static_cast<const rclcpp::TimerBase *>(second.get()));
  node_timers->add_timer(second, nullptr);
  const auto end = std::chrono::steady_clock::now() + 5s;
  while (calls == 0 && std::chrono::steady_clock::now() < end) {
    executor.spin_some(10ms);
  }
  EXPECT_GT(calls, 0u);
}
