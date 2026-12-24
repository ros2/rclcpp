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

#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

#include "rclcpp/callback_group.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/utilities.hpp"
#include "scheduler.hpp"

namespace
{
using rclcpp::CallbackGroupType;
using rclcpp::executors::cbg_executor::CBGScheduler;
using rclcpp::executors::cbg_executor::GlobalEventIdProvider;

struct FakeCallbackGroupHandle final : public CBGScheduler::CallbackGroupHandle
{
  std::string name;
  std::deque<std::string> items;

  FakeCallbackGroupHandle(CBGScheduler & scheduler, CallbackGroupType type, std::string handle_name)
  : CallbackGroupHandle(scheduler, type), name(std::move(handle_name))
  {
  }

  std::function<void(size_t)> get_ready_callback_for_entity(
    const rclcpp::SubscriptionBase::WeakPtr &) final {return {};}
  std::function<void(std::function<void()>)> get_ready_callback_for_entity(
    const rclcpp::TimerBase::WeakPtr &) final {return {};}
  std::function<void(size_t)> get_ready_callback_for_entity(
    const rclcpp::ClientBase::WeakPtr &) final {return {};}
  std::function<void(size_t)> get_ready_callback_for_entity(
    const rclcpp::ServiceBase::WeakPtr &) final {return {};}
  std::function<void(size_t, int)> get_ready_callback_for_entity(
    const rclcpp::Waitable::WeakPtr &) final {return {};}
  std::function<void(size_t)> get_ready_callback_for_entity(
    const CBGScheduler::CallbackEventType &) final {return {};}

  void push_item(std::string item)
  {
    add_ready_entity([&]() {
        items.push_back(std::move(item));
      });
  }

  std::optional<CBGScheduler::ExecutableEntity> pop_next()
  {
    std::lock_guard<std::mutex> lock(ready_mutex);
    if (items.empty()) {
      mark_as_skipped();
      return std::nullopt;
    }
    items.pop_front();
    mark_as_executing();
    return CBGScheduler::ExecutableEntity{[]() {}, this};
  }

  bool has_ready_entities() const final
  {
    return !items.empty();
  }
};

class FakeCBGScheduler final : public CBGScheduler
{
public:
  FakeCBGScheduler()
  : CBGScheduler([]() {})
  {
  }

  FakeCallbackGroupHandle * add_named_group(
    const rclcpp::CallbackGroup::SharedPtr & callback_group,
    std::string name)
  {
    next_name_ = std::move(name);
    return static_cast<FakeCallbackGroupHandle *>(add_callback_group(callback_group));
  }

  bool ready_queue_empty()
  {
    std::lock_guard<std::mutex> lock(ready_callback_groups_mutex);
    return ready_callback_groups.empty();
  }

private:
  std::string next_name_;

  std::unique_ptr<CallbackGroupHandle> get_handle_for_callback_group(
    const rclcpp::CallbackGroup::SharedPtr & callback_group) final
  {
    return std::make_unique<FakeCallbackGroupHandle>(*this, callback_group->type(), next_name_);
  }

  ExecutableEntityWithInfo get_next_ready_entity_intern() final
  {
    while (!ready_callback_groups.empty()) {
      auto * cbg = static_cast<FakeCallbackGroupHandle *>(ready_callback_groups.front());
      ready_callback_groups.pop_front();
      cbg->in_queue = false;

      auto ret = cbg->pop_next();
      if (cbg->get_type() == CallbackGroupType::Reentrant) {
        std::lock_guard<std::mutex> lock(cbg->get_ready_mutex());
        if (cbg->has_ready_entities()) {
          ready_callback_groups.push_back(cbg);
          cbg->in_queue = true;
        }
      }
      if (ret) {
        return ExecutableEntityWithInfo{std::move(ret), !ready_callback_groups.empty()};
      }
    }
    return ExecutableEntityWithInfo{std::nullopt, false};
  }

  ExecutableEntityWithInfo get_next_ready_entity_intern(
    GlobalEventIdProvider::MonotonicId) final
  {
    return get_next_ready_entity_intern();
  }
};
}  // namespace

class TestEventsCBGExecutorScheduler : public testing::Test
{
protected:
  static void SetUpTestCase() {rclcpp::init(0, nullptr);}

  static void TearDownTestCase() {rclcpp::shutdown();}
};

/*
 * Regression test for https://github.com/ros2/rclcpp/issues/3491.
 *
 * When a reentrant callback group loses its last ready entity between
 * mark_as_executed() releasing ready_mutex and callback_group_ready()
 * acquiring ready_callback_groups_mutex, callback_group_ready() must not
 * enqueue the empty group or leave it holding a stale slot ahead of other
 * groups that become ready before it receives new work.
 */
TEST_F(TestEventsCBGExecutorScheduler, empty_reentrant_group_is_not_enqueued)
{
  auto node = std::make_shared<rclcpp::Node>("test_events_cbg_executor_scheduler");
  auto cbg_h = node->create_callback_group(CallbackGroupType::Reentrant);
  auto cbg_g = node->create_callback_group(CallbackGroupType::Reentrant);

  FakeCBGScheduler scheduler;
  auto * handle_h = scheduler.add_named_group(cbg_h, "H");
  auto * handle_g = scheduler.add_named_group(cbg_g, "G");

  // Simulate a stale callback_group_ready() call arriving after another worker
  // already popped the last ready entity from H.
  scheduler.callback_group_ready(handle_h, false);
  EXPECT_TRUE(scheduler.ready_queue_empty());
  EXPECT_FALSE(handle_h->in_queue);

  // When G becomes ready before new work arrives for H, G must be dispatched first.
  handle_g->push_item("g1");
  handle_h->push_item("h2");

  auto first = scheduler.get_next_ready_entity();
  ASSERT_TRUE(first.entity.has_value());
  EXPECT_EQ(static_cast<FakeCallbackGroupHandle *>(first.entity->callback_handle)->name, "G");

  auto second = scheduler.get_next_ready_entity();
  ASSERT_TRUE(second.entity.has_value());
  EXPECT_EQ(static_cast<FakeCallbackGroupHandle *>(second.entity->callback_handle)->name, "H");
}
