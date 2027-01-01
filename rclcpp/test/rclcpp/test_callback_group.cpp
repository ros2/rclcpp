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

#include <functional>
#include <memory>
#include <vector>

#include "rclcpp/callback_group.hpp"
#include "rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp/waitable.hpp"

class TestWaitable : public rclcpp::Waitable
{
public:
  void add_to_wait_set(rcl_wait_set_t &) override {}
  bool is_ready(const rcl_wait_set_t &) override {return false;}

  std::shared_ptr<void> take_data() override {return nullptr;}
  void execute(const std::shared_ptr<void> &) override {}

  void set_on_ready_callback(std::function<void(size_t, int)>) override
  {
    if (on_set) {
      on_set();
    }
  }
  void clear_on_ready_callback() override
  {
    if (on_clear) {
      on_clear();
    }
  }

  std::shared_ptr<void> take_data_by_entity_id(size_t) override {return nullptr;}

  std::vector<std::shared_ptr<rclcpp::TimerBase>> get_timers() const override
  {
    return {};
  }

  std::function<void()> on_set;
  std::function<void()> on_clear;
};

class TestCallbackGroup : public ::testing::Test
{
protected:
  // Uses the same deleter as rclcpp_action::create_server() and create_client()
  static std::shared_ptr<TestWaitable> create_waitable(
    const rclcpp::Node::SharedPtr & node, const rclcpp::CallbackGroup::SharedPtr & group,
    bool & deleted)
  {
    auto node_waitables = node->get_node_waitables_interface();
    auto deleter = [&deleted, node_waitables, group](TestWaitable * ptr) {
        std::shared_ptr<TestWaitable> fake_shared_ptr(ptr, [](TestWaitable *) {});
        node_waitables->remove_waitable(fake_shared_ptr, group);
        delete ptr;
        deleted = true;
      };
    std::shared_ptr<TestWaitable> waitable(new TestWaitable, deleter);
    node_waitables->add_waitable(waitable, group);
    return waitable;
  }

  static void SetUpTestCase() {rclcpp::init(0, nullptr);}

  static void TearDownTestCase() {rclcpp::shutdown();}
};

/*
 * Another thread may release an entity while collect_all_ptrs() holds a temporary shared_ptr
 * to it, which makes the temporary the last owner. The deleters of action servers and clients
 * then call remove_waitable() on the same callback group.
 *
 * Releasing the owner from within the callback gives the same order without a second thread.
 * If the deleter runs with the mutex of the group held, this test deadlocks and times out.
 */
TEST_F(TestCallbackGroup, collect_all_ptrs_destroys_last_owner_of_waitable)
{
  auto node = std::make_shared<rclcpp::Node>("node", "ns");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  bool deleted = false;
  auto waitable = create_waitable(node, group, deleted);

  size_t collected = 0;
  group->collect_all_ptrs(
    [](const rclcpp::SubscriptionBase::SharedPtr &) {},
    [](const rclcpp::ServiceBase::SharedPtr &) {},
    [](const rclcpp::ClientBase::SharedPtr &) {},
    [](const rclcpp::TimerBase::SharedPtr &) {},
    [&](const rclcpp::Waitable::SharedPtr & ptr) {
      ++collected;
      EXPECT_EQ(waitable, ptr);
      waitable.reset();
      EXPECT_FALSE(deleted);
    });

  EXPECT_EQ(1u, collected);
  EXPECT_TRUE(deleted);
}

/*
 * Same as above, but for the functions that search for an entity, which also hold a temporary
 * shared_ptr to every entity that does not match.
 */
TEST_F(TestCallbackGroup, find_waitable_ptrs_if_destroys_last_owner_of_waitable)
{
  auto node = std::make_shared<rclcpp::Node>("node", "ns");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  bool deleted = false;
  auto waitable = create_waitable(node, group, deleted);

  auto found = group->find_waitable_ptrs_if(
    [&](const rclcpp::Waitable::SharedPtr & ptr) {
      EXPECT_EQ(waitable, ptr);
      waitable.reset();
      EXPECT_FALSE(deleted);
      return false;
    });

  EXPECT_EQ(nullptr, found);
  EXPECT_TRUE(deleted);
}

/*
 * Same as above, but through EventsCBGExecutor::remove_node(), as done on shutdown. For a
 * waitable in a group other than the default one, remove_waitable() also locks the mutex that
 * NodeBase::for_each_callback_group() holds.
 */
TEST_F(TestCallbackGroup, events_cbg_executor_remove_node_destroys_last_owner_of_waitable)
{
  auto node = std::make_shared<rclcpp::Node>("node", "ns");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  bool deleted = false;
  auto waitable = create_waitable(node, group, deleted);

  rclcpp::executors::EventsCBGExecutor executor;
  executor.add_node(node);
  waitable->on_clear = [&waitable]() {waitable.reset();};
  ASSERT_FALSE(deleted);

  executor.remove_node(node);
  EXPECT_TRUE(deleted);
}

/*
 * Same as above, but while the executor picks up the entities of a node, which also happens
 * without a shutdown.
 */
TEST_F(TestCallbackGroup, events_cbg_executor_add_node_destroys_last_owner_of_waitable)
{
  auto node = std::make_shared<rclcpp::Node>("node", "ns");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  bool deleted = false;
  auto waitable = create_waitable(node, group, deleted);
  waitable->on_set = [&waitable]() {waitable.reset();};

  rclcpp::executors::EventsCBGExecutor executor;
  executor.add_node(node);
  EXPECT_TRUE(deleted);
}
