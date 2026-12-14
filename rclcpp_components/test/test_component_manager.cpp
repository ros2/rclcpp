// Copyright 2019 Open Source Robotics Foundation, Inc.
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
#include <thread>

#include <filesystem>
#include <memory>

#include "rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp"
#include "rclcpp_components/component_manager.hpp"

#include "rcpputils/filesystem_helper.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/utilities.hpp"

class TestComponentManager : public ::testing::Test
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
};

TEST_F(TestComponentManager, get_component_resources_invalid)
{
  auto exec = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  auto manager = std::make_shared<rclcpp_components::ComponentManager>(exec);

  EXPECT_THROW(
    manager->get_component_resources("invalid_package"),
    rclcpp_components::ComponentManagerException);
}

TEST_F(TestComponentManager, get_component_resources_valid)
{
  auto exec = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  auto manager = std::make_shared<rclcpp_components::ComponentManager>(exec);

  auto resources = manager->get_component_resources("rclcpp_components");
  EXPECT_EQ(3u, resources.size());

  EXPECT_EQ("test_rclcpp_components::TestComponentFoo", resources[0].first);
  EXPECT_EQ("test_rclcpp_components::TestComponentBar", resources[1].first);
  EXPECT_EQ("test_rclcpp_components::TestComponentNoNode", resources[2].first);

  namespace fs = std::filesystem;
  EXPECT_TRUE(fs::exists(fs::path(resources[0].second)));
  EXPECT_TRUE(fs::exists(fs::path(resources[1].second)));
  EXPECT_TRUE(fs::exists(fs::path(resources[2].second)));
}

TEST_F(TestComponentManager, create_component_factory_valid)
{
  auto exec = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  auto manager = std::make_shared<rclcpp_components::ComponentManager>(exec);

  auto resources = manager->get_component_resources("rclcpp_components");
  EXPECT_EQ(3u, resources.size());

  // Repeated loading should reuse existing class loader and not throw.
  EXPECT_NO_THROW(auto factory = manager->create_component_factory(resources[0]););
  EXPECT_NO_THROW(auto factory = manager->create_component_factory(resources[0]););

  for (const auto & resource : resources) {
    auto factory = manager->create_component_factory(resource);
    EXPECT_NE(nullptr, factory);
  }
}

TEST_F(TestComponentManager, create_component_factory_invalid)
{
  auto exec = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  auto manager = std::make_shared<rclcpp_components::ComponentManager>(exec);

  // Test invalid library
  EXPECT_THROW(
    manager->create_component_factory({"foo_class", "invalid_library.so"}),
    rclcpp_components::ComponentManagerException);

  // Test valid library with invalid class
  auto component_resources = manager->get_component_resources("rclcpp_components");
  auto factory = manager->create_component_factory({"foo_class", component_resources[0].second});
  EXPECT_EQ(nullptr, factory);

  // Test improperly formed resources file
  EXPECT_THROW(
    auto resources = manager->get_component_resources("invalid_rclcpp_components"),
    rclcpp_components::ComponentManagerException);
}

namespace
{
struct SlowNodeState
{
  std::atomic_bool started{false};
  std::atomic_bool release{false};
  std::atomic_bool finished{false};
  std::atomic_int calls{0};
  std::atomic_bool destroyed{false};
  std::atomic_bool destroyed_while_running{false};
};

class SlowNode : public rclcpp::Node
{
public:
  explicit SlowNode(std::shared_ptr<SlowNodeState> state)
  : Node("slow_node"), state_(state)
  {
    timer_ = create_wall_timer(
      std::chrono::milliseconds(1), [state]() {
        ++state->calls;
        state->started = true;
        while (!state->release) {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        state->finished = true;
      });
  }

  ~SlowNode() override
  {
    state_->destroyed_while_running = state_->started && !state_->finished;
    state_->destroyed = true;
  }

private:
  std::shared_ptr<SlowNodeState> state_;
  rclcpp::TimerBase::SharedPtr timer_;
};

class UnloadingComponentManager : public rclcpp_components::ComponentManager
{
public:
  using rclcpp_components::ComponentManager::ComponentManager;

  void add(uint64_t node_id, std::shared_ptr<rclcpp::Node> node)
  {
    node_wrappers_[node_id] = rclcpp_components::NodeInstanceWrapper(
      node, [](const std::shared_ptr<void> & instance) {
        return std::static_pointer_cast<rclcpp::Node>(instance)->get_node_base_interface();
      });
    add_node_to_executor(node_id);
  }

  bool unload(uint64_t node_id)
  {
    auto request = std::make_shared<UnloadNode::Request>();
    request->unique_id = node_id;
    auto response = std::make_shared<UnloadNode::Response>();
    on_unload_node(std::make_shared<rmw_request_id_t>(), request, response);
    return response->success;
  }
};

bool wait_for(const std::function<bool()> & condition)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!condition() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return condition();
}

template<typename ExecutorT>
void unload_during_callback()
{
  auto exec = std::make_shared<ExecutorT>(rclcpp::ExecutorOptions(), 4u);
  auto manager = std::make_shared<UnloadingComponentManager>(exec);
  exec->add_node(manager);
  std::thread spinner([exec]() {exec->spin();});

  auto state = std::make_shared<SlowNodeState>();
  manager->add(1u, std::make_shared<SlowNode>(state));
  EXPECT_TRUE(wait_for([&]() {return state->started.load();}));

  // The unload returns without waiting for the callback, and without destroying the component
  EXPECT_TRUE(manager->unload(1u));
  EXPECT_FALSE(state->destroyed);

  state->release = true;
  EXPECT_TRUE(wait_for([&]() {return state->destroyed.load();}));
  EXPECT_FALSE(state->destroyed_while_running);
  EXPECT_EQ(state->calls, 1);

  exec->cancel();
  spinner.join();
}
}  // namespace

TEST_F(TestComponentManager, unload_during_callback_multi_threaded)
{
  unload_during_callback<rclcpp::executors::MultiThreadedExecutor>();
}

TEST_F(TestComponentManager, unload_during_callback_events_cbg)
{
  unload_during_callback<rclcpp::executors::EventsCBGExecutor>();
}

TEST_F(TestComponentManager, unload_idle_component_destroys_it_at_once)
{
  auto exec = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  auto manager = std::make_shared<UnloadingComponentManager>(exec);
  auto state = std::make_shared<SlowNodeState>();
  manager->add(1u, std::make_shared<SlowNode>(state));
  EXPECT_TRUE(manager->unload(1u));
  EXPECT_TRUE(state->destroyed);
}
