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

// Entities are created by a library which is then unloaded, while references to them remain in
// the callback group and executor. Releasing these must not run code of the unloaded library.
//
// This test must not instantiate any template for test_msgs, otherwise the code of the entities
// would remain available after the library has been unloaded.

#include <gtest/gtest.h>

#include <chrono>
#include <condition_variable>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <tuple>
#include <vector>

#include "rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/experimental/executors/events_executor/events_executor.hpp"
#include "rclcpp/experimental/timers_manager.hpp"
#include "rclcpp/node.hpp"

#include "rcpputils/compile_warnings.hpp"
#include "rcpputils/shared_library.hpp"

RCPPUTILS_DEPRECATION_WARNING_OFF_START

using namespace std::chrono_literals;

namespace
{

using CreateFunction = void (
  const std::string &,
  const rclcpp::Node::SharedPtr &,
  const rclcpp::CallbackGroup::SharedPtr &,
  std::shared_ptr<void> &);
using PublishFunction = void (const rclcpp::Node::SharedPtr &);

bool is_plugin_mapped()
{
  const std::string path = PLUGIN_PATH;
  const std::string file_name = path.substr(path.rfind('/') + 1);
  std::ifstream maps("/proc/self/maps");
  for (std::string line; std::getline(maps, line); ) {
    if (line.find(file_name) != std::string::npos) {
      return true;
    }
  }
  return false;
}

std::unique_ptr<rclcpp::Executor> make_executor(const std::string & name)
{
  if (name == "single_threaded") {
    return std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  }
  if (name == "events") {
    return std::make_unique<rclcpp::experimental::executors::EventsExecutor>();
  }
  return std::make_unique<rclcpp::executors::EventsCBGExecutor>();
}

class PluginUnloadFixture
{
public:
  void set_up()
  {
    rclcpp::init(0, nullptr);
    node = std::make_shared<rclcpp::Node>("node");
    group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    library = std::make_unique<rcpputils::SharedLibrary>(PLUGIN_PATH);
    ASSERT_TRUE(is_plugin_mapped());
  }

  void create(const std::string & kind)
  {
    auto function = reinterpret_cast<CreateFunction *>(library->get_symbol("test_plugin_create"));
    function(kind, node, group, entity);
  }

  std::vector<std::weak_ptr<void>> entities_of_group() const
  {
    std::vector<std::weak_ptr<void>> entities;
    auto add = [&entities](const auto & ptr) {entities.emplace_back(ptr);};
    group->collect_all_ptrs(add, add, add, add, add);
    return entities;
  }

  rclcpp::TimerBase::SharedPtr timer_of_group() const
  {
    rclcpp::TimerBase::SharedPtr timer;
    group->find_timer_ptrs_if(
      [&timer](const rclcpp::TimerBase::SharedPtr & ptr) {
        timer = ptr;
        return true;
      });
    return timer;
  }

  void unload()
  {
    library->unload_library();
    library.reset();
  }

  rclcpp::Node::SharedPtr node;
  rclcpp::CallbackGroup::SharedPtr group;
  std::unique_ptr<rcpputils::SharedLibrary> library;
  std::shared_ptr<void> entity;
};

}  // namespace

class TestPluginUnload
  : public ::testing::TestWithParam<std::tuple<const char *, const char *>>,
  public PluginUnloadFixture
{
protected:
  void SetUp() override {set_up();}

  void TearDown() override {rclcpp::shutdown();}
};

TEST_P(TestPluginUnload, references_outlive_library)
{
  const std::string kind = std::get<0>(GetParam());
  auto executor = make_executor(std::get<1>(GetParam()));
  create(kind);
  std::vector<std::weak_ptr<void>> stale_references = entities_of_group();
  ASSERT_FALSE(stale_references.empty());

  // Let the executor take its own references.
  executor->add_node(node);
  executor->spin_some(100ms);
  if (kind == "intra_process_subscription") {
    reinterpret_cast<PublishFunction *>(library->get_symbol("test_plugin_publish"))(node);
  }

  entity.reset();
  for (const auto & reference : stale_references) {
    ASSERT_TRUE(reference.expired()) << "the library must not be unloaded with live entities";
  }
  unload();
  ASSERT_FALSE(is_plugin_mapped()) << "the library has not been unloaded";

  executor->spin_some(100ms);
  stale_references.clear();
  executor.reset();
  group.reset();
  node.reset();
}

INSTANTIATE_TEST_SUITE_P(
  Entities, TestPluginUnload,
  ::testing::Combine(
    ::testing::Values(
      "service", "generic_service", "client", "timer", "wall_timer", "subscription",
      "intra_process_subscription", "generic_subscription"),
    ::testing::Values("single_threaded", "events", "events_cbg")),
  [](const auto & param_info) {
    return std::string(std::get<0>(param_info.param)) + "__" + std::get<1>(param_info.param);
  });

class TestPluginUnloadTimerData
  : public ::testing::TestWithParam<const char *>, public PluginUnloadFixture
{
protected:
  void SetUp() override {set_up();}

  void TearDown() override {rclcpp::shutdown();}
};

TEST_P(TestPluginUnloadTimerData, call_data_outlives_library)
{
  create(GetParam());
  rclcpp::TimerBase::SharedPtr timer = timer_of_group();
  ASSERT_NE(nullptr, timer);
  std::shared_ptr<void> data = timer->call();
  ASSERT_NE(nullptr, data);

  timer.reset();
  entity.reset();
  unload();
  ASSERT_FALSE(is_plugin_mapped()) << "the library has not been unloaded";

  data.reset();
}

INSTANTIATE_TEST_SUITE_P(
  Timers, TestPluginUnloadTimerData, ::testing::Values("timer", "wall_timer"));

class TestPluginUnloadTimersManager : public ::testing::Test, public PluginUnloadFixture
{
protected:
  void SetUp() override {set_up();}

  void TearDown() override {rclcpp::shutdown();}
};

TEST_F(TestPluginUnloadTimersManager, ready_data_outlives_library)
{
  std::mutex mutex;
  std::condition_variable cv;
  std::shared_ptr<void> ready_data;
  auto timers_manager = std::make_unique<rclcpp::experimental::TimersManager>(
    node->get_node_base_interface()->get_context(),
    [&](const rclcpp::TimerBase *, const std::shared_ptr<void> & data) {
      std::lock_guard<std::mutex> lock(mutex);
      ready_data = data;
      cv.notify_all();
    });

  create("fast_wall_timer");
  timers_manager->add_timer(timer_of_group());
  timers_manager->start();
  {
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(cv.wait_for(lock, 10s, [&ready_data]() {return ready_data != nullptr;}));
  }
  timers_manager->stop();

  entity.reset();
  unload();
  ASSERT_FALSE(is_plugin_mapped()) << "the library has not been unloaded";

  ready_data.reset();
  timers_manager.reset();
}

RCPPUTILS_DEPRECATION_WARNING_OFF_STOP
