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

// A client is created by a library which is then unloaded, while weak_ptrs to it remain in the
// callback group and executor. Releasing these must not run code of the unloaded library.
//
// This test must not instantiate any template for test_msgs, otherwise the code would remain
// available after the library has been unloaded.

#include <gtest/gtest.h>

#include <chrono>
#include <fstream>
#include <memory>
#include <string>

#include "rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/experimental/executors/events_executor/events_executor.hpp"
#include "rclcpp/node.hpp"

#include "rcpputils/compile_warnings.hpp"
#include "rcpputils/shared_library.hpp"

// The deprecated EventsExecutor is tested too.
RCPPUTILS_DEPRECATION_WARNING_OFF_START

using namespace std::chrono_literals;

namespace
{

using CreateClientFunction = void (
  const rclcpp::Node::SharedPtr &,
  const rclcpp::CallbackGroup::SharedPtr &,
  std::shared_ptr<void> &);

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
  if (name == "multi_threaded") {
    return std::make_unique<rclcpp::executors::MultiThreadedExecutor>();
  }
  if (name == "events") {
    return std::make_unique<rclcpp::experimental::executors::EventsExecutor>();
  }
  if (name == "events_cbg") {
    return std::make_unique<rclcpp::executors::EventsCBGExecutor>();
  }
  return nullptr;
}

}  // namespace

class TestPluginUnload : public ::testing::TestWithParam<const char *>
{
protected:
  void SetUp() override {rclcpp::init(0, nullptr);}

  void TearDown() override {rclcpp::shutdown();}
};

TEST_P(TestPluginUnload, client_references_outlive_library)
{
  auto node = std::make_shared<rclcpp::Node>("node");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto library = std::make_unique<rcpputils::SharedLibrary>(PLUGIN_PATH);
  ASSERT_TRUE(is_plugin_mapped());

  std::shared_ptr<void> client;
  reinterpret_cast<CreateClientFunction *>(library->get_symbol("test_plugin_create_client"))(
    node, group, client);
  std::weak_ptr<void> weak_client = client;

  // Without an executor, only the callback group holds a reference.
  auto executor = make_executor(GetParam());
  if (executor) {
    // Let the executor take its own references.
    executor->add_node(node);
    executor->spin_some(100ms);
  }

  client.reset();
  ASSERT_TRUE(weak_client.expired()) << "the library must not be unloaded with a live client";
  weak_client.reset();
  library->unload_library();
  library.reset();
  ASSERT_FALSE(is_plugin_mapped()) << "the library has not been unloaded";

  // The executor is destroyed last, so that it releases the last references if there is one.
  group.reset();
  node.reset();
  executor.reset();
}

INSTANTIATE_TEST_SUITE_P(
  Executors, TestPluginUnload,
  ::testing::Values("none", "single_threaded", "multi_threaded", "events", "events_cbg"),
  [](const auto & param_info) {return std::string(param_info.param);});

RCPPUTILS_DEPRECATION_WARNING_OFF_STOP
