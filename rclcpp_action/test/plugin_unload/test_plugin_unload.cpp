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

// Action clients are created by a library which is then unloaded, while references to them remain
// in the callback group and executor. Releasing these must not run code of the unloaded libraries.
//
// librclcpp_action is linked to this test, but none of its templates are used here. It has to be
// loaded before the plugin: it contains STB_GNU_UNIQUE symbols and therefore is never unloaded,
// and if the plugin loaded it, it would bind to symbols of the plugin and keep that loaded too.

#include <gtest/gtest.h>

#include <chrono>
#include <fstream>
#include <memory>
#include <string>
#include <tuple>
#include <vector>

#include "rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/experimental/executors/events_executor/events_executor.hpp"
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

bool is_mapped(const std::string & file_name)
{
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

}  // namespace

class TestPluginUnload
  : public ::testing::TestWithParam<std::tuple<const char *, const char *>>
{
protected:
  void SetUp() override {rclcpp::init(0, nullptr);}

  void TearDown() override {rclcpp::shutdown();}
};

TEST_P(TestPluginUnload, references_outlive_library)
{
  const std::string path = PLUGIN_PATH;
  const std::string plugin_file_name = path.substr(path.rfind('/') + 1);
  auto node = std::make_shared<rclcpp::Node>("node");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto executor = make_executor(std::get<1>(GetParam()));
  ASSERT_TRUE(is_mapped("librclcpp_action.so"));
  auto library = std::make_unique<rcpputils::SharedLibrary>(path);
  ASSERT_TRUE(is_mapped(plugin_file_name));

  std::shared_ptr<void> entity;
  reinterpret_cast<CreateFunction *>(library->get_symbol("test_plugin_create"))(
    std::get<0>(GetParam()), node, group, entity);
  std::vector<std::weak_ptr<void>> stale_references;
  auto add = [&stale_references](const auto & ptr) {stale_references.emplace_back(ptr);};
  group->collect_all_ptrs(add, add, add, add, add);
  ASSERT_EQ(1u, stale_references.size());

  // Let the executor take its own references.
  executor->add_node(node);
  executor->spin_some(100ms);

  entity.reset();
  ASSERT_TRUE(stale_references[0].expired())
    << "the library must not be unloaded with live entities";
  library->unload_library();
  library.reset();
  ASSERT_FALSE(is_mapped(plugin_file_name)) << "the library has not been unloaded";

  executor->spin_some(100ms);
  stale_references.clear();
  executor.reset();
  group.reset();
  node.reset();
}

INSTANTIATE_TEST_SUITE_P(
  ActionClients, TestPluginUnload,
  ::testing::Combine(
    ::testing::Values("client", "generic_client"),
    ::testing::Values("single_threaded", "events", "events_cbg")),
  [](const auto & param_info) {
    return std::string(std::get<0>(param_info.param)) + "__" + std::get<1>(param_info.param);
  });

RCPPUTILS_DEPRECATION_WARNING_OFF_STOP
