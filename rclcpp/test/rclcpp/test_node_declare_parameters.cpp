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

#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/exceptions.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp/parameter_value.hpp"

#include "rcpputils/scope_exit.hpp"

#include "./test_node_fixture.hpp"

TEST_F(TestNode, declare_parameter_with_no_initial_values) {
  // test cases without initial values
  auto node = std::make_shared<rclcpp::Node>("test_declare_parameter_node"_unq);
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    // no default, no initial
    const std::string parameter_name = "parameter"_unq;
    rclcpp::ParameterValue value = node->declare_parameter(
      parameter_name, rclcpp::ParameterValue{}, descriptor);
    EXPECT_EQ(value.get_type(), rclcpp::PARAMETER_NOT_SET);
    // Does not throw if unset before access
    EXPECT_EQ(
      rclcpp::PARAMETER_NOT_SET,
      node->get_parameter(parameter_name).get_parameter_value().get_type());
  }
  {
    // int default, no initial
    rclcpp::ParameterValue default_value(42);
    rclcpp::ParameterValue value = node->declare_parameter("parameter"_unq, default_value);
    EXPECT_EQ(value.get_type(), rclcpp::PARAMETER_INTEGER);
    EXPECT_EQ(value.get<int>(), default_value.get<int>());
  }
  {
    // int default, no initial, custom parameter descriptor
    auto name = "parameter"_unq;
    rclcpp::ParameterValue default_value(42);
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    rclcpp::ParameterValue value =
      node->declare_parameter(name, default_value, descriptor);
    EXPECT_EQ(value.get_type(), rclcpp::PARAMETER_INTEGER);
    EXPECT_EQ(value.get<int>(), default_value.get<int>());
    rcl_interfaces::msg::ParameterDescriptor actual_descriptor =
      node->describe_parameter(name);
    EXPECT_EQ(actual_descriptor.read_only, descriptor.read_only);
  }
  {
    // int default, no initial, implicit template specialization
    int default_value = 42;
    EXPECT_EQ(node->declare_parameter("parameter"_unq, default_value), default_value);
  }
  {
    // parameter already declared throws
    auto name = "parameter"_unq;
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    node->declare_parameter(name, rclcpp::ParameterValue{}, descriptor);
    EXPECT_THROW(
    {
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.dynamic_typing = true;
      node->declare_parameter(name, rclcpp::ParameterValue{}, descriptor);
    },
      rclcpp::exceptions::ParameterAlreadyDeclaredException);
  }
  {
    // parameter name invalid throws
    EXPECT_THROW(
      {node->declare_parameter("", 5);},
      rclcpp::exceptions::InvalidParametersException);
  }
  {
    // parameter rejected throws
    auto name = "parameter"_unq;
    auto on_set_parameters =
      [&name](const std::vector<rclcpp::Parameter> & parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & parameter : parameters) {
          if (
            parameter.get_name() == name &&
            parameter.get_type() != rclcpp::PARAMETER_INTEGER)
          {
            result.successful = false;
            result.reason = "'" + name + "' must be an integer";
          }
        }
        return result;
      };
    auto handler = node->add_on_set_parameters_callback(on_set_parameters);
    RCPPUTILS_SCOPE_EXIT(
      {node->remove_on_set_parameters_callback(handler.get());});  // always reset
    EXPECT_THROW(
      {node->declare_parameter<std::string>(name, "not an int");},
      rclcpp::exceptions::InvalidParameterValueException);
  }
}

TEST_F(TestNode, parameter_range_constraints_reject_incompatible_types) {
  auto node = std::make_shared<rclcpp::Node>("test_parameter_range_types"_unq);

  rcl_interfaces::msg::ParameterDescriptor integer_range_descriptor;
  integer_range_descriptor.integer_range.resize(1);
  integer_range_descriptor.integer_range[0].from_value = 0;
  integer_range_descriptor.integer_range[0].to_value = 10;
  EXPECT_THROW(
    node->declare_parameter("bool_with_integer_range", false, integer_range_descriptor),
    rclcpp::exceptions::InvalidParameterValueException);
  EXPECT_THROW(
    node->declare_parameter(
      "uninitialized_bool_with_integer_range",
      rclcpp::PARAMETER_BOOL,
      integer_range_descriptor),
    rclcpp::exceptions::InvalidParameterValueException);

  rcl_interfaces::msg::ParameterDescriptor floating_point_range_descriptor;
  floating_point_range_descriptor.floating_point_range.resize(1);
  floating_point_range_descriptor.floating_point_range[0].from_value = 0.0;
  floating_point_range_descriptor.floating_point_range[0].to_value = 10.0;
  EXPECT_THROW(
    node->declare_parameter(
      "integer_with_floating_point_range", 1, floating_point_range_descriptor),
    rclcpp::exceptions::InvalidParameterValueException);

  integer_range_descriptor.dynamic_typing = true;
  node->declare_parameter("dynamic_integer_range", 1, integer_range_descriptor);
  auto result = node->set_parameter(rclcpp::Parameter("dynamic_integer_range", false));
  EXPECT_FALSE(result.successful);
  EXPECT_NE(result.reason.find("cannot use integer range constraints"), std::string::npos);
}

TEST_F(TestNode, declare_parameter_with_allow_undeclared_parameters) {
  // test cases without initial values
  auto node = std::make_shared<rclcpp::Node>(
    "test_declare_parameter_node"_unq, "/",
    rclcpp::NodeOptions{}.allow_undeclared_parameters(true));
  {
    // declared parameters static typing is still enforced
    auto param_name = "parameter"_unq;
    auto value = node->declare_parameter(param_name, 5);
    EXPECT_EQ(value, 5);
    EXPECT_FALSE(node->set_parameter({param_name, "asd"}).successful);
    auto param = node->get_parameter(param_name);
    EXPECT_EQ(param.get_type(), rclcpp::PARAMETER_INTEGER);
    EXPECT_EQ(param.get_value<int64_t>(), 5);
  }
  {
    // not for automatically declared parameters
    auto param_name = "parameter"_unq;
    EXPECT_TRUE(node->set_parameter({param_name, 5}).successful);
    auto param = node->get_parameter(param_name);
    EXPECT_EQ(param.get_type(), rclcpp::PARAMETER_INTEGER);
    EXPECT_EQ(param.get_value<int64_t>(), 5);
    EXPECT_TRUE(node->set_parameter({param_name, "asd"}).successful);
    param = node->get_parameter(param_name);
    EXPECT_EQ(param.get_type(), rclcpp::PARAMETER_STRING);
    EXPECT_EQ(param.get_value<std::string>(), "asd");
  }
  {
    // declare after set is invalid
    auto param_name = "parameter"_unq;
    EXPECT_TRUE(node->set_parameter({param_name, 5}).successful);
    auto param = node->get_parameter(param_name);
    EXPECT_EQ(param.get_type(), rclcpp::PARAMETER_INTEGER);
    EXPECT_EQ(param.get_value<int64_t>(), 5);
    EXPECT_THROW(
      node->declare_parameter(param_name, 5),
      rclcpp::exceptions::ParameterAlreadyDeclaredException);
  }
}

auto get_fixed_on_parameter_set_callback(const std::string & name, bool successful)
{
  return
    [name, successful](const std::vector<rclcpp::Parameter> & parameters) {
      (void)parameters;
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = successful;
      return result;
    };
}

TEST_F(TestNode, test_registering_multiple_callbacks_api) {
  auto node = std::make_shared<rclcpp::Node>("test_declare_parameter_node"_unq);
  {
    int64_t default_value{42};
    auto name1 = "parameter"_unq;
    auto scoped_callback1 = node->add_on_set_parameters_callback(
      get_fixed_on_parameter_set_callback(name1, true));
    EXPECT_NE(scoped_callback1, nullptr);
    int64_t value{node->declare_parameter(name1, default_value)};
    EXPECT_EQ(value, default_value);

    auto name2 = "parameter"_unq;
    auto scoped_callback2 = node->add_on_set_parameters_callback(
      get_fixed_on_parameter_set_callback(name2, false));
    EXPECT_NE(scoped_callback2, nullptr);
    EXPECT_THROW(
      {node->declare_parameter(name2, default_value);},
      rclcpp::exceptions::InvalidParameterValueException);

    auto name3 = "parameter"_unq;
    scoped_callback2.reset();
    value = node->declare_parameter(name3, default_value);
    EXPECT_EQ(value, default_value);
  }
  {
    int64_t default_value{42};
    auto name1 = "parameter"_unq;
    auto scoped_callback1 = node->add_on_set_parameters_callback(
      get_fixed_on_parameter_set_callback(name1, true));
    EXPECT_NE(scoped_callback1, nullptr);
    int64_t value{node->declare_parameter(name1, default_value)};
    EXPECT_EQ(value, default_value);

    auto name2 = "parameter"_unq;
    auto scoped_callback2 = node->add_on_set_parameters_callback(
      get_fixed_on_parameter_set_callback(name2, false));
    EXPECT_NE(scoped_callback2, nullptr);
    EXPECT_THROW(
      {node->declare_parameter(name2, default_value);},
      rclcpp::exceptions::InvalidParameterValueException);

    auto name3 = "parameter"_unq;
    node->remove_on_set_parameters_callback(scoped_callback2.get());
    value = node->declare_parameter(name3, default_value);
    EXPECT_EQ(value, default_value);
  }
  {
    int64_t default_value{42};
    auto name1 = "parameter"_unq;
    rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr scoped_callback(
      node->add_on_set_parameters_callback(
        get_fixed_on_parameter_set_callback(name1, false)));
    rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr scoped_callback_copy(scoped_callback);
    scoped_callback.reset();

    EXPECT_THROW(
      {node->declare_parameter("parameter"_unq, default_value);},
      rclcpp::exceptions::InvalidParameterValueException);

    scoped_callback_copy.reset();
    // All the shared_ptr has been reset
    int64_t value = node->declare_parameter("parameter"_unq, default_value);
    EXPECT_EQ(value, default_value);
  }
}

TEST_F(TestNode, declare_parameter_with_overrides) {
  // test cases with overrides
  rclcpp::NodeOptions no;
  no.parameter_overrides(
  {
    {"parameter_no_default", 42},
    {"parameter_no_default_set", 42},
    {"parameter_no_default_set_cvref", 42},
    {"parameter_and_default", 42},
    {"parameter_and_default_ignore_override", 42},
    {"parameter_custom", 42},
    {"parameter_template", 42},
    {"parameter_already_declared", 42},
    {"parameter_rejected", 42},
    {"parameter_type_mismatch", "not an int"},
  });

  auto node = std::make_shared<rclcpp::Node>("test_declare_parameter_node"_unq, no);
  {
    // no default, with override
    rclcpp::ParameterValue value = node->declare_parameter(
      "parameter_no_default", rclcpp::ParameterType::PARAMETER_INTEGER);
    EXPECT_EQ(value.get_type(), rclcpp::PARAMETER_INTEGER);
    EXPECT_EQ(value.get<int>(), 42);
  }
  {
    // no default, with override, and set after
    rclcpp::ParameterValue value = node->declare_parameter(
      "parameter_no_default_set", rclcpp::ParameterType::PARAMETER_INTEGER);
    EXPECT_EQ(value.get_type(), rclcpp::PARAMETER_INTEGER);
    EXPECT_EQ(value.get<int>(), 42);
    // check that the value is changed after a set
    node->set_parameter({"parameter_no_default_set", 44});
    EXPECT_EQ(node->get_parameter("parameter_no_default_set").get_value<int>(), 44);
  }
  {
    // no default, with override
    const rclcpp::ParameterValue & value = node->declare_parameter(
      "parameter_no_default_set_cvref", rclcpp::ParameterType::PARAMETER_INTEGER);
    EXPECT_EQ(value.get_type(), rclcpp::PARAMETER_INTEGER);
    EXPECT_EQ(value.get<int>(), 42);
    // check that the value is changed after a set
    node->set_parameter({"parameter_no_default_set_cvref", 44});
    EXPECT_EQ(value.get<int>(), 44);
  }
  {
    // int default, with override
    rclcpp::ParameterValue default_value(43);
    rclcpp::ParameterValue value = node->declare_parameter("parameter_and_default", default_value);
    EXPECT_EQ(value.get_type(), rclcpp::PARAMETER_INTEGER);
    EXPECT_EQ(value.get<int>(), 42);  // and not 43 which is the default value
  }
  {
    // int default, with override and ignoring it
    rclcpp::ParameterValue default_value(43);
    rclcpp::ParameterValue value = node->declare_parameter(
      "parameter_and_default_ignore_override",
      default_value,
      rcl_interfaces::msg::ParameterDescriptor(),
      true);
    EXPECT_EQ(value.get_type(), rclcpp::PARAMETER_INTEGER);
    EXPECT_EQ(value.get<int>(), 43);  // and not 42, the parameter override is ignored.
  }
  {
    // int default, with initial, custom parameter descriptor
    rclcpp::ParameterValue default_value(43);
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    rclcpp::ParameterValue value =
      node->declare_parameter("parameter_custom", default_value, descriptor);
    EXPECT_EQ(value.get_type(), rclcpp::PARAMETER_INTEGER);
    EXPECT_EQ(value.get<int>(), 42);  // and not 43 which is the default value
    rcl_interfaces::msg::ParameterDescriptor actual_descriptor =
      node->describe_parameter("parameter_custom");
    EXPECT_EQ(actual_descriptor.read_only, descriptor.read_only);
  }
  {
    // int default, with initial, implicit template specialization
    int default_value = 43;
    // is equal to 42, not 43 which is the default value
    EXPECT_EQ(node->declare_parameter("parameter_template", default_value), 42);
  }
  {
    // parameter already declared throws
    auto name = "parameter_already_declared";
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    node->declare_parameter(name, rclcpp::ParameterValue{}, descriptor);
    EXPECT_THROW(
    {
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.dynamic_typing = true;
      node->declare_parameter(name, rclcpp::ParameterValue{}, descriptor);
    },
      rclcpp::exceptions::ParameterAlreadyDeclaredException);
  }
  {
    // parameter name invalid throws
    EXPECT_THROW(
      {node->declare_parameter("", 5);},
      rclcpp::exceptions::InvalidParametersException);
  }
  {
    // parameter rejected throws, with initial value
    auto name = std::string("parameter_rejected");
    auto on_set_parameters =
      [&name](const std::vector<rclcpp::Parameter> & parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & parameter : parameters) {
          if (
            parameter.get_name() == name &&
            parameter.get_type() == rclcpp::PARAMETER_INTEGER)
          {
            if (parameter.get_value<int>() < 43) {
              result.successful = false;
              result.reason = "'" + name + "' must be an integer and less than 43";
            }
          }
        }
        return result;
      };
    auto handler = node->add_on_set_parameters_callback(on_set_parameters);
    RCPPUTILS_SCOPE_EXIT(
      {node->remove_on_set_parameters_callback(handler.get());});  // always reset
    EXPECT_THROW(
      {node->declare_parameter<int>(name, 43);},
      rclcpp::exceptions::InvalidParameterValueException);
  }
  {
    // default type and initial value type do not match
    EXPECT_THROW(
      {node->declare_parameter("parameter_type_mismatch", 42);},
      rclcpp::exceptions::InvalidParameterTypeException);
  }
  {
    // default type and expected type do not match
    EXPECT_THROW(
      {node->declare_parameter(
          "parameter_type_mismatch", rclcpp::ParameterType::PARAMETER_INTEGER);},
      rclcpp::exceptions::InvalidParameterTypeException);
  }
  {
    // statically typed parameter must be initialized
    EXPECT_THROW(
      {node->declare_parameter<std::string>("static_and_uninitialized");},
      rclcpp::exceptions::UninitializedStaticallyTypedParameterException);
  }
  {
    // cannot pass an expected type and a descriptor with dynamic_typing=True
    rcl_interfaces::msg::ParameterDescriptor descriptor{};
    descriptor.dynamic_typing = true;
    EXPECT_THROW(
      {node->declare_parameter(
          "invalid_argument", rclcpp::ParameterType::PARAMETER_INTEGER, descriptor);},
      std::invalid_argument);
  }
}

TEST_F(TestNode, declare_parameters_with_no_initial_values) {
  // test cases without initial values
  auto node = std::make_shared<rclcpp::Node>("test_declare_parameters_node"_unq);
  {
    // with namespace, defaults, no custom descriptors, no initial
    int64_t bigger_than_int = INT64_MAX - 42;
    auto values = node->declare_parameters<int64_t>(
      "namespace1", {
      {"parameter_a", 42},
      {"parameter_b", 256},
      {"parameter_c", bigger_than_int},
    });
    std::vector<int64_t> expected = {42, 256, bigger_than_int};
    EXPECT_EQ(values, expected);
    EXPECT_TRUE(node->has_parameter("namespace1.parameter_a"));
    EXPECT_TRUE(node->has_parameter("namespace1.parameter_b"));
    EXPECT_FALSE(node->has_parameter("namespace1"));
  }
  {
    // without namespace, defaults, no custom descriptors, no initial
    auto values = node->declare_parameters<int64_t>(
      "", {
      {"parameter_without_ns_a", 42},
      {"parameter_without_ns_b", 256},
    });
    std::vector<int64_t> expected = {42, 256};
    EXPECT_EQ(values, expected);
    EXPECT_TRUE(node->has_parameter("parameter_without_ns_a"));
    EXPECT_TRUE(node->has_parameter("parameter_without_ns_b"));
  }
  {
    // with namespace, defaults, custom descriptors, no initial
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    auto values = node->declare_parameters<int64_t>(
      "namespace2", {
      {"parameter_a", {42, descriptor}},
      {"parameter_b", {256, descriptor}},
    });
    std::vector<int64_t> expected = {42, 256};
    EXPECT_EQ(values, expected);
    EXPECT_TRUE(node->has_parameter("namespace2.parameter_a"));
    EXPECT_TRUE(node->has_parameter("namespace2.parameter_b"));
    EXPECT_FALSE(node->has_parameter("namespace2"));
  }
  {
    // without namespace, defaults, custom descriptors, no initial
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    auto values = node->declare_parameters<int64_t>(
      "", {
      {"parameter_without_ns_c", {42, descriptor}},
      {"parameter_without_ns_d", {256, descriptor}},
    });
    std::vector<int64_t> expected = {42, 256};
    EXPECT_EQ(values, expected);
    EXPECT_TRUE(node->has_parameter("parameter_without_ns_c"));
    EXPECT_TRUE(node->has_parameter("parameter_without_ns_d"));
  }
  {
    // empty parameters
    auto values = node->declare_parameters<int64_t>("", {});
    std::vector<int64_t> expected {};
    EXPECT_EQ(values, expected);
  }
  {
    // parameter already declared throws, even with not_set type
    auto name = "parameter"_unq;
    node->declare_parameter(name, 42);
    EXPECT_THROW(
      {node->declare_parameters<int64_t>("", {{name, 42}});},
      rclcpp::exceptions::ParameterAlreadyDeclaredException);
  }
  {
    // parameter name invalid throws
    EXPECT_THROW(
      {node->declare_parameters<int64_t>("", {{"", 42}});},
      rclcpp::exceptions::InvalidParametersException);
  }
  {
    // parameter rejected throws
    auto name = "parameter"_unq;
    auto on_set_parameters =
      [&name](const std::vector<rclcpp::Parameter> & parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & parameter : parameters) {
          if (
            parameter.get_name() == name &&
            parameter.get_type() != rclcpp::PARAMETER_INTEGER)
          {
            result.successful = false;
            result.reason = "'" + name + "' must be an integer";
          }
        }
        return result;
      };
    auto handler = node->add_on_set_parameters_callback(on_set_parameters);
    RCPPUTILS_SCOPE_EXIT(
      {node->remove_on_set_parameters_callback(handler.get());});  // always reset
    EXPECT_THROW(
      {node->declare_parameters<std::string>("", {{name, "not an int"}});},
      rclcpp::exceptions::InvalidParameterValueException);
  }
}

TEST_F(TestNode, declare_parameter_with_cli_overrides) {
  const std::string parameters_filepath = (
    test_resources_path / "test_parameters.yaml").string();
  // test cases with overrides
  rclcpp::NodeOptions no;
  no.arguments(
  {
    "--ros-args",
    "-p", "parameter_bool:=false",
    "-p", "parameter_int:=42",
    "-p", "parameter_double:=0.42",
    "-p", "parameter_string:=foo",
    "--params-file", parameters_filepath.c_str(),
    "-p", "parameter_bool_array:=[false, true]",
    "-p", "parameter_int_array:=[-21, 42]",
    "-p", "parameter_double_array:=[-1.0, .42]",
    "-p", "parameter_string_array:=[foo, bar]"
  });

  // To match parameters YAML file content, use a well-known node name for this test only.
  auto node = std::make_shared<rclcpp::Node>("test_declare_parameter_node", no);
  {
    rclcpp::ParameterValue value = node->declare_parameter(
      "parameter_bool", rclcpp::ParameterType::PARAMETER_BOOL);
    EXPECT_EQ(value.get_type(), rclcpp::PARAMETER_BOOL);
    EXPECT_EQ(value.get<bool>(), true);
  }
  {
    rclcpp::ParameterValue value = node->declare_parameter(
      "parameter_int", rclcpp::ParameterType::PARAMETER_INTEGER);
    EXPECT_EQ(value.get_type(), rclcpp::PARAMETER_INTEGER);
    EXPECT_EQ(value.get<int64_t>(), 21);  // set to 42 in CLI, overriden by file
  }
  {
    rclcpp::ParameterValue value = node->declare_parameter(
      "parameter_double", rclcpp::ParameterType::PARAMETER_DOUBLE);
    EXPECT_EQ(value.get_type(), rclcpp::PARAMETER_DOUBLE);
    EXPECT_EQ(value.get<double>(), 0.42);
  }
  {
    rclcpp::ParameterValue value = node->declare_parameter(
      "parameter_string", rclcpp::ParameterType::PARAMETER_STRING);
    EXPECT_EQ(value.get_type(), rclcpp::PARAMETER_STRING);
    EXPECT_EQ(value.get<std::string>(), "foo");
  }
  {
    rclcpp::ParameterValue value = node->declare_parameter(
      "parameter_bool_array", rclcpp::ParameterType::PARAMETER_BOOL_ARRAY);
    EXPECT_EQ(value.get_type(), rclcpp::PARAMETER_BOOL_ARRAY);
    std::vector<bool> expected_value{false, true};
    EXPECT_EQ(value.get<std::vector<bool>>(), expected_value);
  }
  {
    rclcpp::ParameterValue value = node->declare_parameter(
      "parameter_int_array", rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY);
    EXPECT_EQ(value.get_type(), rclcpp::PARAMETER_INTEGER_ARRAY);
    std::vector<int64_t> expected_value{-21, 42};
    EXPECT_EQ(value.get<std::vector<int64_t>>(), expected_value);
  }
  {
    rclcpp::ParameterValue value = node->declare_parameter(
      "parameter_double_array", rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY);
    EXPECT_EQ(value.get_type(), rclcpp::PARAMETER_DOUBLE_ARRAY);
    std::vector<double> expected_value{-1.0, 0.42};
    EXPECT_EQ(value.get<std::vector<double>>(), expected_value);
  }
  {
    rclcpp::ParameterValue value = node->declare_parameter(
      "parameter_string_array", rclcpp::ParameterType::PARAMETER_STRING_ARRAY);
    EXPECT_EQ(value.get_type(), rclcpp::PARAMETER_STRING_ARRAY);
    std::vector<std::string> expected_value{"foo", "bar"};
    // set to [baz, baz, baz] in file, overriden by CLI
    EXPECT_EQ(value.get<std::vector<std::string>>(), expected_value);
  }
}

TEST_F(TestNode, undeclare_parameter) {
  auto node = std::make_shared<rclcpp::Node>("test_undeclare_parameter_node"_unq);
  {
    // normal use
    auto name = "parameter"_unq;
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    node->declare_parameter(name, rclcpp::ParameterValue{}, descriptor);
    EXPECT_TRUE(node->has_parameter(name));
    node->undeclare_parameter(name);
    EXPECT_FALSE(node->has_parameter(name));
  }
  {
    // not declared throws
    auto name = "parameter"_unq;
    EXPECT_FALSE(node->has_parameter(name));
    EXPECT_THROW(
      {node->undeclare_parameter(name);},
      rclcpp::exceptions::ParameterNotDeclaredException);
  }
  {
    // statically typed parameter throws
    auto name = "parameter"_unq;
    node->declare_parameter(name, 42);
    EXPECT_TRUE(node->has_parameter(name));
    EXPECT_THROW(
      {node->undeclare_parameter(name);},
      rclcpp::exceptions::InvalidParameterTypeException);
    EXPECT_TRUE(node->has_parameter(name));
  }
  {
    // read only parameter throws
    auto name = "parameter"_unq;
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    node->declare_parameter(name, 42, descriptor);
    EXPECT_TRUE(node->has_parameter(name));
    EXPECT_THROW(
      {node->undeclare_parameter(name);},
      rclcpp::exceptions::ParameterImmutableException);
    EXPECT_TRUE(node->has_parameter(name));
  }
}

TEST_F(TestNode, has_parameter) {
  auto node = std::make_shared<rclcpp::Node>("test_has_parameter_node"_unq);
  // normal use
  auto name = "parameter"_unq;
  EXPECT_FALSE(node->has_parameter(name));
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.dynamic_typing = true;
  node->declare_parameter(name, rclcpp::ParameterValue{}, descriptor);
  EXPECT_TRUE(node->has_parameter(name));
  node->undeclare_parameter(name);
  EXPECT_FALSE(node->has_parameter(name));
}

TEST_F(TestNode, list_parameters) {
  auto node = std::make_shared<rclcpp::Node>("test_list_parameter_node"_unq);
  // normal use
  auto name = "parameter"_unq;
  const size_t before_size = node->list_parameters({}, 1u).names.size();
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.dynamic_typing = true;
  node->declare_parameter(name, rclcpp::ParameterValue{}, descriptor);
  EXPECT_EQ(1u + before_size, node->list_parameters({}, 1u).names.size());
  node->undeclare_parameter(name);
  EXPECT_EQ(before_size, node->list_parameters({}, 1u).names.size());
}

// test declare parameter with int, int64_t, float and double vector
TEST_F(TestNode, declare_parameter_with_vector) {
  auto node = std::make_shared<rclcpp::Node>(
    "test_declare_parameter_with_vector"_unq,
    rclcpp::NodeOptions().allow_undeclared_parameters(true));
  {
    // declare parameter and then get types to check
    auto name1 = "parameter"_unq;
    auto name2 = "parameter"_unq;
    auto name3 = "parameter"_unq;
    auto name4 = "parameter"_unq;

    node->declare_parameter(name1, std::vector<int>{});
    node->declare_parameter(name2, std::vector<int64_t>{});
    node->declare_parameter(name3, std::vector<float>{});
    node->declare_parameter(name4, std::vector<double>{});

    EXPECT_TRUE(node->has_parameter(name1));
    EXPECT_TRUE(node->has_parameter(name2));
    EXPECT_TRUE(node->has_parameter(name3));
    EXPECT_TRUE(node->has_parameter(name4));

    auto results = node->get_parameter_types({name1, name2, name3, name4});
    EXPECT_EQ(results.size(), 4u);
    EXPECT_EQ(results[0], rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER_ARRAY);
    EXPECT_EQ(results[1], rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER_ARRAY);
    EXPECT_EQ(results[2], rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE_ARRAY);
    EXPECT_EQ(results[3], rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE_ARRAY);
  }
  {
    // declare parameter and then get values to check
    auto name1 = "parameter"_unq;
    auto name2 = "parameter"_unq;
    auto name3 = "parameter"_unq;
    auto name4 = "parameter"_unq;

    int64_t bigger_than_int = INT64_MAX - 42;
    double bigger_than_float = std::numeric_limits<double>::max() - 42;
    node->declare_parameter(name1, std::vector<int>{1, 2});
    node->declare_parameter(name2, std::vector<int64_t>{3, bigger_than_int});
    node->declare_parameter(name3, std::vector<float>{1.5f, 2.8f});
    node->declare_parameter(name4, std::vector<double>{3.0, bigger_than_float});

    std::vector<rclcpp::Parameter> expected = {
      {name1, std::vector<int>{1, 2}},
      {name2, std::vector<int64_t>{3, bigger_than_int}},
      {name3, std::vector<float>{1.5f, 2.8f}},
      {name4, std::vector<double>{3.0, bigger_than_float}},
    };
    EXPECT_EQ(node->get_parameters({name1, name2, name3, name4}), expected);
  }
}

// test non-array data types for declare parameter function templates that are explicitly defined
TEST_F(TestNode, declare_parameter_allowed_simple_types_function_templates) {
  auto node = std::make_shared<rclcpp::Node>(
    "test_declare_parameter_allowed_simple_types_function_templates"_unq);
  {
    // declare parameter and then get types to check
    auto name1 = "parameter"_unq;
    auto name2 = "parameter"_unq;
    auto name3 = "parameter"_unq;
    auto name4 = "parameter"_unq;
    auto name5 = "parameter"_unq;
    auto name6 = "parameter"_unq;
    auto name7 = "parameter"_unq;

    node->declare_parameter<bool>(name1, false);
    node->declare_parameter<int>(name2, 1234);
    node->declare_parameter<int64_t>(name3, 12340);
    node->declare_parameter<float>(name4, static_cast<float>(12.34));
    node->declare_parameter<double>(name5, 12.34);  // called float64 in ros2 design parameters page
    node->declare_parameter<std::string>(name6, "test string");
    auto str = "test param";
    node->declare_parameter<const char *>(name7, str);

    EXPECT_TRUE(node->has_parameter(name1));
    EXPECT_TRUE(node->has_parameter(name2));
    EXPECT_TRUE(node->has_parameter(name3));
    EXPECT_TRUE(node->has_parameter(name4));
    EXPECT_TRUE(node->has_parameter(name5));
    EXPECT_TRUE(node->has_parameter(name6));
    EXPECT_TRUE(node->has_parameter(name7));

    auto results = node->get_parameter_types({name1, name2, name3, name4, name5, name6, name7});
    EXPECT_EQ(results.size(), 7u);
    EXPECT_EQ(results[0], rcl_interfaces::msg::ParameterType::PARAMETER_BOOL);
    EXPECT_EQ(results[1], rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER);
    EXPECT_EQ(results[2], rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER);
    EXPECT_EQ(results[3], rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE);
    EXPECT_EQ(results[4], rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE);
    EXPECT_EQ(results[5], rcl_interfaces::msg::ParameterType::PARAMETER_STRING);
    EXPECT_EQ(results[6], rcl_interfaces::msg::ParameterType::PARAMETER_STRING);
  }
  {
    // declare parameter and then get values to check
    auto name1 = "parameter"_unq;
    auto name2 = "parameter"_unq;
    auto name3 = "parameter"_unq;
    auto name4 = "parameter"_unq;
    auto name5 = "parameter"_unq;
    auto name6 = "parameter"_unq;
    auto name7 = "parameter"_unq;

    node->declare_parameter<bool>(name1, false);
    node->declare_parameter<int>(name2, 4321);
    node->declare_parameter<int64_t>(name3, 43210);
    node->declare_parameter<float>(name4, static_cast<float>(43.21));
    node->declare_parameter<double>(name5, 12.34);  // called float64 in ros2 design parameters page
    node->declare_parameter<std::string>(name6, "test string");
    auto str = "test param";
    node->declare_parameter<const char *>(name7, str);

    std::vector<rclcpp::Parameter> expected = {
      {name1, false},
      {name2, 4321},
      {name3, 43210},
      {name4, static_cast<float>(43.21)},
      {name5, 12.34},
      {name6, "test string"},
      {name7, str}
    };
    EXPECT_EQ(node->get_parameters({name1, name2, name3, name4, name5, name6, name7}), expected);
  }
}

// test array data types for declare parameter function templates that are explicitly defined
TEST_F(TestNode, declare_parameter_allowed_array_types_function_templates) {
  auto node = std::make_shared<rclcpp::Node>(
    "test_declare_parameter_allowed_array_types_function_templates"_unq);
  {
    // declare parameter and then get types to check
    auto name1 = "parameter"_unq;
    auto name2 = "parameter"_unq;
    auto name3 = "parameter"_unq;
    auto name4 = "parameter"_unq;
    auto name5 = "parameter"_unq;
    auto name6 = "parameter"_unq;
    auto name7 = "parameter"_unq;

    node->declare_parameter<std::vector<uint8_t>>(name1, std::vector<uint8_t>{3, 4, 5, 7, 9});
    node->declare_parameter<std::vector<bool>>(name2, std::vector<bool>{false, true});
    node->declare_parameter<std::vector<int>>(name3, std::vector<int>{1234, 2345});
    node->declare_parameter<std::vector<int64_t>>(name4, std::vector<int64_t>{12340, 9876});
    node->declare_parameter<std::vector<float>>(
      name5, std::vector<float>{static_cast<float>(12.34),
        static_cast<float>(98.78)});
    node->declare_parameter<std::vector<double>>(
      name6,
      std::vector<double>{12.34, 55.66});  // called float64 in ros2 design parameters page
    node->declare_parameter<std::vector<std::string>>(
      name7, std::vector<std::string>{"test string",
        "another test str"});

    EXPECT_TRUE(node->has_parameter(name1));
    EXPECT_TRUE(node->has_parameter(name2));
    EXPECT_TRUE(node->has_parameter(name3));
    EXPECT_TRUE(node->has_parameter(name4));
    EXPECT_TRUE(node->has_parameter(name5));
    EXPECT_TRUE(node->has_parameter(name6));
    EXPECT_TRUE(node->has_parameter(name7));

    auto results = node->get_parameter_types({name1, name2, name3, name4, name5, name6, name7});
    EXPECT_EQ(results.size(), 7u);
    EXPECT_EQ(results[0], rcl_interfaces::msg::ParameterType::PARAMETER_BYTE_ARRAY);
    EXPECT_EQ(results[1], rcl_interfaces::msg::ParameterType::PARAMETER_BOOL_ARRAY);
    EXPECT_EQ(results[2], rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER_ARRAY);
    EXPECT_EQ(results[3], rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER_ARRAY);
    EXPECT_EQ(results[4], rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE_ARRAY);
    EXPECT_EQ(results[5], rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE_ARRAY);
    EXPECT_EQ(results[6], rcl_interfaces::msg::ParameterType::PARAMETER_STRING_ARRAY);
  }
  {
    // declare parameter and then get values to check
    auto name1 = "parameter"_unq;
    auto name2 = "parameter"_unq;
    auto name3 = "parameter"_unq;
    auto name4 = "parameter"_unq;
    auto name5 = "parameter"_unq;
    auto name6 = "parameter"_unq;
    auto name7 = "parameter"_unq;

    std::vector<uint8_t> byte_arr = {0xD, 0xE, 0xA, 0xD};
    node->declare_parameter<std::vector<uint8_t>>(name1, byte_arr);
    node->declare_parameter<std::vector<bool>>(name2, std::vector<bool>{true, false, true});
    node->declare_parameter<std::vector<int>>(name3, std::vector<int>{22, 33, 55, 77});
    node->declare_parameter<std::vector<int64_t>>(name4, std::vector<int64_t>{456, 765});
    node->declare_parameter<std::vector<float>>(
      name5, std::vector<float>{static_cast<float>(99.11),
        static_cast<float>(11.99)});
    node->declare_parameter<std::vector<double>>(
      name6,
      std::vector<double>{12.21, 55.55, 98.89});  // called float64 in ros2 design parameters page
    node->declare_parameter<std::vector<std::string>>(
      name7, std::vector<std::string>{"ros2",
        "colcon", "ignition"});

    std::vector<rclcpp::Parameter> expected = {
      {name1, std::vector<uint8_t>{0xD, 0xE, 0xA, 0xD}},
      {name2, std::vector<bool>{true, false, true}},
      {name3, std::vector<int>{22, 33, 55, 77}},
      {name4, std::vector<int64_t>{456, 765}},
      {name5, std::vector<float>{static_cast<float>(99.11), static_cast<float>(11.99)}},
      {name6, std::vector<double>{12.21, 55.55, 98.89}},
      {name7, std::vector<std::string>{"ros2", "colcon", "ignition"}}
    };
    EXPECT_EQ(node->get_parameters({name1, name2, name3, name4, name5, name6, name7}), expected);
  }
}

TEST_F(TestNode, static_and_dynamic_typing) {
  rclcpp::NodeOptions no;
  no.parameter_overrides(
  {
    {"integer_parameter_override_ok", 43},
    {"string_parameter_override_should_throw", 43},
    {"integer_must_provide_override", 43},
    {"cool_way_of_declaring_a_string_without_a_default", "hello!"}
  });
  auto node = std::make_shared<rclcpp::Node>("node", "ns", no);
  {
    auto param = node->declare_parameter("an_int", 42);
    EXPECT_EQ(42, param);
    auto result = node->set_parameter({"an_int", "string value"});
    EXPECT_FALSE(result.successful);
    result = node->set_parameter({"an_int", 43});
    EXPECT_TRUE(result.successful);
    EXPECT_TRUE(node->get_parameter("an_int", param));
    EXPECT_EQ(43, param);
  }
  {
    auto param = node->declare_parameter("integer_parameter_override_ok", 42);
    EXPECT_EQ(43, param);
  }
  {
    EXPECT_THROW(
      node->declare_parameter("string_parameter_override_should_throw", "a string"),
      rclcpp::exceptions::InvalidParameterTypeException);
  }
  {
    auto param = node->declare_parameter(
      "integer_must_provide_override", rclcpp::PARAMETER_INTEGER);
    EXPECT_EQ(43, param.get<int64_t>());
  }
  {
    auto param = node->declare_parameter<std::string>(
      "cool_way_of_declaring_a_string_without_a_default");
    EXPECT_EQ("hello!", param);
  }
  {
    auto param = node->declare_parameter("integer_override_not_given", rclcpp::PARAMETER_INTEGER);
    EXPECT_EQ(rclcpp::PARAMETER_NOT_SET, param.get_type());
    // Throws if not set before access
    EXPECT_THROW(
      node->get_parameter("integer_override_not_given"),
      rclcpp::exceptions::ParameterUninitializedException);
    EXPECT_THROW(
      node->get_parameters({"integer_override_not_given"}),
      rclcpp::exceptions::ParameterUninitializedException);
  }
  {
    auto param = node->declare_parameter("integer_set_after_declare", rclcpp::PARAMETER_INTEGER);
    EXPECT_EQ(rclcpp::PARAMETER_NOT_SET, param.get_type());
    auto result = node->set_parameter(rclcpp::Parameter{"integer_set_after_declare", 44});
    ASSERT_TRUE(result.successful) << result.reason;
    auto get_param = node->get_parameter("integer_set_after_declare");
    EXPECT_EQ(44, get_param.as_int());
  }
  {
    EXPECT_THROW(
      node->declare_parameter("parameter_not_set_is_not_a_valid_type", rclcpp::PARAMETER_NOT_SET),
      std::invalid_argument);
  }
  {
    EXPECT_THROW(
      node->declare_parameter(
        "uninitialized_not_valid_except_dynamic_typing", rclcpp::ParameterValue{}),
      rclcpp::exceptions::InvalidParameterTypeException);
  }
}

TEST_F(TestNode, parameter_uninitialized_exception_even_if_allow_undeclared) {
  rclcpp::NodeOptions no;
  no.allow_undeclared_parameters(true);
  auto node = std::make_shared<rclcpp::Node>("node", "ns", no);
  {
    const std::string param_name = "integer_override_not_given";
    auto param_value = node->declare_parameter(param_name, rclcpp::PARAMETER_INTEGER);
    EXPECT_EQ(rclcpp::PARAMETER_NOT_SET, param_value.get_type());
    // Throws if not set before access
    EXPECT_THROW(
      node->get_parameter(param_name),
      rclcpp::exceptions::ParameterUninitializedException);
    EXPECT_THROW(
      node->get_parameters({param_name}),
      rclcpp::exceptions::ParameterUninitializedException);
  }
}

TEST_F(TestNode, get_parameter_with_node_allow_undeclared) {
  rclcpp::NodeOptions no;
  no.allow_undeclared_parameters(true);
  auto node = std::make_shared<rclcpp::Node>("node", "ns", no);
  {
    const std::string param_name = "allow_undeclared_param";
    auto param = node->get_parameter(param_name);
    EXPECT_EQ(param_name, param.get_name());
    EXPECT_EQ(rclcpp::PARAMETER_NOT_SET, param.get_type());
    EXPECT_EQ(rclcpp::ParameterValue{}, param.get_parameter_value());
  }
}
