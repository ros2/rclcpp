// Copyright 2020 Open Source Robotics Foundation, Inc.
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
#include <functional>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>

#include "rclcpp/any_subscription_callback.hpp"
#include "rclcpp/detail/subscription_callback_type_helper.hpp"
#include "rclcpp/subscription_options.hpp"
#include "test_msgs/msg/empty.hpp"

// Type adapter to be used in tests.
struct MyEmpty {};

template<>
struct rclcpp::TypeAdapter<MyEmpty, test_msgs::msg::Empty>
{
  using is_specialized = std::true_type;
  using custom_type = MyEmpty;
  using ros_message_type = test_msgs::msg::Empty;

  static
  void
  convert_to_ros_message(const custom_type &, ros_message_type &)
  {}

  static
  void
  convert_to_custom(const ros_message_type &, custom_type &)
  {}
};

using MyTA = rclcpp::TypeAdapter<MyEmpty, test_msgs::msg::Empty>;

class TestAnySubscriptionCallback : public ::testing::Test
{
public:
  TestAnySubscriptionCallback() {}

  static
  std::unique_ptr<test_msgs::msg::Empty>
  get_unique_ptr_msg()
  {
    return std::make_unique<test_msgs::msg::Empty>();
  }

protected:
  rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> any_subscription_callback_;
  std::shared_ptr<test_msgs::msg::Empty> msg_shared_ptr_{std::make_shared<test_msgs::msg::Empty>()};
  rclcpp::MessageInfo message_info_;
};

class TestAnySubscriptionCallbackTA : public ::testing::Test
{
public:
  TestAnySubscriptionCallbackTA() {}

  static
  std::unique_ptr<MyEmpty>
  get_unique_ptr_msg()
  {
    return std::make_unique<MyEmpty>();
  }

protected:
  rclcpp::AnySubscriptionCallback<MyEmpty> any_subscription_callback_;
  std::shared_ptr<MyEmpty> msg_shared_ptr_{std::make_shared<MyEmpty>()};
  rclcpp::MessageInfo message_info_;
};

struct DeprecatedSubscriptionCallbackHelper
{
  void callback(const test_msgs::msg::Empty::SharedPtr) {}
  void const_callback(const test_msgs::msg::Empty::ConstSharedPtr) {}
};

TEST(TestDeprecatedSubscriptionCallback, deprecated_subscription_callback) {
  using rclcpp::detail::deprecated_subscription_callback;
  using test_msgs::msg::Empty;

  // Deprecated: std::shared_ptr to a non-const message, with or without rclcpp::MessageInfo
  auto shared_ptr = [](std::shared_ptr<Empty>) {};
  auto shared_ptr_info = [](std::shared_ptr<Empty>, const rclcpp::MessageInfo &) {};
  auto serialized = [](std::shared_ptr<rclcpp::SerializedMessage>) {};
  auto serialized_info =
    [](std::shared_ptr<rclcpp::SerializedMessage>, const rclcpp::MessageInfo &) {};
  auto custom = [](std::shared_ptr<MyEmpty>) {};
  DeprecatedSubscriptionCallbackHelper helper;
  auto bind = std::bind(
    &DeprecatedSubscriptionCallbackHelper::callback, &helper, std::placeholders::_1);
  static_assert(deprecated_subscription_callback<decltype(shared_ptr), Empty>);
  static_assert(deprecated_subscription_callback<decltype(shared_ptr) &, Empty>);
  static_assert(deprecated_subscription_callback<decltype(shared_ptr_info), Empty>);
  static_assert(deprecated_subscription_callback<decltype(serialized), Empty>);
  static_assert(deprecated_subscription_callback<decltype(serialized_info), Empty>);
  static_assert(deprecated_subscription_callback<decltype(bind), Empty>);
  static_assert(deprecated_subscription_callback<void (*)(std::shared_ptr<Empty>), Empty>);
  static_assert(
    deprecated_subscription_callback<std::function<void(std::shared_ptr<Empty>)>, Empty>);
  static_assert(deprecated_subscription_callback<decltype(custom), MyTA>);
  static_assert(deprecated_subscription_callback<decltype(shared_ptr), MyTA>);
  static_assert(deprecated_subscription_callback<decltype(serialized), rclcpp::SerializedMessage>);

  // Not deprecated
  auto const_shared_ptr = [](std::shared_ptr<const Empty>) {};
  auto const_shared_ptr_info = [](std::shared_ptr<const Empty>, const rclcpp::MessageInfo &) {};
  auto const_ref = [](const Empty &) {};
  auto unique_ptr = [](std::unique_ptr<Empty>) {};
  auto const_ref_shared_const_ptr = [](const std::shared_ptr<const Empty> &) {};
  auto const_serialized = [](std::shared_ptr<const rclcpp::SerializedMessage>) {};
  auto const_custom = [](std::shared_ptr<const MyEmpty>) {};
  auto const_bind = std::bind(
    &DeprecatedSubscriptionCallbackHelper::const_callback, &helper, std::placeholders::_1);
  static_assert(!deprecated_subscription_callback<decltype(const_shared_ptr), Empty>);
  static_assert(!deprecated_subscription_callback<decltype(const_shared_ptr_info), Empty>);
  static_assert(!deprecated_subscription_callback<decltype(const_ref), Empty>);
  static_assert(!deprecated_subscription_callback<decltype(unique_ptr), Empty>);
  static_assert(!deprecated_subscription_callback<decltype(const_ref_shared_const_ptr), Empty>);
  static_assert(!deprecated_subscription_callback<decltype(const_serialized), Empty>);
  static_assert(!deprecated_subscription_callback<decltype(const_bind), Empty>);
  static_assert(!deprecated_subscription_callback<decltype(const_custom), MyTA>);
  static_assert(!deprecated_subscription_callback<decltype(const_shared_ptr), MyTA>);

  // Not callable, e.g., when checking an overload that does not match the call
  static_assert(!deprecated_subscription_callback<int, Empty>);
  static_assert(!deprecated_subscription_callback<const rclcpp::SubscriptionOptions &, Empty>);
}

TEST_F(TestAnySubscriptionCallback, construct_destruct) {
  // Default constructor.
  rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> asc1;

  // Constructor with allocator.
  std::allocator<void> allocator;
  rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> asc2(allocator);
}

TEST_F(TestAnySubscriptionCallback, is_serialized_message_callback) {
  {
    rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> asc;
    asc.set([](const rclcpp::SerializedMessage &) {});
    EXPECT_TRUE(asc.is_serialized_message_callback());
    EXPECT_NO_THROW(
      asc.dispatch(
        std::make_shared<rclcpp::SerializedMessage>(),
        rclcpp::MessageInfo{}));
  }
  {
    rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> asc;
    asc.set([](const rclcpp::SerializedMessage &, const rclcpp::MessageInfo &) {});
    EXPECT_TRUE(asc.is_serialized_message_callback());
    EXPECT_NO_THROW(
      asc.dispatch(
        std::make_shared<rclcpp::SerializedMessage>(),
        rclcpp::MessageInfo{}));
  }
  {
    rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> asc;
    asc.set([](std::unique_ptr<rclcpp::SerializedMessage>) {});
    EXPECT_TRUE(asc.is_serialized_message_callback());
    EXPECT_NO_THROW(
      asc.dispatch(
        std::make_shared<rclcpp::SerializedMessage>(),
        rclcpp::MessageInfo{}));
  }
  {
    rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> asc;
    asc.set([](std::unique_ptr<rclcpp::SerializedMessage>, const rclcpp::MessageInfo &) {});
    EXPECT_TRUE(asc.is_serialized_message_callback());
    EXPECT_NO_THROW(
      asc.dispatch(
        std::make_shared<rclcpp::SerializedMessage>(),
        rclcpp::MessageInfo{}));
  }
  {
    rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> asc;
    asc.set([](std::shared_ptr<const rclcpp::SerializedMessage>) {});
    EXPECT_TRUE(asc.is_serialized_message_callback());
    EXPECT_NO_THROW(
      asc.dispatch(
        std::make_shared<rclcpp::SerializedMessage>(),
        rclcpp::MessageInfo{}));
  }
  {
    rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> asc;
    asc.set([](std::shared_ptr<const rclcpp::SerializedMessage>, const rclcpp::MessageInfo &) {});
    EXPECT_TRUE(asc.is_serialized_message_callback());
    EXPECT_NO_THROW(
      asc.dispatch(
        std::make_shared<rclcpp::SerializedMessage>(),
        rclcpp::MessageInfo{}));
  }
  {
    rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> asc;
    asc.set([](const std::shared_ptr<const rclcpp::SerializedMessage> &) {});
    EXPECT_TRUE(asc.is_serialized_message_callback());
    EXPECT_NO_THROW(
      asc.dispatch(
        std::make_shared<rclcpp::SerializedMessage>(),
        rclcpp::MessageInfo{}));
  }
  {
    rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> asc;
    asc.set(
      [](
        const std::shared_ptr<const rclcpp::SerializedMessage> &,
        const rclcpp::MessageInfo &) {});
    EXPECT_TRUE(asc.is_serialized_message_callback());
    EXPECT_NO_THROW(
      asc.dispatch(
        std::make_shared<rclcpp::SerializedMessage>(),
        rclcpp::MessageInfo{}));
  }
}

TEST_F(TestAnySubscriptionCallback, unset_dispatch_throw) {
  EXPECT_THROW(
    any_subscription_callback_.dispatch(msg_shared_ptr_, message_info_),
    std::runtime_error);
  EXPECT_THROW(
    any_subscription_callback_.dispatch_intra_process(msg_shared_ptr_, message_info_),
    std::runtime_error);
  EXPECT_THROW(
    any_subscription_callback_.dispatch_intra_process(get_unique_ptr_msg(), message_info_),
    std::runtime_error);
}

TEST_F(TestAnySubscriptionCallback, unset_queries) {
  EXPECT_FALSE(any_subscription_callback_.use_take_shared_method());
  EXPECT_FALSE(any_subscription_callback_.is_serialized_message_callback());
}

// An empty std::function is the same as no callback, whichever signature it has.
template<typename SignatureT>
void
expect_empty_function_is_unset()
{
  using test_msgs::msg::Empty;
  rclcpp::MessageInfo message_info;
  rclcpp::AnySubscriptionCallback<Empty> asc;
  // Replace a callback, so that this also covers clearing one which was set before.
  asc.set([](const Empty &) {});
  asc.set(std::function<SignatureT>());

  EXPECT_FALSE(asc.use_take_shared_method());
  EXPECT_FALSE(asc.is_serialized_message_callback());
  EXPECT_THROW(asc.dispatch(std::make_shared<Empty>(), message_info), std::runtime_error);
  EXPECT_THROW(
    asc.dispatch(std::make_shared<rclcpp::SerializedMessage>(), message_info),
    std::runtime_error);
  EXPECT_THROW(
    asc.dispatch_intra_process(std::make_shared<const Empty>(), message_info),
    std::runtime_error);
  EXPECT_THROW(
    asc.dispatch_intra_process(std::make_unique<Empty>(), message_info),
    std::runtime_error);
}

TEST_F(TestAnySubscriptionCallback, empty_function_is_unset) {
  using test_msgs::msg::Empty;
  using rclcpp::MessageInfo;
  using rclcpp::SerializedMessage;
  expect_empty_function_is_unset<void(const Empty &)>();
  expect_empty_function_is_unset<void(const Empty &, const MessageInfo &)>();
  expect_empty_function_is_unset<void(std::unique_ptr<Empty>)>();
  expect_empty_function_is_unset<void(std::shared_ptr<const Empty>)>();
  expect_empty_function_is_unset<void(const std::shared_ptr<const Empty> &)>();
  expect_empty_function_is_unset<void(const SerializedMessage &)>();
  expect_empty_function_is_unset<void(std::shared_ptr<const SerializedMessage>)>();
}

TEST_F(TestAnySubscriptionCallback, copy_is_independent) {
  int first_count = 0;
  int second_count = 0;
  any_subscription_callback_.set(
    [&first_count](const test_msgs::msg::Empty &) {++first_count;});

  rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> copy(any_subscription_callback_);
  any_subscription_callback_.set(
    [&second_count](std::unique_ptr<test_msgs::msg::Empty>) {++second_count;});

  EXPECT_TRUE(copy.use_take_shared_method());
  EXPECT_FALSE(any_subscription_callback_.use_take_shared_method());
  copy.dispatch(msg_shared_ptr_, message_info_);
  EXPECT_EQ(1, first_count);
  EXPECT_EQ(0, second_count);
  any_subscription_callback_.dispatch(msg_shared_ptr_, message_info_);
  EXPECT_EQ(1, first_count);
  EXPECT_EQ(1, second_count);
}

TEST_F(TestAnySubscriptionCallback, copy_keeps_disabled_state) {
  int callback_count = 0;
  any_subscription_callback_.set(
    [&callback_count](const test_msgs::msg::Empty &) {++callback_count;});
  any_subscription_callback_.disable();

  rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> copy(any_subscription_callback_);
  copy.dispatch(msg_shared_ptr_, message_info_);
  EXPECT_EQ(0, callback_count);
  copy.enable();
  copy.dispatch(msg_shared_ptr_, message_info_);
  EXPECT_EQ(1, callback_count);
}

// Check the queries for a signature, with and without the message info.
template<typename MessageT, typename ArgT>
void
expect_queries(bool use_take_shared_method, bool is_serialized_message_callback)
{
  rclcpp::AnySubscriptionCallback<MessageT> asc;
  asc.set(std::function<void(ArgT)>([](ArgT) {}));
  EXPECT_EQ(use_take_shared_method, asc.use_take_shared_method());
  EXPECT_EQ(is_serialized_message_callback, asc.is_serialized_message_callback());

  asc.set(
    std::function<void(ArgT, const rclcpp::MessageInfo &)>(
      [](ArgT, const rclcpp::MessageInfo &) {}));
  EXPECT_EQ(use_take_shared_method, asc.use_take_shared_method());
  EXPECT_EQ(is_serialized_message_callback, asc.is_serialized_message_callback());
}

template<typename MessageT, typename ArgMessageT>
void
expect_queries_for_message(bool const_uses_take_shared_method, bool is_serialized_message_callback)
{
  const bool serialized = is_serialized_message_callback;
  expect_queries<MessageT, const ArgMessageT &>(const_uses_take_shared_method, serialized);
  expect_queries<MessageT, std::shared_ptr<const ArgMessageT>>(
    const_uses_take_shared_method, serialized);
  expect_queries<MessageT, const std::shared_ptr<const ArgMessageT> &>(
    const_uses_take_shared_method, serialized);
  expect_queries<MessageT, std::unique_ptr<ArgMessageT>>(false, serialized);
  expect_queries<MessageT, std::shared_ptr<ArgMessageT>>(false, serialized);
}

TEST_F(TestAnySubscriptionCallback, queries_for_every_signature) {
  expect_queries_for_message<test_msgs::msg::Empty, test_msgs::msg::Empty>(true, false);
  expect_queries_for_message<test_msgs::msg::Empty, rclcpp::SerializedMessage>(false, true);
}

TEST_F(TestAnySubscriptionCallbackTA, queries_for_every_signature) {
  expect_queries_for_message<MyTA, MyEmpty>(true, false);
  // The message has to be converted, so there is nothing to share.
  expect_queries_for_message<MyTA, test_msgs::msg::Empty>(false, false);
  expect_queries_for_message<MyTA, rclcpp::SerializedMessage>(false, true);
}

// An intra-process message is passed on without copying it whenever the signature allows that.
template<typename MessageT, typename SubscribedT>
void
expect_intra_process_does_not_copy()
{
  rclcpp::AnySubscriptionCallback<MessageT> asc;
  rclcpp::MessageInfo message_info;
  const SubscribedT * received = nullptr;
  // The message is kept alive, so that a copy can't get the same address.
  std::shared_ptr<const SubscribedT> keep;

  auto check = [&](bool shared_is_copied) {
      auto unique_msg = std::make_unique<SubscribedT>();
      const SubscribedT * sent = unique_msg.get();
      asc.dispatch_intra_process(std::move(unique_msg), message_info);
      EXPECT_EQ(sent, received);

      auto shared_msg = std::make_shared<const SubscribedT>();
      asc.dispatch_intra_process(shared_msg, message_info);
      EXPECT_EQ(shared_is_copied, shared_msg.get() != received);
    };

  asc.set([&](const SubscribedT & msg) {received = &msg;});
  check(false);
  asc.set([&](std::shared_ptr<const SubscribedT> msg) {received = msg.get(); keep = msg;});
  check(false);
  asc.set([&](std::unique_ptr<SubscribedT> msg) {received = msg.get(); keep = std::move(msg);});
  check(true);
}

TEST_F(TestAnySubscriptionCallback, intra_process_does_not_copy) {
  expect_intra_process_does_not_copy<test_msgs::msg::Empty, test_msgs::msg::Empty>();
}

TEST_F(TestAnySubscriptionCallbackTA, intra_process_does_not_copy) {
  expect_intra_process_does_not_copy<MyTA, MyEmpty>();
}

// Check that SelectSignature finds the alternative which assigning to the variant would select.
template<typename MessageT, typename ... ArgsT>
void
expect_same_selection_as_variant()
{
  using VariantT = typename rclcpp::detail::AnySubscriptionCallbackHelper<
    MessageT, std::allocator<void>>::variant_type;
  using FunctionT = std::function<void(ArgsT...)>;
  using SelectedT = typename rclcpp::detail::SelectSignature<FunctionT, VariantT>::type;

  static_assert(std::is_assignable_v<VariantT &, FunctionT> == !std::is_void_v<SelectedT>);
  if constexpr (!std::is_void_v<SelectedT>) {
    VariantT variant;
    variant = FunctionT([](ArgsT ...) {});
    EXPECT_TRUE(std::holds_alternative<SelectedT>(variant)) << "index " << variant.index();
  }
}

template<typename MessageT, typename ArgT>
void
expect_same_selection_with_and_without_info()
{
  expect_same_selection_as_variant<MessageT, ArgT>();
  expect_same_selection_as_variant<MessageT, ArgT, const rclcpp::MessageInfo &>();
  expect_same_selection_as_variant<MessageT, ArgT, rclcpp::MessageInfo>();
}

template<typename MessageT, typename ArgMessageT>
void
expect_same_selection_for_message()
{
  expect_same_selection_with_and_without_info<MessageT, ArgMessageT>();
  expect_same_selection_with_and_without_info<MessageT, ArgMessageT &>();
  expect_same_selection_with_and_without_info<MessageT, const ArgMessageT &>();
  expect_same_selection_with_and_without_info<MessageT, std::unique_ptr<ArgMessageT>>();
  expect_same_selection_with_and_without_info<MessageT, std::shared_ptr<ArgMessageT>>();
  expect_same_selection_with_and_without_info<MessageT, std::shared_ptr<const ArgMessageT>>();
  expect_same_selection_with_and_without_info<MessageT, const std::shared_ptr<ArgMessageT> &>();
  expect_same_selection_with_and_without_info<
    MessageT, const std::shared_ptr<const ArgMessageT> &>();
}

template<typename MessageT>
void
expect_same_selection_for_all_messages()
{
  expect_same_selection_for_message<MessageT, test_msgs::msg::Empty>();
  expect_same_selection_for_message<MessageT, MyEmpty>();
  expect_same_selection_for_message<MessageT, rclcpp::SerializedMessage>();
}

TEST(TestSelectSignature, same_as_variant_assignment) {
  expect_same_selection_for_all_messages<test_msgs::msg::Empty>();
  expect_same_selection_for_all_messages<MyTA>();
  expect_same_selection_for_all_messages<rclcpp::SerializedMessage>();
}

//
// Testing disable and enable callbacks
//
TEST_F(TestAnySubscriptionCallback, disable_enable_callbacks) {
  std::atomic<int> callback_count{0};

  rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> asc;
  asc.set([&callback_count](const test_msgs::msg::Empty &) {
      ++callback_count;
  });

  // Callback should work initially
  asc.dispatch(msg_shared_ptr_, message_info_);
  EXPECT_EQ(1, callback_count.load());

  // Disable and verify callback is not called
  asc.disable();
  asc.dispatch(msg_shared_ptr_, message_info_);
  EXPECT_EQ(1, callback_count.load());  // Count should not increase

  // Enable and verify callback works again
  asc.enable();
  asc.dispatch(msg_shared_ptr_, message_info_);
  EXPECT_EQ(2, callback_count.load());
}

TEST_F(TestAnySubscriptionCallback, disable_enable_callbacks_intra_process) {
  std::atomic<int> callback_count{0};

  rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> asc;
  asc.set([&callback_count](std::shared_ptr<const test_msgs::msg::Empty>) {
      ++callback_count;
  });

  // Callback should work initially
  asc.dispatch_intra_process(msg_shared_ptr_, message_info_);
  EXPECT_EQ(1, callback_count.load());

  // Disable and verify callback is not called
  asc.disable();
  asc.dispatch_intra_process(msg_shared_ptr_, message_info_);
  EXPECT_EQ(1, callback_count.load());

  // Enable and verify callback works again
  asc.enable();
  asc.dispatch_intra_process(msg_shared_ptr_, message_info_);
  EXPECT_EQ(2, callback_count.load());
}

TEST_F(TestAnySubscriptionCallback, disable_enable_callbacks_unique_ptr) {
  std::atomic<int> callback_count{0};

  rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> asc;
  asc.set([&callback_count](std::unique_ptr<test_msgs::msg::Empty>) {
      ++callback_count;
  });

  // Callback should work initially
  asc.dispatch_intra_process(get_unique_ptr_msg(), message_info_);
  EXPECT_EQ(1, callback_count.load());

  // Disable and verify callback is not called
  asc.disable();
  asc.dispatch_intra_process(get_unique_ptr_msg(), message_info_);
  EXPECT_EQ(1, callback_count.load());

  // Enable and verify callback works again
  asc.enable();
  asc.dispatch_intra_process(get_unique_ptr_msg(), message_info_);
  EXPECT_EQ(2, callback_count.load());
}

TEST_F(TestAnySubscriptionCallback, disable_enable_serialized_message) {
  std::atomic<int> callback_count{0};

  rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> asc;
  asc.set([&callback_count](const rclcpp::SerializedMessage &) {
      ++callback_count;
  });

  auto serialized_msg = std::make_shared<rclcpp::SerializedMessage>();

  // Callback should work initially
  asc.dispatch(serialized_msg, message_info_);
  EXPECT_EQ(1, callback_count.load());

  // Disable and verify callback is not called
  asc.disable();
  asc.dispatch(serialized_msg, message_info_);
  EXPECT_EQ(1, callback_count.load());

  // Enable and verify callback works again
  asc.enable();
  asc.dispatch(serialized_msg, message_info_);
  EXPECT_EQ(2, callback_count.load());
}

TEST_F(TestAnySubscriptionCallbackTA, disable_enable_callbacks_type_adapter) {
  std::atomic<int> callback_count{0};

  rclcpp::AnySubscriptionCallback<MyTA> asc;
  asc.set([&callback_count](const MyEmpty &) {
      ++callback_count;
  });

  // Callback should work initially
  asc.dispatch_intra_process(msg_shared_ptr_, message_info_);
  EXPECT_EQ(1, callback_count.load());

  // Disable and verify callback is not called
  asc.disable();
  asc.dispatch_intra_process(msg_shared_ptr_, message_info_);
  EXPECT_EQ(1, callback_count.load());

  // Enable and verify callback works again
  asc.enable();
  asc.dispatch_intra_process(msg_shared_ptr_, message_info_);
  EXPECT_EQ(2, callback_count.load());
}

// Taking the message by value is not a signature of its own, it uses the const reference one.
TEST_F(TestAnySubscriptionCallback, message_by_value) {
  int callback_count = 0;
  rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty> asc;

  asc.set([&callback_count](test_msgs::msg::Empty) {++callback_count;});
  EXPECT_TRUE(asc.use_take_shared_method());
  asc.dispatch(msg_shared_ptr_, message_info_);
  asc.dispatch_intra_process(msg_shared_ptr_, message_info_);
  asc.dispatch_intra_process(get_unique_ptr_msg(), message_info_);
  EXPECT_EQ(3, callback_count);

  asc.set([&callback_count](test_msgs::msg::Empty, rclcpp::MessageInfo) {++callback_count;});
  asc.dispatch(msg_shared_ptr_, message_info_);
  EXPECT_EQ(4, callback_count);

  asc.set(std::function<void(test_msgs::msg::Empty)>());
  EXPECT_THROW(asc.dispatch(msg_shared_ptr_, message_info_), std::runtime_error);
}

TEST_F(TestAnySubscriptionCallbackTA, message_by_value_type_adapter) {
  int custom_count = 0;
  int ros_count = 0;
  rclcpp::AnySubscriptionCallback<MyTA> asc;

  asc.set([&custom_count](MyEmpty) {++custom_count;});
  asc.dispatch(std::make_shared<test_msgs::msg::Empty>(), message_info_);
  asc.dispatch_intra_process(msg_shared_ptr_, message_info_);
  EXPECT_EQ(2, custom_count);

  asc.set([&ros_count](test_msgs::msg::Empty) {++ros_count;});
  asc.dispatch(std::make_shared<test_msgs::msg::Empty>(), message_info_);
  asc.dispatch_intra_process(msg_shared_ptr_, message_info_);
  EXPECT_EQ(2, ros_count);
}

//
// Parameterized test to test across all callback types and dispatch types.
//

template<typename MessageT>
class InstanceContextImpl
{
public:
  InstanceContextImpl() = default;
  virtual ~InstanceContextImpl() = default;

  explicit InstanceContextImpl(rclcpp::AnySubscriptionCallback<MessageT> asc)
  : any_subscription_callback_(asc)
  {}

  virtual
  rclcpp::AnySubscriptionCallback<MessageT>
  get_any_subscription_callback_to_test() const
  {
    return any_subscription_callback_;
  }

protected:
  rclcpp::AnySubscriptionCallback<MessageT> any_subscription_callback_;
};

template<typename MessageT>
class InstanceContext
{
public:
  InstanceContext(const std::string & name, std::shared_ptr<InstanceContextImpl<MessageT>> impl)
  : name(name), impl_(impl)
  {}

  InstanceContext(
    const std::string & name,
    rclcpp::AnySubscriptionCallback<MessageT> asc)
  : name(name), impl_(std::make_shared<InstanceContextImpl<MessageT>>(asc))
  {}

  InstanceContext(const InstanceContext & other)
  : InstanceContext(other.name, other.impl_) {}

  rclcpp::AnySubscriptionCallback<MessageT>
  get_any_subscription_callback_to_test() const
  {
    return impl_->get_any_subscription_callback_to_test();
  }

  std::string name;

protected:
  std::shared_ptr<InstanceContextImpl<MessageT>> impl_;
};

class DispatchTests
  : public TestAnySubscriptionCallback,
  public ::testing::WithParamInterface<InstanceContext<test_msgs::msg::Empty>>
{};

class DispatchTestsWithTA
  : public TestAnySubscriptionCallbackTA,
  public ::testing::WithParamInterface<InstanceContext<MyTA>>
{};

auto
format_parameter(const ::testing::TestParamInfo<DispatchTests::ParamType> & info)
{
  return info.param.name;
}

auto
format_parameter_with_ta(const ::testing::TestParamInfo<DispatchTestsWithTA::ParamType> & info)
{
  return info.param.name;
}

/* Testing dispatch with shared_ptr<MessageT> as input */
TEST_P(DispatchTests, test_inter_shared_dispatch) {
  auto any_subscription_callback_to_test = GetParam().get_any_subscription_callback_to_test();
  any_subscription_callback_to_test.dispatch(msg_shared_ptr_, message_info_);
}

/* Testing dispatch with shared_ptr<const MessageT> as input */
TEST_P(DispatchTests, test_intra_shared_dispatch) {
  auto any_subscription_callback_to_test = GetParam().get_any_subscription_callback_to_test();
  any_subscription_callback_to_test.dispatch_intra_process(msg_shared_ptr_, message_info_);
}

/* Testing dispatch with unique_ptr<MessageT> as input */
TEST_P(DispatchTests, test_intra_unique_dispatch) {
  auto any_subscription_callback_to_test = GetParam().get_any_subscription_callback_to_test();
  any_subscription_callback_to_test.dispatch_intra_process(get_unique_ptr_msg(), message_info_);
}

/* Testing dispatch with shared_ptr<const MessageT> as input */
TEST_P(DispatchTestsWithTA, test_intra_shared_dispatch) {
  auto any_subscription_callback_to_test = GetParam().get_any_subscription_callback_to_test();
  any_subscription_callback_to_test.dispatch_intra_process(msg_shared_ptr_, message_info_);
}

/* Testing dispatch with unique_ptr<MessageT> as input */
TEST_P(DispatchTestsWithTA, test_intra_unique_dispatch) {
  auto any_subscription_callback_to_test = GetParam().get_any_subscription_callback_to_test();
  any_subscription_callback_to_test.dispatch_intra_process(get_unique_ptr_msg(), message_info_);
}

// Generic classes for testing callbacks using std::bind to class methods.
template<typename MessageT, typename ... CallbackArgs>
class BindContextImpl : public InstanceContextImpl<MessageT>
{
  static constexpr size_t number_of_callback_args{sizeof...(CallbackArgs)};

public:
  using InstanceContextImpl<MessageT>::InstanceContextImpl;
  virtual ~BindContextImpl() = default;

  void on_message(CallbackArgs ...) const {}

  rclcpp::AnySubscriptionCallback<MessageT>
  get_any_subscription_callback_to_test() const override
  {
    if constexpr (number_of_callback_args == 1) {
      return rclcpp::AnySubscriptionCallback<MessageT>().set(
        std::bind(&BindContextImpl::on_message, this, std::placeholders::_1)
      );
    } else {
      return rclcpp::AnySubscriptionCallback<MessageT>().set(
        std::bind(&BindContextImpl::on_message, this, std::placeholders::_1, std::placeholders::_2)
      );
    }
  }
};

template<typename MessageT, typename ... CallbackArgs>
class BindContext : public InstanceContext<MessageT>
{
public:
  explicit BindContext(const std::string & name)
  : InstanceContext<MessageT>(name, std::make_shared<BindContextImpl<MessageT, CallbackArgs ...>>())
  {}
};

//
// Versions of `const MessageT &`
//
void const_ref_free_func(const test_msgs::msg::Empty &) {}
void const_ref_w_info_free_func(const test_msgs::msg::Empty &, const rclcpp::MessageInfo &) {}

INSTANTIATE_TEST_SUITE_P(
  ConstRefCallbackTests,
  DispatchTests,
  ::testing::Values(
    // lambda
    InstanceContext{"lambda", rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        [](const test_msgs::msg::Empty &) {})},
    InstanceContext{"lambda_with_info",
      rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        [](const test_msgs::msg::Empty &, const rclcpp::MessageInfo &) {})},
    // free function
    InstanceContext{"free_function", rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        const_ref_free_func)},
    InstanceContext{"free_function_with_info",
      rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        const_ref_w_info_free_func)},
    // bind function
    BindContext<test_msgs::msg::Empty, const test_msgs::msg::Empty &>("bind_method"),
    BindContext<test_msgs::msg::Empty, const test_msgs::msg::Empty &, const rclcpp::MessageInfo &>(
      "bind_method_with_info")
  ),
  format_parameter
);

void const_ref_ta_free_func(const MyEmpty &) {}
void const_ref_ta_w_info_free_func(const MyEmpty &, const rclcpp::MessageInfo &) {}

INSTANTIATE_TEST_SUITE_P(
  ConstRefTACallbackTests,
  DispatchTestsWithTA,
  ::testing::Values(
    // lambda
    InstanceContext<MyTA>{"lambda_ta", rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](const MyEmpty &) {})},
    InstanceContext<MyTA>{"lambda_ta_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](const MyEmpty &, const rclcpp::MessageInfo &) {})},
    InstanceContext<MyTA>{"lambda", rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](const test_msgs::msg::Empty &) {})},
    InstanceContext<MyTA>{"lambda_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](const test_msgs::msg::Empty &, const rclcpp::MessageInfo &) {})},
    // free function
    InstanceContext<MyTA>{"free_function_ta", rclcpp::AnySubscriptionCallback<MyTA>().set(
        const_ref_ta_free_func)},
    InstanceContext<MyTA>{"free_function_ta_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        const_ref_ta_w_info_free_func)},
    InstanceContext<MyTA>{"free_function", rclcpp::AnySubscriptionCallback<MyTA>().set(
        const_ref_free_func)},
    InstanceContext<MyTA>{"free_function_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        const_ref_w_info_free_func)},
    // bind function
    BindContext<MyTA, const MyEmpty &>("bind_method_ta"),
    BindContext<MyTA, const MyEmpty &, const rclcpp::MessageInfo &>(
      "bind_method_ta_with_info"),
    BindContext<MyTA, const test_msgs::msg::Empty &>("bind_method"),
    BindContext<MyTA, const test_msgs::msg::Empty &, const rclcpp::MessageInfo &>(
      "bind_method_with_info")
  ),
  format_parameter_with_ta
);

//
// Versions of `std::unique_ptr<MessageT, MessageDeleter>`
//
void unique_ptr_free_func(std::unique_ptr<test_msgs::msg::Empty>) {}
void unique_ptr_w_info_free_func(
  std::unique_ptr<test_msgs::msg::Empty>, const rclcpp::MessageInfo &)
{}

INSTANTIATE_TEST_SUITE_P(
  UniquePtrCallbackTests,
  DispatchTests,
  ::testing::Values(
    // lambda
    InstanceContext{"lambda", rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        [](std::unique_ptr<test_msgs::msg::Empty>) {})},
    InstanceContext{"lambda_with_info",
      rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        [](std::unique_ptr<test_msgs::msg::Empty>, const rclcpp::MessageInfo &) {})},
    // free function
    InstanceContext{"free_function", rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        unique_ptr_free_func)},
    InstanceContext{"free_function_with_info",
      rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        unique_ptr_w_info_free_func)},
    // bind function
    BindContext<test_msgs::msg::Empty, std::unique_ptr<test_msgs::msg::Empty>>("bind_method"),
    BindContext<
      test_msgs::msg::Empty,
      std::unique_ptr<test_msgs::msg::Empty>,
      const rclcpp::MessageInfo &
    >("bind_method_with_info")
  ),
  format_parameter
);

void unique_ptr_ta_free_func(std::unique_ptr<MyEmpty>) {}
void unique_ptr_ta_w_info_free_func(std::unique_ptr<MyEmpty>, const rclcpp::MessageInfo &) {}

INSTANTIATE_TEST_SUITE_P(
  UniquePtrCallbackTests,
  DispatchTestsWithTA,
  ::testing::Values(
    // lambda
    InstanceContext<MyTA>{"lambda_ta", rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](std::unique_ptr<MyEmpty>) {})},
    InstanceContext<MyTA>{"lambda_ta_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](std::unique_ptr<MyEmpty>, const rclcpp::MessageInfo &) {})},
    InstanceContext<MyTA>{"lambda", rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](std::unique_ptr<test_msgs::msg::Empty>) {})},
    InstanceContext<MyTA>{"lambda_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](std::unique_ptr<test_msgs::msg::Empty>, const rclcpp::MessageInfo &) {})},
    // free function
    InstanceContext<MyTA>{"free_function_ta", rclcpp::AnySubscriptionCallback<MyTA>().set(
        unique_ptr_ta_free_func)},
    InstanceContext<MyTA>{"free_function_ta_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        unique_ptr_ta_w_info_free_func)},
    InstanceContext<MyTA>{"free_function", rclcpp::AnySubscriptionCallback<MyTA>().set(
        unique_ptr_free_func)},
    InstanceContext<MyTA>{"free_function_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        unique_ptr_w_info_free_func)},
    // bind function
    BindContext<MyTA, std::unique_ptr<test_msgs::msg::Empty>>("bind_method_ta"),
    BindContext<MyTA, std::unique_ptr<test_msgs::msg::Empty>, const rclcpp::MessageInfo &>(
      "bind_method_ta_with_info"),
    BindContext<MyTA, std::unique_ptr<test_msgs::msg::Empty>>("bind_method"),
    BindContext<MyTA, std::unique_ptr<test_msgs::msg::Empty>, const rclcpp::MessageInfo &>(
      "bind_method_with_info")
  ),
  format_parameter_with_ta
);

//
// Versions of `std::shared_ptr<const MessageT>`
//
void shared_const_ptr_free_func(std::shared_ptr<const test_msgs::msg::Empty>) {}
void shared_const_ptr_w_info_free_func(
  std::shared_ptr<const test_msgs::msg::Empty>, const rclcpp::MessageInfo &)
{}

INSTANTIATE_TEST_SUITE_P(
  SharedConstPtrCallbackTests,
  DispatchTests,
  ::testing::Values(
    // lambda
    InstanceContext{"lambda", rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        [](std::shared_ptr<const test_msgs::msg::Empty>) {})},
    InstanceContext{"lambda_with_info",
      rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        [](std::shared_ptr<const test_msgs::msg::Empty>, const rclcpp::MessageInfo &) {})},
    // free function
    InstanceContext{"free_function", rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        shared_const_ptr_free_func)},
    InstanceContext{"free_function_with_info",
      rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        shared_const_ptr_w_info_free_func)},
    // bind function
    BindContext<test_msgs::msg::Empty, std::shared_ptr<const test_msgs::msg::Empty>>("bind_method"),
    BindContext<test_msgs::msg::Empty, std::shared_ptr<const test_msgs::msg::Empty>,
    const rclcpp::MessageInfo &>(
      "bind_method_with_info")
  ),
  format_parameter
);

void shared_const_ptr_ta_free_func(std::shared_ptr<const MyEmpty>) {}
void shared_const_ptr_ta_w_info_free_func(
  std::shared_ptr<const MyEmpty>, const rclcpp::MessageInfo &)
{}

INSTANTIATE_TEST_SUITE_P(
  SharedConstPtrCallbackTests,
  DispatchTestsWithTA,
  ::testing::Values(
    // lambda
    InstanceContext<MyTA>{"lambda_ta", rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](std::shared_ptr<const MyEmpty>) {})},
    InstanceContext<MyTA>{"lambda_ta_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](std::shared_ptr<const MyEmpty>, const rclcpp::MessageInfo &) {})},
    InstanceContext<MyTA>{"lambda", rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](std::shared_ptr<const test_msgs::msg::Empty>) {})},
    InstanceContext<MyTA>{"lambda_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](std::shared_ptr<const test_msgs::msg::Empty>, const rclcpp::MessageInfo &) {})},
    // free function
    InstanceContext<MyTA>{"free_function_ta", rclcpp::AnySubscriptionCallback<MyTA>().set(
        shared_const_ptr_ta_free_func)},
    InstanceContext<MyTA>{"free_function_ta_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        shared_const_ptr_ta_w_info_free_func)},
    InstanceContext<MyTA>{"free_function", rclcpp::AnySubscriptionCallback<MyTA>().set(
        shared_const_ptr_free_func)},
    InstanceContext<MyTA>{"free_function_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        shared_const_ptr_w_info_free_func)},
    // bind function
    BindContext<MyTA, std::shared_ptr<const MyEmpty>>("bind_method_ta"),
    BindContext<MyTA, std::shared_ptr<const MyEmpty>, const rclcpp::MessageInfo &>(
      "bind_method_ta_with_info"),
    BindContext<MyTA, std::shared_ptr<const test_msgs::msg::Empty>>("bind_method"),
    BindContext<MyTA, std::shared_ptr<const test_msgs::msg::Empty>, const rclcpp::MessageInfo &>(
      "bind_method_with_info")
  ),
  format_parameter_with_ta
);

//
// Versions of `const std::shared_ptr<const MessageT> &`
//
void const_ref_shared_const_ptr_free_func(const std::shared_ptr<const test_msgs::msg::Empty> &) {}
void const_ref_shared_const_ptr_w_info_free_func(
  const std::shared_ptr<const test_msgs::msg::Empty> &, const rclcpp::MessageInfo &)
{}

INSTANTIATE_TEST_SUITE_P(
  ConstRefSharedConstPtrCallbackTests,
  DispatchTests,
  ::testing::Values(
    // lambda
    InstanceContext{"lambda", rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        [](const std::shared_ptr<const test_msgs::msg::Empty> &) {})},
    InstanceContext{"lambda_with_info",
      rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        [](const std::shared_ptr<const test_msgs::msg::Empty> &, const rclcpp::MessageInfo &) {})},
    // free function
    InstanceContext{"free_function", rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        const_ref_shared_const_ptr_free_func)},
    InstanceContext{"free_function_with_info",
      rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        const_ref_shared_const_ptr_w_info_free_func)},
    // bind function
    BindContext<test_msgs::msg::Empty,
    const std::shared_ptr<const test_msgs::msg::Empty> &>("bind_method"),
    BindContext<test_msgs::msg::Empty, const std::shared_ptr<const test_msgs::msg::Empty> &,
    const rclcpp::MessageInfo &>(
      "bind_method_with_info")
  ),
  format_parameter
);

void const_ref_shared_const_ptr_ta_free_func(const std::shared_ptr<const MyEmpty> &) {}
void const_ref_shared_const_ptr_ta_w_info_free_func(
  const std::shared_ptr<const MyEmpty> &, const rclcpp::MessageInfo &)
{}

INSTANTIATE_TEST_SUITE_P(
  ConstRefSharedConstPtrCallbackTests,
  DispatchTestsWithTA,
  ::testing::Values(
    // lambda
    InstanceContext<MyTA>{"lambda_ta", rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](const std::shared_ptr<const MyEmpty> &) {})},
    InstanceContext<MyTA>{"lambda_ta_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](const std::shared_ptr<const MyEmpty> &, const rclcpp::MessageInfo &) {})},
    InstanceContext<MyTA>{"lambda", rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](const std::shared_ptr<const test_msgs::msg::Empty> &) {})},
    InstanceContext<MyTA>{"lambda_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](const std::shared_ptr<const test_msgs::msg::Empty> &, const rclcpp::MessageInfo &) {})},
    // free function
    InstanceContext<MyTA>{"free_function_ta", rclcpp::AnySubscriptionCallback<MyTA>().set(
        const_ref_shared_const_ptr_ta_free_func)},
    InstanceContext<MyTA>{"free_function_ta_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        const_ref_shared_const_ptr_ta_w_info_free_func)},
    InstanceContext<MyTA>{"free_function", rclcpp::AnySubscriptionCallback<MyTA>().set(
        const_ref_shared_const_ptr_free_func)},
    InstanceContext<MyTA>{"free_function_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        const_ref_shared_const_ptr_w_info_free_func)},
    // bind function
    BindContext<MyTA, const std::shared_ptr<const MyEmpty> &>("bind_method_ta"),
    BindContext<MyTA, const std::shared_ptr<const MyEmpty> &, const rclcpp::MessageInfo &>(
      "bind_method_ta_with_info"),
    BindContext<MyTA, const std::shared_ptr<const test_msgs::msg::Empty> &>("bind_method"),
    BindContext<MyTA, const std::shared_ptr<const test_msgs::msg::Empty> &,
    const rclcpp::MessageInfo &>(
      "bind_method_with_info")
  ),
  format_parameter_with_ta
);

//
// Versions of `std::shared_ptr<MessageT>`
//
void shared_ptr_free_func(std::shared_ptr<test_msgs::msg::Empty>) {}
void shared_ptr_w_info_free_func(
  std::shared_ptr<test_msgs::msg::Empty>, const rclcpp::MessageInfo &)
{}

INSTANTIATE_TEST_SUITE_P(
  SharedPtrCallbackTests,
  DispatchTests,
  ::testing::Values(
    // lambda
    InstanceContext{"lambda", rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        [](std::shared_ptr<test_msgs::msg::Empty>) {})},
    InstanceContext{"lambda_with_info",
      rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        [](std::shared_ptr<test_msgs::msg::Empty>, const rclcpp::MessageInfo &) {})},
    // free function
    InstanceContext{"free_function", rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        shared_ptr_free_func)},
    InstanceContext{"free_function_with_info",
      rclcpp::AnySubscriptionCallback<test_msgs::msg::Empty>().set(
        shared_ptr_w_info_free_func)},
    // bind function
    BindContext<test_msgs::msg::Empty, std::shared_ptr<test_msgs::msg::Empty>>("bind_method"),
    BindContext<test_msgs::msg::Empty, std::shared_ptr<test_msgs::msg::Empty>,
    const rclcpp::MessageInfo &>(
      "bind_method_with_info")
  ),
  format_parameter
);

void shared_ptr_ta_free_func(std::shared_ptr<MyEmpty>) {}
void shared_ptr_ta_w_info_free_func(
  std::shared_ptr<MyEmpty>, const rclcpp::MessageInfo &)
{}

INSTANTIATE_TEST_SUITE_P(
  SharedPtrCallbackTests,
  DispatchTestsWithTA,
  ::testing::Values(
    // lambda
    InstanceContext<MyTA>{"lambda_ta", rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](std::shared_ptr<MyEmpty>) {})},
    InstanceContext<MyTA>{"lambda_ta_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](std::shared_ptr<MyEmpty>, const rclcpp::MessageInfo &) {})},
    InstanceContext<MyTA>{"lambda", rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](std::shared_ptr<test_msgs::msg::Empty>) {})},
    InstanceContext<MyTA>{"lambda_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        [](std::shared_ptr<test_msgs::msg::Empty>, const rclcpp::MessageInfo &) {})},
    // free function
    InstanceContext<MyTA>{"free_function_ta", rclcpp::AnySubscriptionCallback<MyTA>().set(
        shared_ptr_ta_free_func)},
    InstanceContext<MyTA>{"free_function_ta_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        shared_ptr_ta_w_info_free_func)},
    InstanceContext<MyTA>{"free_function", rclcpp::AnySubscriptionCallback<MyTA>().set(
        shared_ptr_free_func)},
    InstanceContext<MyTA>{"free_function_with_info",
      rclcpp::AnySubscriptionCallback<MyTA>().set(
        shared_ptr_w_info_free_func)},
    // bind function
    BindContext<MyTA, std::shared_ptr<MyEmpty>>("bind_method_ta"),
    BindContext<MyTA, std::shared_ptr<MyEmpty>, const rclcpp::MessageInfo &>(
      "bind_method_ta_with_info"),
    BindContext<MyTA, std::shared_ptr<test_msgs::msg::Empty>>("bind_method"),
    BindContext<MyTA, std::shared_ptr<test_msgs::msg::Empty>, const rclcpp::MessageInfo &>(
      "bind_method_with_info")
  ),
  format_parameter_with_ta
);
