// Copyright 2020, Apex.AI Inc.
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

#ifndef RCLCPP__CREATE_GENERIC_SUBSCRIPTION_HPP_
#define RCLCPP__CREATE_GENERIC_SUBSCRIPTION_HPP_

#include <functional>
#include <memory>
#include <string>
#include <utility>

#include "rcl/subscription.h"
#include "rclcpp/any_subscription_callback.hpp"
#include "rclcpp/detail/adopt_in_library.hpp"
#include "rclcpp/detail/subscription_callback_type_helper.hpp"
#include "rclcpp/generic_subscription.hpp"
#include "rclcpp/node_interfaces/node_topics_interface.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rclcpp/subscription_options.hpp"
#include "rclcpp/typesupport_helpers.hpp"

namespace rclcpp
{

namespace detail
{
template<
  typename CallbackT,
  typename AllocatorT>
std::shared_ptr<GenericSubscription> create_generic_subscription(
  const rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr & topics_interface,
  const std::string & topic_name,
  const std::string & topic_type,
  const rclcpp::QoS & qos,
  CallbackT && callback,
  const rclcpp::SubscriptionOptionsWithAllocator<AllocatorT> & options)
{
  auto ts_lib = rclcpp::get_typesupport_library(
    topic_type, "rosidl_typesupport_cpp");

  auto allocator = options.get_allocator();

  using rclcpp::AnySubscriptionCallback;
  AnySubscriptionCallback<rclcpp::SerializedMessage, AllocatorT>
  any_subscription_callback(*allocator);
  any_subscription_callback.set(std::forward<CallbackT>(callback));

  auto subscription = std::static_pointer_cast<GenericSubscription>(
    rclcpp::detail::adopt_in_library(
      std::unique_ptr<rclcpp::SubscriptionBase>(
        new GenericSubscription(
          topics_interface->get_node_base_interface(),
          std::move(ts_lib),
          topic_name,
          topic_type,
          qos,
          any_subscription_callback,
          options))));

  topics_interface->add_subscription(subscription, options.callback_group);

  return subscription;
}
}  // namespace detail

/// Create and return a GenericSubscription.
/**
 * The returned pointer will never be empty, but this function can throw various exceptions, for
 * instance when the message's package can not be found on the AMENT_PREFIX_PATH.
 *
 * \param topics_interface NodeTopicsInterface pointer used in parts of the setup.
 * \param topic_name Topic name
 * \param topic_type Topic type
 * \param qos %QoS settings
 * \param callback Callback for new messages of serialized form
 * \param options %Subscription options.
 * Not all subscription options are currently respected, the only relevant options for this
 * subscription are `event_callbacks`, `use_default_callbacks`, `ignore_local_publications`,
 * `use_intra_process_comm`, `intra_process_buffer_type` and `%callback_group`.
 */
template<
  typename CallbackT,
  typename AllocatorT = std::allocator<void>>
std::shared_ptr<GenericSubscription> create_generic_subscription(
  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics_interface,
  const std::string & topic_name,
  const std::string & topic_type,
  const rclcpp::QoS & qos,
  CallbackT && callback,
  const rclcpp::SubscriptionOptionsWithAllocator<AllocatorT> & options = (
    rclcpp::SubscriptionOptionsWithAllocator<AllocatorT>()
  )
)
{
  return rclcpp::detail::create_generic_subscription(
    topics_interface, topic_name, topic_type, qos, std::forward<CallbackT>(callback), options);
}

// TODO(christophebedard): remove after Makoa
/// Create and return a GenericSubscription.
/**
 * \deprecated Subscription callbacks taking a std::shared_ptr to a non-const
 *   rclcpp::SerializedMessage are deprecated, use
 *   std::shared_ptr<const rclcpp::SerializedMessage> instead.
 */
template<
  typename CallbackT,
  typename AllocatorT = std::allocator<void>>
requires rclcpp::detail::deprecated_subscription_callback<CallbackT, rclcpp::SerializedMessage>
[[deprecated(
  "subscription callbacks taking a std::shared_ptr to a non-const message are deprecated, "
  "use std::shared_ptr<const MessageT> instead")]]
std::shared_ptr<GenericSubscription> create_generic_subscription(
  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics_interface,
  const std::string & topic_name,
  const std::string & topic_type,
  const rclcpp::QoS & qos,
  CallbackT && callback,
  const rclcpp::SubscriptionOptionsWithAllocator<AllocatorT> & options = (
    rclcpp::SubscriptionOptionsWithAllocator<AllocatorT>()
  )
)
{
  return rclcpp::detail::create_generic_subscription(
    topics_interface, topic_name, topic_type, qos, std::forward<CallbackT>(callback), options);
}

}  // namespace rclcpp

#endif  // RCLCPP__CREATE_GENERIC_SUBSCRIPTION_HPP_
