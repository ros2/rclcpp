// Copyright 2015 Open Source Robotics Foundation, Inc.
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

#include <algorithm>
#include <cassert>
#include <chrono>
#include <deque>
#include <iterator>
#include <list>
#include <memory>
#include <map>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "rcl/allocator.h"
#include "rcl/error_handling.h"
#include "rclcpp/executors/executor_notify_waitable.hpp"
#include "rclcpp/subscription_wait_set_mask.hpp"
#include "rcpputils/scope_exit.hpp"

#include "rclcpp/dynamic_typesupport/dynamic_message.hpp"
#include "rclcpp/exceptions.hpp"
#include "rclcpp/executor.hpp"
#include "rclcpp/guard_condition.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/utilities.hpp"

#include "rcutils/logging_macros.h"

#include "tracetools/tracetools.h"

using namespace std::chrono_literals;

using rclcpp::Executor;

/// Mask to indicate to the waitset to only add the subscription.
/// The events and intraprocess waitable are already added via the callback group.
static constexpr rclcpp::SubscriptionWaitSetMask kDefaultSubscriptionMask = {true, false, false};

class rclcpp::ExecutorImplementation
{
public:
  using BlockedEntity = std::variant<
    rclcpp::TimerBase::WeakPtr,
    rclcpp::SubscriptionBase::WeakPtr,
    rclcpp::ServiceBase::WeakPtr,
    rclcpp::ClientBase::WeakPtr,
    rclcpp::Waitable::WeakPtr>;

  struct BlockedGroup
  {
    rclcpp::CallbackGroup::WeakPtr callback_group;
    /// Never empty, oldest first.
    std::deque<BlockedEntity> entities;
  };

  /// Return true if the entity can be executed now, otherwise remember it as blocked.
  template<typename EntityT>
  bool
  take_or_block(
    const std::shared_ptr<EntityT> & entity,
    const rclcpp::CallbackGroup::SharedPtr & callback_group)
  {
    auto group = std::find_if(
      blocked_groups.begin(), blocked_groups.end(),
      [&callback_group](const BlockedGroup & blocked) {
        return same_owner(blocked.callback_group, callback_group);
      });
    if (group == blocked_groups.end()) {
      if (callback_group->can_be_taken_from()) {
        return true;
      }
      blocked_groups.push_back({callback_group, {std::weak_ptr<EntityT>(entity)}});
      return false;
    }
    auto is_entity = [&entity](const BlockedEntity & blocked) {
        auto weak = std::get_if<std::weak_ptr<EntityT>>(&blocked);
        // Different entities can have the same owner.
        return weak && same_owner(*weak, entity) && weak->lock() == entity;
      };
    auto & entities = group->entities;
    // An entity of the same group that was blocked earlier goes first.
    if (callback_group->can_be_taken_from() && is_entity(entities.front())) {
      entities.pop_front();
      if (entities.empty()) {
        blocked_groups.erase(group);
      }
      return true;
    }
    if (std::none_of(entities.begin(), entities.end(), is_entity)) {
      entities.push_back(std::weak_ptr<EntityT>(entity));
    }
    return false;
  }

  /// Get the oldest blocked entity of a callback group that can be taken from again.
  bool
  get_next_blocked(rclcpp::AnyExecutable & any_executable)
  {
    for (auto group = blocked_groups.begin(); group != blocked_groups.end(); ) {
      auto callback_group = group->callback_group.lock();
      if (!callback_group) {
        group = blocked_groups.erase(group);
        continue;
      }
      if (!callback_group->can_be_taken_from()) {
        ++group;
        continue;
      }
      bool found = false;
      while (!found && !group->entities.empty()) {
        found = std::visit(
          [&any_executable, &callback_group](const auto & weak) {
            return set_executable(any_executable, weak.lock(), *callback_group);
          }, group->entities.front());
        group->entities.pop_front();
      }
      if (group->entities.empty()) {
        group = blocked_groups.erase(group);
      }
      if (found) {
        any_executable.callback_group = callback_group;
        return true;
      }
    }
    return false;
  }

  /// Forget the blocked entities of callback groups that are not in the given groups.
  void
  keep_only(const std::vector<rclcpp::CallbackGroup::WeakPtr> & callback_groups)
  {
    blocked_groups.remove_if(
      [&callback_groups](const BlockedGroup & blocked) {
        return std::none_of(
          callback_groups.begin(), callback_groups.end(),
          [&blocked](const rclcpp::CallbackGroup::WeakPtr & callback_group) {
            return same_owner(blocked.callback_group, callback_group);
          });
      });
  }

private:
  template<typename T, typename U>
  static bool
  same_owner(const T & lhs, const U & rhs)
  {
    std::owner_less<> less;
    return !less(lhs, rhs) && !less(rhs, lhs);
  }

  static bool
  set_executable(
    rclcpp::AnyExecutable & any_executable, rclcpp::TimerBase::SharedPtr timer,
    const rclcpp::CallbackGroup &)
  {
    if (!timer || !timer->is_ready()) {
      return false;
    }
    any_executable.data = timer->call();
    if (!any_executable.data) {
      // The timer was canceled or reset in the meantime.
      return false;
    }
    any_executable.timer = std::move(timer);
    return true;
  }

  static bool
  set_executable(
    rclcpp::AnyExecutable & any_executable, rclcpp::SubscriptionBase::SharedPtr subscription,
    const rclcpp::CallbackGroup &)
  {
    any_executable.subscription = std::move(subscription);
    return any_executable.subscription != nullptr;
  }

  static bool
  set_executable(
    rclcpp::AnyExecutable & any_executable, rclcpp::ServiceBase::SharedPtr service,
    const rclcpp::CallbackGroup &)
  {
    any_executable.service = std::move(service);
    return any_executable.service != nullptr;
  }

  static bool
  set_executable(
    rclcpp::AnyExecutable & any_executable, rclcpp::ClientBase::SharedPtr client,
    const rclcpp::CallbackGroup &)
  {
    any_executable.client = std::move(client);
    return any_executable.client != nullptr;
  }

  static bool
  set_executable(
    rclcpp::AnyExecutable & any_executable, rclcpp::Waitable::SharedPtr waitable,
    const rclcpp::CallbackGroup & callback_group)
  {
    // A waitable can be removed from its callback group without being destroyed.
    auto is_waitable = [&waitable](const rclcpp::Waitable::SharedPtr & other) {
        return other == waitable;
      };
    if (!waitable || !callback_group.find_waitable_ptrs_if(is_waitable)) {
      return false;
    }
    any_executable.data = waitable->take_data();
    any_executable.waitable = std::move(waitable);
    return true;
  }

  /// Callback groups with ready entities that were skipped because the group was in use.
  std::list<BlockedGroup> blocked_groups;
};

Executor::Executor(const std::shared_ptr<rclcpp::Context> & context)
: spinning(false),
  cancel_requested_(false),
  context_(context),
  entities_need_rebuild_(true),
  collector_(nullptr),
  wait_set_({}, {}, {}, {}, {}, {}, context)
{
}

Executor::Executor(const rclcpp::ExecutorOptions & options)
: spinning(false),
  cancel_requested_(false),
  interrupt_guard_condition_(std::make_shared<rclcpp::GuardCondition>(options.context)),
  shutdown_guard_condition_(std::make_shared<rclcpp::GuardCondition>(options.context)),
  context_(options.context),
  notify_waitable_(std::make_shared<rclcpp::executors::ExecutorNotifyWaitable>(
      [this]() {
        this->entities_need_rebuild_.store(true);
      }, options.context)),
  entities_need_rebuild_(true),
  collector_(notify_waitable_),
  wait_set_({}, {}, {}, {}, {}, {}, options.context),
  current_notify_waitable_(notify_waitable_),
  impl_(std::make_unique<rclcpp::ExecutorImplementation>())
{
  shutdown_callback_handle_ = context_->add_on_shutdown_callback(
    [weak_gc = std::weak_ptr<rclcpp::GuardCondition>{shutdown_guard_condition_}]() {
      auto strong_gc = weak_gc.lock();
      if (strong_gc) {
        strong_gc->trigger();
      }
    });

  notify_waitable_->add_guard_condition(interrupt_guard_condition_);
  notify_waitable_->add_guard_condition(shutdown_guard_condition_);

  // we need to initially rebuild the collection,
  // so that the notify_waitable_ is added
  collect_entities();
}

Executor::~Executor()
{
  std::lock_guard<std::mutex> guard(mutex_);

  // notify_waitable_ is null when a derived executor used the constructor that
  // does not initialize the base functionality.
  if (notify_waitable_) {
    notify_waitable_->remove_guard_condition(interrupt_guard_condition_);
    notify_waitable_->remove_guard_condition(shutdown_guard_condition_);
  }
  current_collection_.timers.update(
    {}, {},
    [this](auto timer) {wait_set_.remove_timer(std::move(timer));});

  current_collection_.subscriptions.update(
    {}, {},
    [this](auto subscription) {
      wait_set_.remove_subscription(std::move(subscription), kDefaultSubscriptionMask);
    });

  current_collection_.clients.update(
    {}, {},
    [this](auto client) {wait_set_.remove_client(std::move(client));});

  current_collection_.services.update(
    {}, {},
    [this](auto service) {wait_set_.remove_service(std::move(service));});

  current_collection_.guard_conditions.update(
    {}, {},
    [this](auto guard_condition) {wait_set_.remove_guard_condition(std::move(guard_condition));});

  current_collection_.waitables.update(
    {}, {},
    [this](auto waitable) {wait_set_.remove_waitable(std::move(waitable));});

  // Remove shutdown callback handle registered to Context, if one was registered
  if (notify_waitable_ && !context_->remove_on_shutdown_callback(shutdown_callback_handle_)) {
    RCUTILS_LOG_ERROR_NAMED(
      "rclcpp",
      "failed to remove registered on_shutdown callback");
    rcl_reset_error();
  }
}

void
Executor::handle_updated_entities(bool notify)
{
  this->entities_need_rebuild_.store(true);

  if (!spinning.load() && entities_need_rebuild_.exchange(false)) {
    std::lock_guard<std::mutex> guard(mutex_);
    this->collect_entities();
  }

  if (notify) {
    interrupt_guard_condition_->trigger();
  }
}

std::vector<rclcpp::CallbackGroup::WeakPtr>
Executor::get_all_callback_groups()
{
  this->collector_.update_collections();
  return this->collector_.get_all_callback_groups();
}

std::vector<rclcpp::CallbackGroup::WeakPtr>
Executor::get_manually_added_callback_groups()
{
  this->collector_.update_collections();
  return this->collector_.get_manually_added_callback_groups();
}

std::vector<rclcpp::CallbackGroup::WeakPtr>
Executor::get_automatically_added_callback_groups_from_nodes()
{
  this->collector_.update_collections();
  return this->collector_.get_automatically_added_callback_groups();
}

void
Executor::add_callback_group(
  const rclcpp::CallbackGroup::SharedPtr & group_ptr,
  [[maybe_unused]] const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr,
  bool notify)
{
  this->collector_.add_callback_group(group_ptr);

  try {
    this->handle_updated_entities(notify);
  } catch (const rclcpp::exceptions::RCLError & ex) {
    throw std::runtime_error(
            std::string(
              "Failed to handle entities update on callback group add: ") + ex.what());
  }
}

void
Executor::add_node(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr,
  bool notify)
{
  if (node_ptr->get_context() != context_) {
    throw std::runtime_error(
      "add_node() called with a node with a different context from this executor");
  }

  this->collector_.add_node(node_ptr);

  try {
    this->handle_updated_entities(notify);
  } catch (const rclcpp::exceptions::RCLError & ex) {
    throw std::runtime_error(
            std::string(
              "Failed to handle entities update on node add: ") + ex.what());
  }
}

void
Executor::remove_callback_group(
  const rclcpp::CallbackGroup::SharedPtr & group_ptr,
  bool notify)
{
  this->collector_.remove_callback_group(group_ptr);

  try {
    this->handle_updated_entities(notify);
  } catch (const rclcpp::exceptions::RCLError & ex) {
    throw std::runtime_error(
            std::string(
              "Failed to handle entities update on callback group remove: ") + ex.what());
  }
}

void
Executor::add_node(const std::shared_ptr<rclcpp::Node> & node_ptr, bool notify)
{
  this->add_node(node_ptr->get_node_base_interface(), notify);
}

void
Executor::remove_node(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr,
  bool notify)
{
  this->collector_.remove_node(node_ptr);

  try {
    this->handle_updated_entities(notify);
  } catch (const rclcpp::exceptions::RCLError & ex) {
    throw std::runtime_error(
            std::string(
              "Failed to handle entities update on node remove: ") + ex.what());
  }
}

void
Executor::remove_node(const std::shared_ptr<rclcpp::Node> & node_ptr, bool notify)
{
  this->remove_node(node_ptr->get_node_base_interface(), notify);
}

void
Executor::spin_node_once_nanoseconds(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node,
  std::chrono::nanoseconds timeout)
{
  this->add_node(node, false);
  // non-blocking = true
  spin_once(timeout);
  this->remove_node(node, false);
}

rclcpp::FutureReturnCode
Executor::spin_until_future_complete_impl(
  std::chrono::nanoseconds timeout,
  const std::function<std::future_status(std::chrono::nanoseconds wait_time)> & wait_for_future)
{
  // TODO(wjwwood): does not work recursively; can't call spin_node_until_future_complete
  // inside a callback executed by an executor.

  // Check the future before entering the while loop.
  // If the future is already complete, don't try to spin.
  std::future_status status = wait_for_future(std::chrono::seconds(0));
  if (status == std::future_status::ready) {
    return FutureReturnCode::SUCCESS;
  }

  auto end_time = std::chrono::steady_clock::now();
  std::chrono::nanoseconds timeout_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    timeout);
  if (timeout_ns > std::chrono::nanoseconds::zero()) {
    end_time += timeout_ns;
  }
  std::chrono::nanoseconds timeout_left = timeout_ns;

  if (spinning.exchange(true)) {
    throw std::runtime_error("spin_until_future_complete() called while already spinning");
  }
  RCPPUTILS_SCOPE_EXIT(
    wait_result_.reset();
    this->spinning.store(false);
    this->cancel_requested_.store(false););
  if (cancel_requested_.load()) {
    return FutureReturnCode::INTERRUPTED;
  }
  while (rclcpp::ok(this->context_) && !cancel_requested_.load()) {
    // Do one item of work.
    spin_once_impl(timeout_left);

    // Check if the future is set, return SUCCESS if it is.
    status = wait_for_future(std::chrono::seconds(0));
    if (status == std::future_status::ready) {
      return FutureReturnCode::SUCCESS;
    }
    // If the original timeout is < 0, then this is blocking, never TIMEOUT.
    if (timeout_ns < std::chrono::nanoseconds::zero()) {
      continue;
    }
    // Otherwise check if we still have time to wait, return TIMEOUT if not.
    auto now = std::chrono::steady_clock::now();
    if (now >= end_time) {
      return FutureReturnCode::TIMEOUT;
    }
    // Subtract the elapsed time from the original timeout.
    timeout_left = std::chrono::duration_cast<std::chrono::nanoseconds>(end_time - now);
  }

  // The future did not complete before ok() returned false, return INTERRUPTED.
  return FutureReturnCode::INTERRUPTED;
}

void
Executor::spin_node_some(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node)
{
  this->add_node(node, false);
  spin_some();
  this->remove_node(node, false);
}

void
Executor::spin_node_some(const std::shared_ptr<rclcpp::Node> & node)
{
  this->spin_node_some(node->get_node_base_interface());
}

void Executor::spin_some(std::chrono::nanoseconds max_duration)
{
  return this->spin_some_impl(max_duration, false);
}

void
Executor::spin_node_all(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node,
  std::chrono::nanoseconds max_duration)
{
  this->add_node(node, false);
  spin_all(max_duration);
  this->remove_node(node, false);
}

void
Executor::spin_node_all(
  const std::shared_ptr<rclcpp::Node> & node,
  std::chrono::nanoseconds max_duration)
{
  this->spin_node_all(node->get_node_base_interface(), max_duration);
}

void Executor::spin_all(std::chrono::nanoseconds max_duration)
{
  if (max_duration < 0ns) {
    throw std::invalid_argument("max_duration must be greater than or equal to 0");
  }
  return this->spin_some_impl(max_duration, true);
}

void
Executor::spin_some_impl(std::chrono::nanoseconds max_duration, bool exhaustive)
{
  auto start = std::chrono::steady_clock::now();
  auto max_duration_not_elapsed = [max_duration, start]() {
      if (std::chrono::nanoseconds(0) == max_duration) {
        // told to spin forever if need be
        return true;
      } else if (std::chrono::steady_clock::now() - start < max_duration) {
        // told to spin only for some maximum amount of time
        return true;
      }
      // spun too long
      return false;
    };

  if (spinning.exchange(true)) {
    throw std::runtime_error("spin_some() called while already spinning");
  }
  RCPPUTILS_SCOPE_EXIT(
    wait_result_.reset();
    this->spinning.store(false);
    this->cancel_requested_.store(false););
  if (cancel_requested_.load()) {
    return;
  }

  // clear the wait result and wait for work without blocking to collect the work
  // for the first time
  // both spin_some and spin_all wait for work at the beginning
  wait_result_.reset();
  wait_for_work(std::chrono::milliseconds(0));
  bool entity_states_fully_polled = true;

  if (entities_need_rebuild_) {
    // if the last wait triggered a collection rebuild, we need to call
    // wait_for_work once more, in order to do a collection rebuild and collect
    // events from the just added entities
    entity_states_fully_polled = false;
  }

  // The logic of this while loop is as follows:
  //
  // - while not shutdown, and not canceled, and not max duration reached...
  // - try to get an executable item to execute, and execute it if available
  // - otherwise, reset the wait result, and ...
  // - if there was no work available just after waiting, break the loop unconditionally
  //   - this is appropriate for both spin_some and spin_all which use this function
  // - else if exhaustive = true, then wait for work again
  //   - this is only used for spin_all and not spin_some
  // - else break
  //   - this only occurs with spin_some
  //
  // The logic of this loop is subtle and should be carefully changed if at all.
  // See also:
  //   https://github.com/ros2/rclcpp/issues/2508
  //   https://github.com/ros2/rclcpp/pull/2517
  while (rclcpp::ok(context_) && !cancel_requested_.load() && max_duration_not_elapsed()) {
    AnyExecutable any_exec;
    if (get_next_ready_executable(any_exec)) {
      execute_any_executable(any_exec);
      // during the execution some entity might got ready therefore we need
      // to repoll the states of all entities
      entity_states_fully_polled = false;
    } else {
      // if nothing is ready, reset the result to clear it
      wait_result_.reset();

      if (entity_states_fully_polled) {
        // there was no work after just waiting, always exit in this case
        // before the exhaustive condition can be checked
        break;
      }

      if (exhaustive) {
        // if exhaustive, wait for work again
        // this only happens for spin_all; spin_some only waits at the start
        wait_for_work(std::chrono::milliseconds(0));
        entity_states_fully_polled = true;
        if (entities_need_rebuild_) {
          // if the last wait triggered a collection rebuild, we need to call
          // wait_for_work once more, in order to do a collection rebuild and
          // collect events from the just added entities
          entity_states_fully_polled = false;
        }
      } else {
        break;
      }
    }
  }
}

void
Executor::spin_once_impl(std::chrono::nanoseconds timeout)
{
  AnyExecutable any_exec;
  if (get_next_executable(any_exec, timeout)) {
    execute_any_executable(any_exec);
  }
}

void
Executor::spin_once(std::chrono::nanoseconds timeout)
{
  if (spinning.exchange(true)) {
    throw std::runtime_error("spin_once() called while already spinning");
  }
  RCPPUTILS_SCOPE_EXIT(
    wait_result_.reset();
    this->spinning.store(false);
    this->cancel_requested_.store(false););
  if (cancel_requested_.load()) {
    return;
  }
  spin_once_impl(timeout);
}

void
Executor::cancel()
{
  // Only request the cancellation; the spinning flag is owned by the spin
  // functions and is cleared when they actually return.  This keeps
  // is_spinning() true until the executor has really stopped, and a cancel
  // issued before a spin is "held" until the next spin consumes it.
  cancel_requested_.store(true);
  try {
    interrupt_guard_condition_->trigger();
  } catch (const rclcpp::exceptions::RCLError & ex) {
    throw std::runtime_error(
            std::string("Failed to trigger guard condition in cancel: ") + ex.what());
  }
}

void
Executor::execute_any_executable(AnyExecutable & any_exec)
{
  if (cancel_requested_.load()) {
    return;
  }

  assert(
    (void("cannot execute an AnyExecutable without a valid callback group"),
    any_exec.callback_group));

  if (any_exec.timer) {
    execute_timer(any_exec.timer, any_exec.data);
  }
  if (any_exec.subscription) {
    execute_subscription(any_exec.subscription);
  }
  if (any_exec.service) {
    execute_service(any_exec.service);
  }
  if (any_exec.client) {
    execute_client(any_exec.client);
  }
  if (any_exec.waitable) {
    const std::shared_ptr<void> & const_data = any_exec.data;
    any_exec.waitable->execute(const_data);
  }

  // Reset the callback_group, regardless of type
  any_exec.callback_group->can_be_taken_from().store(true);
}

template<typename Taker, typename Handler>
static
void
take_and_do_error_handling(
  const char * action_description,
  const char * topic_or_service_name,
  Taker take_action,
  Handler handle_action)
{
  bool taken = false;
  try {
    taken = take_action();
  } catch (const rclcpp::exceptions::RCLError & rcl_error) {
    RCLCPP_ERROR(
      rclcpp::get_logger("rclcpp"),
      "executor %s '%s' unexpectedly failed: %s",
      action_description,
      topic_or_service_name,
      rcl_error.what());
  }
  if (taken) {
    handle_action();
  } else {
    // Message or Service was not taken for some reason.
    // Note that this can be normal, if the underlying middleware needs to
    // interrupt wait spuriously it is allowed.
    // So in that case the executor cannot tell the difference in a
    // spurious wake up and an entity actually having data until trying
    // to take the data.
    RCLCPP_DEBUG(
      rclcpp::get_logger("rclcpp"),
      "executor %s '%s' failed to take anything",
      action_description,
      topic_or_service_name);
  }
}

void
Executor::execute_subscription(const rclcpp::SubscriptionBase::SharedPtr & subscription)
{
  TRACETOOLS_TRACEPOINT(
    rclcpp_executor_execute,
    static_cast<const void *>(subscription->get_subscription_handle().get()));

  using rclcpp::dynamic_typesupport::DynamicMessage;

  rclcpp::MessageInfo message_info;
  message_info.get_rmw_message_info().from_intra_process = false;

  switch (subscription->get_delivered_message_kind()) {
    // Deliver ROS message
    case rclcpp::DeliveredMessageKind::ROS_MESSAGE:
      {
        if (subscription->can_loan_messages()) {
          // This is the case where a loaned message is taken from the middleware via
          // inter-process communication, given to the user for their callback,
          // and then returned.
          void * loaned_msg = nullptr;
          // TODO(wjwwood): refactor this into methods on subscription when LoanedMessage
          //   is extened to support subscriptions as well.
          take_and_do_error_handling(
            "taking a loaned message from topic",
            subscription->get_topic_name(),
            [&]()
            {
              rcl_ret_t ret = rcl_take_loaned_message(
                subscription->get_subscription_handle().get(),
                &loaned_msg,
                &message_info.get_rmw_message_info(),
                nullptr);
              TRACETOOLS_TRACEPOINT(rclcpp_take, static_cast<const void *>(loaned_msg));
              if (RCL_RET_SUBSCRIPTION_TAKE_FAILED == ret) {
                return false;
              } else if (RCL_RET_OK != ret) {
                rclcpp::exceptions::throw_from_rcl_error(ret);
              }
              return true;
            },
            [&]() {subscription->handle_loaned_message(loaned_msg, message_info);});
        } else {
          // This case is taking a copy of the message data from the middleware via
          // inter-process communication.
          std::shared_ptr<void> message = subscription->create_message();
          take_and_do_error_handling(
            "taking a message from topic",
            subscription->get_topic_name(),
            [&]() {return subscription->take_type_erased(message.get(), message_info);},
            [&]() {subscription->handle_message(message, message_info);});
          subscription->return_message(message);
        }
        break;
      }

    // Deliver serialized message
    case rclcpp::DeliveredMessageKind::SERIALIZED_MESSAGE:
      {
        // This is the case where a copy of the serialized message is taken from
        // the middleware via inter-process communication.
        std::shared_ptr<SerializedMessage> serialized_msg =
          subscription->create_serialized_message();
        take_and_do_error_handling(
          "taking a serialized message from topic",
          subscription->get_topic_name(),
          [&]() {return subscription->take_serialized(*serialized_msg.get(), message_info);},
          [&]()
          {
            subscription->handle_serialized_message(serialized_msg, message_info);
          });
        subscription->return_serialized_message(serialized_msg);
        break;
      }

    // DYNAMIC SUBSCRIPTION ========================================================================
    // If a subscription is dynamic, then it will use its serialization-specific dynamic data.
    //
    // Two cases:
    // - Dynamic type subscription using dynamic type stored in its own internal type support struct
    // - Non-dynamic type subscription with no stored dynamic type
    //   - Subscriptions of this type must be able to lookup the local message description to
    //     generate a dynamic type at runtime!
    //   - TODO(methylDragon): I won't be handling this case yet
    case rclcpp::DeliveredMessageKind::DYNAMIC_MESSAGE:
      {
        DynamicMessage::SharedPtr dynamic_message = subscription->create_dynamic_message();
        take_and_do_error_handling(
          "taking a dynamic message from topic",
          subscription->get_topic_name(),
          // This modifies the stored dynamic data in the DynamicMessage in-place
          [&]() {return subscription->take_dynamic_message(*dynamic_message, message_info);},
          [&]() {subscription->handle_dynamic_message(dynamic_message, message_info);});
        subscription->return_dynamic_message(dynamic_message);
        break;
      }

    case rclcpp::DeliveredMessageKind::INVALID:
      {
        throw std::runtime_error("Delivered message kind is not supported");
      }
  }
}

void
Executor::execute_timer(
  const rclcpp::TimerBase::SharedPtr & timer,
  const std::shared_ptr<void> & data_ptr)
{
  TRACETOOLS_TRACEPOINT(
    rclcpp_executor_execute,
    static_cast<const void *>(timer->get_timer_handle().get()));
  timer->execute_callback(data_ptr);
}

void
Executor::execute_service(const rclcpp::ServiceBase::SharedPtr & service)
{
  auto request_header = service->create_request_header();
  std::shared_ptr<void> request = service->create_request();
  take_and_do_error_handling(
    "taking a service server request from service",
    service->get_service_name(),
    [&]() {return service->take_type_erased_request(request.get(), *request_header);},
    [&]() {service->handle_request(request_header, request);});
}

void
Executor::execute_client(const rclcpp::ClientBase::SharedPtr & client)
{
  auto request_header = client->create_request_header();
  std::shared_ptr<void> response = client->create_response();
  take_and_do_error_handling(
    "taking a service client response from service",
    client->get_service_name(),
    [&]() {return client->take_type_erased_response(response.get(), *request_header);},
    [&]() {client->handle_response(request_header, response);});
}

void
Executor::collect_entities()
{
  // Updating the entity collection and waitset expires any active result
  this->wait_result_.reset();

  // Get the current list of available waitables from the collector.
  rclcpp::executors::ExecutorEntitiesCollection collection;
  this->collector_.update_collections();
  auto callback_groups = this->collector_.get_all_callback_groups();
  rclcpp::executors::build_entities_collection(callback_groups, collection);
  // Blocked entities of a callback group that was removed are not executed any more.
  impl_->keep_only(callback_groups);

  // Make a copy of notify waitable so we can continue to mutate the original
  // one outside of the execute loop.
  // This prevents the collection of guard conditions in the waitable from changing
  // while we are waiting on it.
  if (notify_waitable_) {
    current_notify_waitable_ = std::make_shared<rclcpp::executors::ExecutorNotifyWaitable>(
      *notify_waitable_);
    auto notify_waitable = std::static_pointer_cast<rclcpp::Waitable>(current_notify_waitable_);
    collection.waitables.insert({notify_waitable.get(), {notify_waitable, {}}});
  }

  // We must remove expired entities here, so that we don't continue to use older entities.
  // See https://github.com/ros2/rclcpp/issues/2180 for more information.
  current_collection_.remove_expired_entities();

  // Update each of the groups of entities in the current collection, adding or removing
  // from the wait set as necessary.
  current_collection_.timers.update(
    collection.timers,
    [this](auto timer) {wait_set_.add_timer(std::move(timer));},
    [this](auto timer) {wait_set_.remove_timer(std::move(timer));});

  current_collection_.subscriptions.update(
    collection.subscriptions,
    [this](auto subscription) {
      wait_set_.add_subscription(std::move(subscription), kDefaultSubscriptionMask);
    },
    [this](auto subscription) {
      wait_set_.remove_subscription(std::move(subscription), kDefaultSubscriptionMask);
    });

  current_collection_.clients.update(
    collection.clients,
    [this](auto client) {wait_set_.add_client(std::move(client));},
    [this](auto client) {wait_set_.remove_client(std::move(client));});

  current_collection_.services.update(
    collection.services,
    [this](auto service) {wait_set_.add_service(std::move(service));},
    [this](auto service) {wait_set_.remove_service(std::move(service));});

  current_collection_.guard_conditions.update(
    collection.guard_conditions,
    [this](auto guard_condition) {wait_set_.add_guard_condition(std::move(guard_condition));},
    [this](auto guard_condition) {wait_set_.remove_guard_condition(std::move(guard_condition));});

  current_collection_.waitables.update(
    collection.waitables,
    [this](auto waitable) {wait_set_.add_waitable(std::move(waitable));},
    [this](auto waitable) {wait_set_.remove_waitable(std::move(waitable));});

  // In the case that an entity already has an expired weak pointer
  // before being removed from the waitset, additionally prune the waitset.
  this->wait_set_.prune_deleted_entities();
}

void
Executor::wait_for_work(std::chrono::nanoseconds timeout)
{
  TRACETOOLS_TRACEPOINT(rclcpp_executor_wait_for_work, timeout.count());

  // Clear any previous wait result
  this->wait_result_.reset();

  {
    std::lock_guard<std::mutex> guard(mutex_);

    if (this->entities_need_rebuild_.exchange(false) || current_collection_.empty()) {
      this->collect_entities();
    }
  }

  this->wait_result_.emplace(wait_set_.wait(timeout));

  if (!this->wait_result_ || this->wait_result_->kind() == WaitResultKind::Empty) {
    RCUTILS_LOG_WARN_NAMED(
      "rclcpp",
      "empty wait set received in wait(). This should never happen.");
  } else {
    if (this->wait_result_->kind() == WaitResultKind::Ready && current_notify_waitable_) {
      auto & rcl_wait_set = this->wait_result_->get_wait_set().get_rcl_wait_set();
      if (current_notify_waitable_->is_ready(rcl_wait_set)) {
        current_notify_waitable_->execute(current_notify_waitable_->take_data());
      }
    }
  }
}

bool
Executor::get_next_ready_executable(AnyExecutable & any_executable)
{
  TRACETOOLS_TRACEPOINT(rclcpp_executor_get_next_ready);

  bool valid_executable = false;

  if (!wait_result_.has_value() || wait_result_->kind() != rclcpp::WaitResultKind::Ready) {
    return false;
  }

  // If an entity is ready but its callback group cannot be taken from (e.g. it
  // is a mutually exclusive group currently executing in another thread), the
  // entities collection must be rebuilt so the group is excluded from the next
  // wait. Otherwise a level-triggered entity wakes the wait set immediately and
  // the calling thread busy waits until the callback group is released.
  auto can_be_taken_from = [this](
    const auto & entity,
    const rclcpp::CallbackGroup::SharedPtr & callback_group) {
      if (!callback_group || !callback_group->can_be_taken_from()) {
        entities_need_rebuild_.store(true);
      }
      return callback_group && impl_->take_or_block(entity, callback_group);
    };

  if (!valid_executable) {
    size_t current_timer_index = 0;
    while (true) {
      auto [timer, timer_index] = wait_result_->peek_next_ready_timer(current_timer_index);
      if (nullptr == timer) {
        break;
      }
      current_timer_index = timer_index;
      auto entity_iter = current_collection_.timers.find(timer->get_timer_handle().get());
      if (entity_iter != current_collection_.timers.end()) {
        auto callback_group = entity_iter->second.callback_group.lock();
        if (!can_be_taken_from(timer, callback_group)) {
          // A blocked timer is executed from the blocked entities, not from this wait result.
          wait_result_->clear_timer_with_index(current_timer_index);
          current_timer_index++;
          continue;
        }
        // At this point the timer is either ready for execution or was perhaps
        // it was canceled, based on the result of call(), but either way it
        // should not be checked again from peek_next_ready_timer(), so clear
        // it from the wait result.
        wait_result_->clear_timer_with_index(current_timer_index);
        // Check that the timer should be called still, i.e. it wasn't canceled.
        any_executable.data = timer->call();
        if (!any_executable.data) {
          current_timer_index++;
          continue;
        }
        any_executable.timer = timer;
        any_executable.callback_group = callback_group;
        valid_executable = true;
        break;
      }
      current_timer_index++;
    }
  }

  if (!valid_executable) {
    while (auto subscription = wait_result_->next_ready_subscription()) {
      auto entity_iter = current_collection_.subscriptions.find(
        subscription->get_subscription_handle().get());
      if (entity_iter != current_collection_.subscriptions.end()) {
        auto callback_group = entity_iter->second.callback_group.lock();
        if (!can_be_taken_from(subscription, callback_group)) {
          continue;
        }
        any_executable.subscription = subscription;
        any_executable.callback_group = callback_group;
        valid_executable = true;
        break;
      }
    }
  }

  if (!valid_executable) {
    while (auto service = wait_result_->next_ready_service()) {
      auto entity_iter = current_collection_.services.find(service->get_service_handle().get());
      if (entity_iter != current_collection_.services.end()) {
        auto callback_group = entity_iter->second.callback_group.lock();
        if (!can_be_taken_from(service, callback_group)) {
          continue;
        }
        any_executable.service = service;
        any_executable.callback_group = callback_group;
        valid_executable = true;
        break;
      }
    }
  }

  if (!valid_executable) {
    while (auto client = wait_result_->next_ready_client()) {
      auto entity_iter = current_collection_.clients.find(client->get_client_handle().get());
      if (entity_iter != current_collection_.clients.end()) {
        auto callback_group = entity_iter->second.callback_group.lock();
        if (!can_be_taken_from(client, callback_group)) {
          continue;
        }
        any_executable.client = client;
        any_executable.callback_group = callback_group;
        valid_executable = true;
        break;
      }
    }
  }

  if (!valid_executable) {
    while (auto waitable = wait_result_->next_ready_waitable()) {
      auto entity_iter = current_collection_.waitables.find(waitable.get());
      if (entity_iter != current_collection_.waitables.end()) {
        auto callback_group = entity_iter->second.callback_group.lock();
        if (!can_be_taken_from(waitable, callback_group)) {
          continue;
        }
        any_executable.waitable = waitable;
        any_executable.callback_group = callback_group;
        any_executable.data = waitable->take_data();
        valid_executable = true;
        break;
      }
    }
  }

  if (!valid_executable) {
    valid_executable = impl_->get_next_blocked(any_executable);
  }

  if (any_executable.callback_group) {
    if (any_executable.callback_group->type() == CallbackGroupType::MutuallyExclusive) {
      assert(any_executable.callback_group->can_be_taken_from().load());
      any_executable.callback_group->can_be_taken_from().store(false);
    }
  }


  return valid_executable;
}

bool
Executor::get_next_executable(AnyExecutable & any_executable, std::chrono::nanoseconds timeout)
{
  bool success = false;
  // Check to see if there are any subscriptions or timers needing service
  // TODO(wjwwood): improve run to run efficiency of this function
  success = get_next_ready_executable(any_executable);
  // If there are none
  if (!success) {
    // Wait for subscriptions or timers to work on
    wait_for_work(timeout);
    if (cancel_requested_.load()) {
      return false;
    }
    // Try again
    success = get_next_ready_executable(any_executable);
  }
  return success;
}

bool
Executor::is_spinning()
{
  return spinning;
}
