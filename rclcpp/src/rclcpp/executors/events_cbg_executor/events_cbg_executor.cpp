// Copyright 2024 Cellumation GmbH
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
#include <chrono>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "rcpputils/scope_exit.hpp"
#include "rclcpp/detail/weak_ptr_refers_to.hpp"
#include "rclcpp/exceptions/exceptions.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/node.hpp"

#include "first_in_first_out_scheduler.hpp"
#include "timer_manager.hpp"
#include "registered_entity_cache.hpp"
#include "rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp"


namespace rclcpp::executors
{
namespace cbg_executor
{
struct GlobalWeakExecutableCache
{
  std::vector<cbg_executor::GuardConditionWithFunction> guard_conditions;

  GlobalWeakExecutableCache() = default;
  GlobalWeakExecutableCache(const GlobalWeakExecutableCache &) = default;
  GlobalWeakExecutableCache(GlobalWeakExecutableCache &&) = default;
  ~GlobalWeakExecutableCache()
  {
    for (const auto & gc_ref : guard_conditions) {
      gc_ref.guard_condition->set_on_trigger_callback(nullptr);
    }
  }

  GlobalWeakExecutableCache & operator=(const GlobalWeakExecutableCache &) = default;
  GlobalWeakExecutableCache & operator=(GlobalWeakExecutableCache &&) = default;

  void add_guard_condition_event(
    const rclcpp::GuardCondition::SharedPtr & ptr,
    std::function<void(void)> fun)
  {
    guard_conditions.emplace_back(ptr, fun);

    // The callback must not reference the entry, as it
    // is moved if the guard_conditions vector changes
    ptr->set_on_trigger_callback(
      [fun = std::move(fun)](size_t nr_events) {
        for (size_t i = 0; i < nr_events; i++) {
          if (fun) {
            fun();
          }
        }
      });
  }
};
}  // namespace cbg_executor

EventsCBGExecutor::EventsCBGExecutor(
  const rclcpp::ExecutorOptions & options,
  size_t number_of_threads,
  std::chrono::nanoseconds next_exec_timeout)
: scheduler(std::make_unique<cbg_executor::FirstInFirstOutScheduler>()),
  next_exec_timeout_(next_exec_timeout),
  spinning(false),
  interrupt_guard_condition_(std::make_shared<rclcpp::GuardCondition>(options.context) ),
  shutdown_guard_condition_(std::make_shared<rclcpp::GuardCondition>(options.context) ),
  context_(options.context),
  timer_manager(std::make_unique<cbg_executor::TimerManager>(context_)),
  global_executable_cache(std::make_unique<cbg_executor::GlobalWeakExecutableCache>() )
{
  global_executable_cache->add_guard_condition_event (
        interrupt_guard_condition_,
        std::function<void(void)>() );

  global_executable_cache->add_guard_condition_event(
    shutdown_guard_condition_, [this]() {
      shutdown();
    });

  number_of_threads_ = number_of_threads > 0 ?
    number_of_threads :
    std::max(std::thread::hardware_concurrency(), 2U);

  scheduler->create_workers(number_of_threads_);

  shutdown_callback_handle_ = context_->add_on_shutdown_callback(
    [weak_gc = std::weak_ptr<rclcpp::GuardCondition> {shutdown_guard_condition_}]() {
      auto strong_gc = weak_gc.lock();
      if (strong_gc) {
        strong_gc->trigger();
      }
    });
}

EventsCBGExecutor::~EventsCBGExecutor()
{
  shutdown();

  // released only here, as callbacks still executing during shutdown()
  // re-arm their timers through the timer_manager after they return
  timer_manager.reset();
}

void EventsCBGExecutor::shutdown()
{
  if(in_shutdown) {
    // already shut down
    return;
  }

  // we need to shut down the timer manager first, as it might access the Schedulers
  timer_manager->stop();

  in_shutdown = true;
  bool was_spinning = spinning;

  // signal all processing threads to shut down
  cancel_requested_ = true;

  if(was_spinning) {
    scheduler->release_all_worker_threads();
  }

  // remove_all_nodes_and_callback_groups() does not throw, so the teardown below always runs.
  // The member destructors depend on that: each callback_groups entry references
  // *timer_manager, so the entries must be cleared before timer_manager is reset.
  remove_all_nodes_and_callback_groups();

  {
    std::scoped_lock l(callback_groups_mutex);
    callback_groups.clear();
  }

  // Remove shutdown callback handle registered to Context
  if (!context_->remove_on_shutdown_callback(shutdown_callback_handle_) ) {
    RCUTILS_LOG_ERROR_NAMED(
      "rclcpp",
      "failed to remove registered on_shutdown callback");
    rcl_reset_error();
  }
}

void EventsCBGExecutor::remove_all_nodes_and_callback_groups()
{
  // The workers may not execute management events any more, therefore everything is released
  // directly. This runs on shutdown, where an error can only be reported, and one entity must
  // not keep the others associated with an executor that is going away.
  const auto attempt = [](auto && remove) {
      try {
        remove();
      } catch (const std::exception & exc) {
        RCLCPP_ERROR(
          rclcpp::get_logger("rclcpp"), "failed to remove entity on shutdown: %s", exc.what());
      } catch (...) {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "failed to remove entity on shutdown");
      }
    };

  // Pending add and remove requests will find nothing to do
  std::vector<NodeData> nodes;
  {
    std::lock_guard lock{added_nodes_mutex_};
    nodes.swap(added_nodes);
  }

  for (const NodeData & added : nodes) {
    added.notify_guard_condition->set_on_trigger_callback(nullptr);

    const auto node_ptr = added.node.lock();
    if (!node_ptr) {
      continue;
    }

    attempt([this, &node_ptr]() {
        node_ptr->for_each_callback_group(
          [this](const rclcpp::CallbackGroup::SharedPtr & cbg) {
            unregister_event_callbacks(cbg);
          });
      });

    // must be last, as the node may be added to another executor from here on
    node_ptr->get_associated_with_executor_atomic().store(false);
  }

  std::vector<AddedCallbackGroup> groups;
  {
    std::lock_guard lock{added_callback_groups_mutex_};
    groups.swap(added_callback_groups);
  }

  for (const AddedCallbackGroup & added : groups) {
    const auto group_ptr = added.callback_group.lock();
    if (!group_ptr) {
      continue;
    }

    attempt([this, &group_ptr]() {unregister_event_callbacks(group_ptr);});

    group_ptr->get_associated_with_executor_atomic().store(false);
  }
}

bool EventsCBGExecutor::execute_previous_ready_executables_until(
  const std::chrono::time_point<std::chrono::steady_clock> & stop_time,
  bool & management_events_executed)
{
  bool found_work = false;
  management_events_executed = false;

  const uint64_t last_ready_id = cbg_executor::GlobalEventIdProvider::get_last_id();

  while(true) {
    auto ready_entity = scheduler->get_next_ready_entity(last_ready_id);
    if(ready_entity.management_event_pending) {
      execute_management_events();
      management_events_executed = true;
    } else if(ready_entity.entity) {
      found_work = true;

      ready_entity.entity->execute_function();

      // Release the entity first. It must not be kept alive by us,
      // after somebody was informed that its callback group was removed.
      ready_entity.entity->execute_function = nullptr;
      scheduler->mark_entity_as_executed(*ready_entity.entity, false);
    } else {
      break;
    }

    if(std::chrono::steady_clock::now() >= stop_time) {
      break;
    }
  }

  return found_work;
}


size_t
EventsCBGExecutor::get_number_of_threads() const
{
  return number_of_threads_;
}

template<typename CallbackGroupHandleT>
bool EventsCBGExecutor::handle_synchronize_group_event(CallbackGroupHandleT & handle)
{
  std::scoped_lock l(callback_groups_mutex);

  for (const CallbackGroupData & d : callback_groups) {
    if (&d.registered_entities->scheduler_cbg_handle == &handle) {
      if (d.registered_entities->regenerate_events()) {
        return false;
      }
      break;
    }
  }

  // The callback group was destroyed without removing it from the executor

  if (scheduler->is_delete_pending(&handle)) {
    // The node of the callback group is being removed,
    // and somebody may wait for the delete event.
    return false;
  }

  delete_callback_group_data(handle);

  {
    std::lock_guard lock{added_callback_groups_mutex_};
    added_callback_groups.erase(
      std::remove_if(
        added_callback_groups.begin(), added_callback_groups.end(),
        [](const AddedCallbackGroup & added) {return added.callback_group.expired();}),
      added_callback_groups.end());
  }

  // Every node has a default callback group, therefore
  // we also end up here if a node was destroyed.
  remove_destroyed_nodes();

  return true;
}

void EventsCBGExecutor::remove_destroyed_nodes()
{
  {
    std::lock_guard lock{added_nodes_mutex_};
    for (auto it = added_nodes.begin(); it != added_nodes.end(); ) {
      if (it->node.expired()) {
        it->notify_guard_condition->set_on_trigger_callback(nullptr);
        it = added_nodes.erase(it);
      } else {
        ++it;
      }
    }
  }

  // The callback groups may outlive their node
  for (CallbackGroupData & d : callback_groups) {
    if (d.origin != CallbackGroupData::Origin::Node || !d.node.expired()) {
      continue;
    }

    if (is_manually_added(d.callback_group)) {
      d.origin = CallbackGroupData::Origin::ManualAdded;
      continue;
    }

    cbg_executor::DeleteCallbackGroupEvent delete_event;
    delete_event.callback_group = d.callback_group.lock();
    scheduler->add_management_event(
      &d.registered_entities->scheduler_cbg_handle, std::move(delete_event));
  }
}

template<typename CallbackGroupHandleT>
void EventsCBGExecutor::handle_delete_callback_group_event(
  CallbackGroupHandleT & handle, const rclcpp::CallbackGroup::SharedPtr & callback_group)
{
  std::scoped_lock l(callback_groups_mutex);

  delete_callback_group_data(handle);

  // must be last, as the callback group may be added again from here on
  if (callback_group) {
    release_added_callback_group(callback_group);
  }
}

template<typename CallbackGroupHandleT>
void EventsCBGExecutor::delete_callback_group_data(CallbackGroupHandleT & handle)
{
  // Search by handle, as the callback group itself may not exist any more
  auto it = std::find_if(
    callback_groups.begin(), callback_groups.end(),
    [&handle](const CallbackGroupData & d) {
      return &d.registered_entities->scheduler_cbg_handle == &handle;
    });

  // May already be removed, e.g. by a shutdown
  if (it != callback_groups.end()) {
    // This unregisters the callbacks of all entities. Must be done under the lock, as it would
    // also unregister the callbacks of a new entry, if the callback group is added again.
    callback_groups.erase(it);
  }

  // The timer threads may still be about to call a ready callback that references the handle.
  // The timers are unregistered by now, therefore no new calls can show up after this.
  timer_manager->wait_for_pending_callbacks();

  // must be after the erase, as the entry references the handle
  scheduler->remove_callback_group(&handle);
}

void EventsCBGExecutor::release_added_callback_group(
  const rclcpp::CallbackGroup::SharedPtr & callback_group)
{
  std::lock_guard lock{added_callback_groups_mutex_};

  auto it = std::find_if(
    added_callback_groups.begin(), added_callback_groups.end(),
    [&callback_group](const AddedCallbackGroup & added) {
      return rclcpp::detail::weak_ptr_refers_to(added.callback_group, callback_group);
    });

  // Not in the list, if it was added by a node
  if (it != added_callback_groups.end()) {
    added_callback_groups.erase(it);
    callback_group->get_associated_with_executor_atomic().store(false);
  }
}

void EventsCBGExecutor::release_added_node(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node)
{
  std::lock_guard lock{added_nodes_mutex_};

  auto it = std::find_if(
    added_nodes.begin(), added_nodes.end(),
    [&node](const NodeData & added) {
      return rclcpp::detail::weak_ptr_refers_to(added.node, node);
    });

  // May already be released by a shutdown
  if (it != added_nodes.end()) {
    added_nodes.erase(it);
    node->get_associated_with_executor_atomic().store(false);
  }
}

void EventsCBGExecutor::execute_management_events()
{
  while (auto next = scheduler->get_next_management_event()) {
    std::visit([this, &next](auto & event) {
        using T = std::decay_t<decltype(event)>;
        if constexpr (std::is_same_v<T, cbg_executor::AddCallbackGroupEvent>) {
          if (handle_add_callback_group_event(event.callback_group)) {
            event.added.set_value();
          }
        } else if constexpr (std::is_same_v<T, cbg_executor::AddNodeEvent>) {
          if (handle_add_node_event(event.node)) {
            event.added.set_value();
          }
        } else if constexpr (std::is_same_v<T, cbg_executor::FinalizeCallbackGroupEvent>) {
          handle_finalize_callback_group_event(std::move(event));
        } else if constexpr (std::is_same_v<T, cbg_executor::FinalizeNodeEvent>) {
          handle_finalize_node_event(std::move(event));
        } else if constexpr (std::is_same_v<T, cbg_executor::DeleteCallbackGroupEvent>) {
          handle_delete_callback_group_event(*next->callback_handle, event.callback_group);
          // the handle does not exist any more
          next->callback_handle = nullptr;
          // Drop our reference first, so that the callback group is not
          // kept alive by us, after the waiting thread was informed.
          event.callback_group.reset();
          event.deleted.set_value();
          if (event.node_removal && --event.node_removal->pending_groups == 0) {
            finish_node_removal(*event.node_removal);
          }
        } else if constexpr (std::is_same_v<T, cbg_executor::SynchronizeNodeEvent>) {
          handle_synchronize_node_event(event);
        } else if constexpr (std::is_same_v<T, cbg_executor::SynchronizeGroupEvent>) {
          if (handle_synchronize_group_event(*next->callback_handle)) {
            // the handle does not exist any more
            next->callback_handle = nullptr;
          }
        } else {
          static_assert(!sizeof(T), "unhandled management event");
        }
      }, next->event);

    if (next->callback_handle) {
      scheduler->mark_management_event_as_executed(next->callback_handle);
    }
  }
}

void EventsCBGExecutor::execute_management_events_if_not_spinning()
{
  if (!spinning) {
    execute_management_events();
  }
}

void EventsCBGExecutor::stop_spinning()
{
  spinning.store(false);
  cancel_requested_.store(false);

  // Events may have been queued after the last worker checked for them, e.g. the deletion of a
  // callback group by its last callback. This must happen after spinning was cleared. Otherwise
  // an event could be missed, that was queued by a thread that still saw us spinning.
  try {
    execute_management_events();
  } catch (const std::exception & e) {
    // we are called by a scope exit, and must not throw
    RCLCPP_ERROR(
      rclcpp::get_logger("rclcpp"), "failed to execute management events: %s", e.what());
  } catch (...) {
    RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "failed to execute management events");
  }
}

std::shared_future<void> EventsCBGExecutor::queue_add_callback_group_event(
  const rclcpp::CallbackGroup::SharedPtr & callback_group)
{
  cbg_executor::AddCallbackGroupEvent event;
  event.callback_group = callback_group;
  std::shared_future<void> added = event.added.get_future().share();

  scheduler->add_management_event(std::move(event));

  return added;
}

std::shared_future<void> EventsCBGExecutor::queue_add_node_event(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node)
{
  cbg_executor::AddNodeEvent event;
  event.node = node;
  std::shared_future<void> added = event.added.get_future().share();

  scheduler->add_management_event(std::move(event));

  return added;
}

bool EventsCBGExecutor::handle_add_callback_group_event(
  const rclcpp::CallbackGroup::SharedPtr & callback_group)
{
  std::scoped_lock l(callback_groups_mutex);

  if (in_shutdown) {
    release_added_callback_group(callback_group);
    return false;
  }

  create_callback_group_data(callback_group, CallbackGroupData::Origin::ManualAdded, {});

  std::lock_guard lock{added_callback_groups_mutex_};
  for (AddedCallbackGroup & added : added_callback_groups) {
    if (rclcpp::detail::weak_ptr_refers_to(added.callback_group, callback_group)) {
      added.state = AssociationState::Added;
    }
  }

  return true;
}

bool EventsCBGExecutor::handle_add_node_event(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node)
{
  std::scoped_lock l(callback_groups_mutex);

  if (in_shutdown) {
    release_added_node(node);
    return false;
  }

  std::shared_ptr<std::atomic_bool> sync_pending;
  {
    std::lock_guard lock{added_nodes_mutex_};
    for (NodeData & added : added_nodes) {
      if (rclcpp::detail::weak_ptr_refers_to(added.node, node)) {
        added.state = AssociationState::Added;
        sync_pending = added.sync_pending;
      }
    }
  }

  if (!sync_pending) {
    // released by a shutdown in the meantime
    return false;
  }

  // Register the guard condition first, so that we don't miss groups that are created in the
  // meantime. The callback may be called from any thread and while holding locks of the node,
  // therefore it only queues the event. It is also called for every new entity of the node.
  node->get_shared_notify_guard_condition()->set_on_trigger_callback(
    [this, weak_node = node_interfaces::NodeBaseInterface::WeakPtr(node), sync_pending](size_t) {
      if (!sync_pending->exchange(true)) {
        scheduler->add_management_event(
          cbg_executor::SynchronizeNodeEvent{weak_node, sync_pending});
      }
    });

  create_callback_groups_of_node(node);

  return true;
}

void EventsCBGExecutor::handle_synchronize_node_event(
  const cbg_executor::SynchronizeNodeEvent & event)
{
  // Declared before the lock, as this may be the last reference to the node
  const auto node = event.node.lock();
  if (!node) {
    return;
  }

  std::scoped_lock l(callback_groups_mutex);

  // Cleared under the lock, so that only one further event can wait behind us. Must
  // be cleared before the callback groups of the node are read, to not miss a change.
  event.sync_pending->store(false);

  {
    std::lock_guard lock{added_nodes_mutex_};
    if (std::none_of(
        added_nodes.begin(), added_nodes.end(),
        [&node](const NodeData & added) {
          return added.state == AssociationState::Added &&
                 rclcpp::detail::weak_ptr_refers_to(added.node, node);
        }))
    {
      // removed in the meantime, or is being removed
      return;
    }
  }

  create_callback_groups_of_node(node);
}

void EventsCBGExecutor::create_callback_groups_of_node(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node)
{
  // Only collect the callback groups, as the node is locked while iterating.
  // Otherwise we would block everybody that creates a callback group meanwhile.
  std::vector<rclcpp::CallbackGroup::SharedPtr> groups;
  node->for_each_callback_group(
    [&groups](const rclcpp::CallbackGroup::SharedPtr & cbg) {
      if (cbg->automatically_add_to_executor_with_node()) {
        groups.push_back(cbg);
      }
    });

  for (const rclcpp::CallbackGroup::SharedPtr & cbg : groups) {
    create_callback_group_data(cbg, CallbackGroupData::Origin::Node, node);
  }
}

std::shared_future<void> EventsCBGExecutor::queue_finalize_callback_group_event(
  const rclcpp::CallbackGroup::SharedPtr & callback_group)
{
  cbg_executor::FinalizeCallbackGroupEvent event;
  event.callback_group = callback_group;
  std::shared_future<void> deleted = event.deleted.get_future().share();

  scheduler->add_management_event(std::move(event));

  return deleted;
}

void EventsCBGExecutor::handle_finalize_callback_group_event(
  cbg_executor::FinalizeCallbackGroupEvent event)
{
  // the lock also makes sure, that the handle is not deleted while we use it
  std::scoped_lock l(callback_groups_mutex);

  for (const CallbackGroupData & d : callback_groups) {
    if (rclcpp::detail::weak_ptr_refers_to(d.callback_group, event.callback_group)) {
      cbg_executor::DeleteCallbackGroupEvent delete_event;
      delete_event.callback_group = std::move(event.callback_group);
      delete_event.deleted = std::move(event.deleted);
      scheduler->add_management_event(
        &d.registered_entities->scheduler_cbg_handle, std::move(delete_event));
      return;
    }
  }

  // Not known to the scheduler, e.g. because it was not synchronized yet
  release_added_callback_group(event.callback_group);
  event.deleted.set_value();
}

std::shared_future<void> EventsCBGExecutor::queue_finalize_node_event(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node)
{
  cbg_executor::FinalizeNodeEvent event;
  event.node = node;
  std::shared_future<void> removed = event.removed.get_future().share();

  scheduler->add_management_event(std::move(event));

  return removed;
}

void EventsCBGExecutor::handle_finalize_node_event(cbg_executor::FinalizeNodeEvent event)
{
  auto removal = std::make_shared<cbg_executor::NodeRemoval>();
  removal->node = std::move(event.node);
  removal->removed = std::move(event.removed);

  {
    // The delete events also need this lock, therefore
    // none of them can finish before all of them are queued
    std::scoped_lock l(callback_groups_mutex);

    removal->node->get_shared_notify_guard_condition()->set_on_trigger_callback(nullptr);

    for (CallbackGroupData & d : callback_groups) {
      if (!rclcpp::detail::weak_ptr_refers_to(d.node, removal->node)) {
        continue;
      }

      if (is_manually_added(d.callback_group)) {
        // stays in the executor, until it is removed explicitly
        d.origin = CallbackGroupData::Origin::ManualAdded;
        d.node.reset();
        continue;
      }

      removal->pending_groups++;
      cbg_executor::DeleteCallbackGroupEvent delete_event;
      delete_event.callback_group = d.callback_group.lock();
      delete_event.node_removal = removal;
      scheduler->add_management_event(
        &d.registered_entities->scheduler_cbg_handle, std::move(delete_event));
    }

    if (removal->pending_groups != 0) {
      // will be finished by the last delete event
      return;
    }
  }

  finish_node_removal(*removal);
}

void EventsCBGExecutor::finish_node_removal(cbg_executor::NodeRemoval & removal)
{
  release_added_node(removal.node);

  // Drop our reference first, so that the node is not kept
  // alive by us, after the waiting thread was informed.
  removal.node.reset();
  removal.removed.set_value();
}

bool EventsCBGExecutor::is_manually_added(const rclcpp::CallbackGroup::WeakPtr & callback_group)
{
  const auto shr_ptr = callback_group.lock();
  if (!shr_ptr) {
    return false;
  }

  std::lock_guard lock{added_callback_groups_mutex_};
  return std::any_of(
    added_callback_groups.begin(), added_callback_groups.end(),
    [&shr_ptr](const AddedCallbackGroup & added) {
      return rclcpp::detail::weak_ptr_refers_to(added.callback_group, shr_ptr);
    });
}

void EventsCBGExecutor::create_callback_group_data(
  const rclcpp::CallbackGroup::SharedPtr & callback_group, CallbackGroupData::Origin origin,
  const node_interfaces::NodeBaseInterface::WeakPtr & node)
{
  for (CallbackGroupData & d : callback_groups) {
    if (rclcpp::detail::weak_ptr_refers_to(d.callback_group, callback_group)) {
      // already added
      if (origin == CallbackGroupData::Origin::Node) {
        d.node = node;
      }
      return;
    }
  }

  auto * handle = scheduler->add_callback_group(callback_group);
  CallbackGroupData new_entry{.callback_group = callback_group,
    .registered_entities = std::make_unique<cbg_executor::RegisteredEntityCache>(*scheduler,
    *timer_manager, callback_group, *handle), .origin = origin, .node = node};
  new_entry.registered_entities->regenerate_events();
  callback_groups.push_back(std::move(new_entry) );
}

void
EventsCBGExecutor::run(size_t this_thread_number, bool block_initially)
{
  cbg_executor::Worker & worker = scheduler->get_worker(this_thread_number);

  while (rclcpp::ok(this->context_) && !cancel_requested_.load() ) {
    if(block_initially) {
      block_initially = false;
      scheduler->block_worker_thread(&worker, cancel_requested_);
    }

    auto ready_entity = scheduler->get_next_ready_entity();

    if(ready_entity.moreEntitiesReady) {
      scheduler->unblock_one_worker_thread();
    }

    if(ready_entity.management_event_pending) {
      execute_management_events();
      continue;
    }

    if(!ready_entity.entity) {
      scheduler->block_worker_thread(&worker, cancel_requested_);
      continue;
    }

    ready_entity.entity->execute_function();

    // Release the entity first. It must not be kept alive by us,
    // after somebody was informed that its callback group was removed.
    ready_entity.entity->execute_function = nullptr;
    scheduler->mark_entity_as_executed(*ready_entity.entity, true);
  }
}

void
EventsCBGExecutor::run(
  size_t this_thread_number,
  const std::function<void(const std::exception & e)> & exception_handler)
{
  cbg_executor::Worker & worker = scheduler->get_worker(this_thread_number);

  while (rclcpp::ok(this->context_) && !cancel_requested_.load() ) {
    auto ready_entity = scheduler->get_next_ready_entity();

    if(ready_entity.moreEntitiesReady) {
      scheduler->unblock_one_worker_thread();
    }

    if(ready_entity.management_event_pending) {
      execute_management_events();
      continue;
    }

    if(!ready_entity.entity) {
      scheduler->block_worker_thread(&worker, cancel_requested_);
      continue;
    }

    try {
      ready_entity.entity->execute_function();
    } catch (const std::exception & e) {
      exception_handler(e);
    }

    // Release the entity first. It must not be kept alive by us,
    // after somebody was informed that its callback group was removed.
    ready_entity.entity->execute_function = nullptr;
    scheduler->mark_entity_as_executed(*ready_entity.entity, true);
  }
}


void EventsCBGExecutor::spin_once_internal(std::chrono::nanoseconds timeout)
{
  if (!rclcpp::ok(this->context_) || cancel_requested_.load() ) {
    return;
  }

  const auto get_next_ready_entity = [this]() {
      auto next = scheduler->get_next_ready_entity();
      while(next.management_event_pending) {
        execute_management_events();
        next = scheduler->get_next_ready_entity();
      }
      return next;
    };

  auto ready_entity = get_next_ready_entity();
  if(!ready_entity.entity) {
    if (timeout < std::chrono::nanoseconds::zero()) {
      // can't use std::chrono::nanoseconds::max, as wait_for
      // internally computes end time by using ::now() + timeout
      // as a workaround, we use some absurd high timeout
      timeout = std::chrono::hours(10000);
    }

    // nobody else uses the worker, as only one spin function can be active
    cbg_executor::Worker & worker = scheduler->get_worker(0);

    scheduler->block_worker_thread_for(&worker, timeout, cancel_requested_);

    ready_entity = get_next_ready_entity();

    if (!ready_entity.entity) {
      return;
    }
  }

  ready_entity.entity->execute_function();

  // Release the entity first. It must not be kept alive by us,
  // after somebody was informed that its callback group was removed.
  ready_entity.entity->execute_function = nullptr;
  scheduler->mark_entity_as_executed(*ready_entity.entity, false);
}

void
EventsCBGExecutor::spin_once(std::chrono::nanoseconds timeout)
{
  if (spinning.exchange(true) ) {
    throw std::runtime_error("spin_once() called while already spinning");
  }
  RCPPUTILS_SCOPE_EXIT(this->stop_spinning(););
  if (cancel_requested_.load()) {
    return;
  }

  spin_once_internal(timeout);
}


void
EventsCBGExecutor::spin_some(std::chrono::nanoseconds max_duration)
{
  collect_and_execute_ready_events(max_duration, false);
}

void EventsCBGExecutor::spin_all(std::chrono::nanoseconds max_duration)
{
  if (max_duration < std::chrono::nanoseconds::zero() ) {
    throw std::invalid_argument("max_duration must be greater than or equal to 0");
  }

  collect_and_execute_ready_events(max_duration, true);
}

bool EventsCBGExecutor::collect_and_execute_ready_events(
  std::chrono::nanoseconds max_duration,
  bool recollect_if_no_work_available)
{
  if (spinning.exchange(true) ) {
    throw std::runtime_error("collect_and_execute_ready_events() called while already spinning");
  }
  RCPPUTILS_SCOPE_EXIT(this->stop_spinning(););
  if (cancel_requested_.load()) {
    return false;
  }

  const auto start = std::chrono::steady_clock::now();
  // a max_duration of 0 means that there is no time limit
  const auto end_time = max_duration == std::chrono::nanoseconds::zero() ?
    std::chrono::steady_clock::time_point::max() : start + max_duration;
  auto cur_time = start;

  bool had_work = false;

  while (rclcpp::ok(this->context_) && !cancel_requested_.load() && cur_time <= end_time) {
    execute_management_events();

    bool management_events_executed = false;
    const bool found_work =
      execute_previous_ready_executables_until(end_time, management_events_executed);

    had_work |= found_work;

    if (!found_work && !management_events_executed) {
      return had_work;
    }

    // If entities were added, the collected work did not contain their events yet. In this
    // case we need to collect once more, even if we shall only collect once. Otherwise the
    // new entities would not be served before the next call.
    if (!recollect_if_no_work_available && !management_events_executed) {
      // we are done
      return had_work;
    }

    cur_time = std::chrono::steady_clock::now();
  }

  return had_work;
}
void
EventsCBGExecutor::spin()
{
  if (spinning.exchange(true)) {
    throw std::runtime_error("spin() called while already spinning");
  }
  RCPPUTILS_SCOPE_EXIT(this->stop_spinning(););
  if (cancel_requested_.load()) {
    return;
  }
  std::vector<std::thread> threads;
  size_t thread_id = 0;
  for ( ; thread_id < number_of_threads_ - 1; ++thread_id) {
    threads.emplace_back([this, thread_id]()
      {
        run(thread_id, true);
    });
  }

  run(thread_id, false);
  for (auto & thread : threads) {
    thread.join();
  }
}

void EventsCBGExecutor::spin(
  const std::function<void(const std::exception & e)> & exception_handler)
{
  if (spinning.exchange(true) ) {
    throw std::runtime_error("spin() called while already spinning");
  }
  RCPPUTILS_SCOPE_EXIT(this->stop_spinning(););
  if (cancel_requested_.load()) {
    return;
  }
  std::vector<std::thread> threads;
  size_t thread_id = 0;
  for ( ; thread_id < number_of_threads_ - 1; ++thread_id) {
    threads.emplace_back([this, thread_id, exception_handler]()
      {
        run(thread_id, exception_handler);
      }
    );
  }

  run(thread_id, exception_handler);
  for (auto & thread : threads) {
    thread.join();
  }
}

void
EventsCBGExecutor::add_callback_group(
  const rclcpp::CallbackGroup::SharedPtr & group_ptr,
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & /*node_ptr*/,
  bool /*notify*/)
{
  add_callback_group_async(group_ptr);
}

void
EventsCBGExecutor::cancel()
{
  // Only request the cancellation; the spinning flag is owned by the spin
  // functions and is cleared when they actually return.  This keeps
  // is_spinning() true until the executor has really stopped, and a cancel
  // issued before a spin is "held" until the next spin consumes it.
  cancel_requested_.store(true);

  if(spinning) {
    scheduler->release_all_worker_threads();
  }

  try {
    interrupt_guard_condition_->trigger();
  } catch (const rclcpp::exceptions::RCLError & ex) {
    throw std::runtime_error(
            std::string("Failed to trigger guard condition in cancel: ") + ex.what() );
  }
}

std::vector<rclcpp::CallbackGroup::WeakPtr>
EventsCBGExecutor::get_all_callback_groups()
{
  execute_management_events_if_not_spinning();

  std::lock_guard lock{callback_groups_mutex};
  std::vector<rclcpp::CallbackGroup::WeakPtr> ret;
  ret.reserve(callback_groups.size());
  for( auto & cbg_data : callback_groups) {
    ret.push_back(cbg_data.callback_group);
  }
  return ret;
}

std::vector<rclcpp::CallbackGroup::WeakPtr>
EventsCBGExecutor::get_manually_added_callback_groups()
{
  execute_management_events_if_not_spinning();

  std::lock_guard lock{callback_groups_mutex};
  std::vector<rclcpp::CallbackGroup::WeakPtr> ret;
  ret.reserve(callback_groups.size());
  for( auto & cbg_data : callback_groups) {
    if(cbg_data.origin == CallbackGroupData::Origin::ManualAdded) {
      ret.push_back(cbg_data.callback_group);
    }
  }
  return ret;
}

std::vector<rclcpp::CallbackGroup::WeakPtr>
EventsCBGExecutor::get_automatically_added_callback_groups_from_nodes()
{
  execute_management_events_if_not_spinning();

  std::lock_guard lock{callback_groups_mutex};
  std::vector<rclcpp::CallbackGroup::WeakPtr> ret;
  ret.reserve(callback_groups.size());
  for( auto & cbg_data : callback_groups) {
    if(cbg_data.origin == CallbackGroupData::Origin::Node) {
      ret.push_back(cbg_data.callback_group);
    }
  }
  return ret;
}

void EventsCBGExecutor::unregister_event_callbacks(const rclcpp::CallbackGroup::SharedPtr & cbg)
const
{
  const auto remove_sub = [](const rclcpp::SubscriptionBase::SharedPtr & s) {
      s->clear_on_new_message_callback();
    };
  const auto remove_timer = [this](const rclcpp::TimerBase::SharedPtr & s) {
      timer_manager->remove_timer(s);
    };

  const auto remove_client = [](const rclcpp::ClientBase::SharedPtr & s) {
      s->clear_on_new_response_callback();
    };

  const auto remove_service = [](const rclcpp::ServiceBase::SharedPtr & s) {
      s->clear_on_new_request_callback();
    };

  auto gc_ptr = cbg->get_notify_guard_condition();
  if (gc_ptr) {
    gc_ptr->set_on_trigger_callback(std::function<void(size_t)>());
  }

  const auto remove_waitable = [](const rclcpp::Waitable::SharedPtr & s) {
      s->clear_on_ready_callback();
    };


  cbg->collect_all_ptrs(remove_sub, remove_service, remove_client, remove_timer, remove_waitable);
}


void
EventsCBGExecutor::remove_callback_group(
  const rclcpp::CallbackGroup::SharedPtr & group_ptr,
  bool /*notify*/)
{
  remove_callback_group_async(group_ptr);
}

std::shared_future<void>
EventsCBGExecutor::add_callback_group_async(const rclcpp::CallbackGroup::SharedPtr & group_ptr)
{
  if (group_ptr->get_associated_with_executor_atomic().exchange(true)) {
    throw std::runtime_error(
            "Callback group has already been added to an executor, or is still being removed.");
  }

  {
    std::lock_guard lock{added_callback_groups_mutex_};
    added_callback_groups.push_back({group_ptr, AssociationState::Adding});
  }

  std::shared_future<void> added = queue_add_callback_group_event(group_ptr);

  execute_management_events_if_not_spinning();

  return added;
}

void
EventsCBGExecutor::add_callback_group_blocking(const rclcpp::CallbackGroup::SharedPtr & group_ptr)
{
  const std::shared_future<void> added = add_callback_group_async(group_ptr);

  // Don't rely on the spinning threads, as we may be called by the only one
  execute_management_events();

  added.get();
}

std::shared_future<void>
EventsCBGExecutor::remove_callback_group_async(const rclcpp::CallbackGroup::SharedPtr & group_ptr)
{
  {
    std::lock_guard lock{added_callback_groups_mutex_};

    auto it = std::find_if(
      added_callback_groups.begin(), added_callback_groups.end(),
      [&group_ptr](const AddedCallbackGroup & added) {
        return rclcpp::detail::weak_ptr_refers_to(added.callback_group, group_ptr);
      });

    if (it == added_callback_groups.end()) {
      throw std::runtime_error("Callback group needs to be associated with this executor.");
    }

    if (it->state != AssociationState::Added) {
      throw std::runtime_error("Callback group is still being added or removed.");
    }

    it->state = AssociationState::Removing;
  }

  std::shared_future<void> removed = queue_finalize_callback_group_event(group_ptr);

  execute_management_events_if_not_spinning();

  return removed;
}

void
EventsCBGExecutor::remove_callback_group_blocking(
  const rclcpp::CallbackGroup::SharedPtr & group_ptr)
{
  const std::shared_future<void> removed = remove_callback_group_async(group_ptr);

  // Don't rely on the spinning threads, as we may be called by the only one. If a callback of the
  // group is executing, the group is deleted by the spinning threads, after the callback returned.
  execute_management_events();

  removed.get();
}

void
EventsCBGExecutor::add_node(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr,
  bool /*notify*/)
{
  add_node_async(node_ptr);
}

void
EventsCBGExecutor::add_node(const std::shared_ptr<rclcpp::Node> & node_ptr, bool notify)
{
  add_node(node_ptr->get_node_base_interface(), notify);
}

void
EventsCBGExecutor::remove_node(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr,
  bool /*notify*/)
{
  remove_node_async(node_ptr);
}

void
EventsCBGExecutor::remove_node(const std::shared_ptr<rclcpp::Node> & node_ptr, bool notify)
{
  remove_node(node_ptr->get_node_base_interface(), notify);
}

std::shared_future<void>
EventsCBGExecutor::add_node_async(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr)
{
  if (node_ptr->get_associated_with_executor_atomic().exchange(true)) {
    throw std::runtime_error(
            std::string("Node '") + node_ptr->get_fully_qualified_name() +
            "' has already been added to an executor, or is still being removed.");
  }

  {
    std::lock_guard lock{added_nodes_mutex_};
    added_nodes.push_back(
      {node_ptr, node_ptr->get_shared_notify_guard_condition(), AssociationState::Adding,
        std::make_shared<std::atomic_bool>(false)});
  }

  std::shared_future<void> added = queue_add_node_event(node_ptr);

  execute_management_events_if_not_spinning();

  return added;
}

std::shared_future<void>
EventsCBGExecutor::add_node_async(const std::shared_ptr<rclcpp::Node> & node_ptr)
{
  return add_node_async(node_ptr->get_node_base_interface());
}

void
EventsCBGExecutor::add_node_blocking(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr)
{
  const std::shared_future<void> added = add_node_async(node_ptr);

  // Don't rely on the spinning threads, as we may be called by the only one
  execute_management_events();

  added.get();
}

void
EventsCBGExecutor::add_node_blocking(const std::shared_ptr<rclcpp::Node> & node_ptr)
{
  add_node_blocking(node_ptr->get_node_base_interface());
}

std::shared_future<void>
EventsCBGExecutor::remove_node_async(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr)
{
  {
    std::lock_guard lock{added_nodes_mutex_};

    auto it = std::find_if(
      added_nodes.begin(), added_nodes.end(),
      [&node_ptr](const NodeData & added) {
        return rclcpp::detail::weak_ptr_refers_to(added.node, node_ptr);
      });

    if (it == added_nodes.end()) {
      throw std::runtime_error(
              std::string("Node '") + node_ptr->get_fully_qualified_name() +
              "' needs to be associated with this executor.");
    }

    if (it->state != AssociationState::Added) {
      throw std::runtime_error(
              std::string("Node '") + node_ptr->get_fully_qualified_name() +
              "' is still being added or removed.");
    }

    it->state = AssociationState::Removing;
  }

  std::shared_future<void> removed = queue_finalize_node_event(node_ptr);

  execute_management_events_if_not_spinning();

  return removed;
}

std::shared_future<void>
EventsCBGExecutor::remove_node_async(const std::shared_ptr<rclcpp::Node> & node_ptr)
{
  return remove_node_async(node_ptr->get_node_base_interface());
}

void
EventsCBGExecutor::remove_node_blocking(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr)
{
  const std::shared_future<void> removed = remove_node_async(node_ptr);

  // Don't rely on the spinning threads, as we may be called by the only one. Callback groups that
  // are executing are deleted by the spinning threads, after their callbacks returned.
  execute_management_events();

  removed.get();
}

void
EventsCBGExecutor::remove_node_blocking(const std::shared_ptr<rclcpp::Node> & node_ptr)
{
  remove_node_blocking(node_ptr->get_node_base_interface());
}

// add a callback group to the executor, not bound to any node
void EventsCBGExecutor::add_callback_group_only(const rclcpp::CallbackGroup::SharedPtr & group_ptr)
{
  add_callback_group(group_ptr, nullptr, true);
}
}  // namespace rclcpp::executors
