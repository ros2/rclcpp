// Copyright 2024 Cellumation GmbH.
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
#pragma once

#include <atomic>
#include <algorithm>
#include <condition_variable>
#include <deque>
#include <functional>
#include <future>
#include <list>
#include <memory>
#include <mutex>
#include <utility>
#include <variant>
#include <vector>

#include <rclcpp/callback_group.hpp>
#include <rclcpp/node_interfaces/node_base_interface.hpp>
#include "global_event_id_provider.hpp"

namespace rclcpp
{
namespace executors
{
namespace cbg_executor
{
/**
 * A thread that executes entities. Owned by the scheduler, so that it is still valid if
 * a thread is delayed in unblock(), while the woken up worker already stopped spinning.
 */
struct Worker
{
  std::mutex mutex;
  std::condition_variable condition_variable;
  std::atomic<bool> wakeup = false;

  void prepare_block()
  {
    wakeup = false;
  }

  void block()
  {
    std::unique_lock lk(mutex);
    condition_variable.wait(lk, [this]() -> bool {
        return wakeup;
    });
  }

  void block_for(std::chrono::nanoseconds timeout)
  {
    std::unique_lock lk(mutex);
    condition_variable.wait_for(lk, timeout, [this]() -> bool {
        return wakeup;
    });
  }

  /**
   * The notification happens after the mutex was released, as the
   * notified thread would directly run into the locked mutex otherwise.
   */
  void unblock()
  {
    {
      std::unique_lock lk(mutex);
      wakeup = true;
    }
    condition_variable.notify_one();
  }
};

/**
 * Queue of blocked (idle) worker threads.
 *
 * The queue has no mutex of its own. It is protected by the
 * ready_callback_groups_mutex of the scheduler, which makes
 * "check for work and enqueue self" atomic with respect to
 * "add work and wake a worker", without taking a second lock.
 */
struct WorkerQueue
{
  std::deque<Worker *> workers;

  /**
   * Removes and returns the most recently blocked worker, or nullptr
   * if no worker is blocked.
   */
  Worker * pop_blocked_worker_thread()
  {
    if(workers.empty()) {
      // no threads available
      return nullptr;
    }
    Worker * worker = workers.front();
    workers.pop_front();
    return worker;
  }

  /**
   * Registers the worker as blocked.
   */
  void push_blocked_worker_thread(Worker * worker)
  {
    workers.push_front(worker);
  }

  /**
   * Removes the given worker from the queue, if it is still in there.
   * Needed for timed blocks, where the worker may wake up on its own
   * without anyone having removed it from the queue.
   *
   * @return false, if somebody else removed the worker. In this
   *         case unblock() was, or will be called on the worker.
   */
  bool remove_worker_thread(Worker * worker)
  {
    auto it = std::find(workers.begin(), workers.end(), worker);
    if(it == workers.end()) {
      return false;
    }
    workers.erase(it);
    return true;
  }

  /**
   * Removes all blocked workers from the queue. Returns the removed
   * workers, the caller must unblock them after dropping the lock.
   */
  std::deque<Worker *> release_all_worker_threads()
  {
    std::deque<Worker *> cpy;
    cpy.swap(workers);
    return cpy;
  }
};

struct AddCallbackGroupEvent
{
  rclcpp::CallbackGroup::SharedPtr callback_group;

  // Will be set, after the callback group was added. If the event is dropped,
  // because of a shutdown, the future reports a broken promise.
  std::promise<void> added;
};

struct AddNodeEvent
{
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node;

  // Will be set, after all callback groups of the node were added. If the event
  // is dropped, because of a shutdown, the future reports a broken promise.
  std::promise<void> added;
};

/**
 * Adds the callback groups that were created by the node since
 * the last synchronization. Queued at the scheduler.
 */
struct SynchronizeNodeEvent
{
  rclcpp::node_interfaces::NodeBaseInterface::WeakPtr node;

  // True as long as the event is queued or waits for its turn. Must be cleared before
  // looking at the node, so that changes that happen in the meantime queue a new event.
  std::shared_ptr<std::atomic_bool> sync_pending;
};

/**
 * Synchronizes the registered entities with the ones of the callback group. If the callback
 * group was destroyed, its handle is deleted. Must be queued at the handle of the callback
 * group, as nothing of the callback group may be executing.
 */
struct SynchronizeGroupEvent
{
};

/**
 * Requests the removal of a callback group. Queued at the scheduler. Queues a
 * DeleteCallbackGroupEvent at the handle of the callback group, from there on
 * no further entity of the callback group is executed.
 */
struct FinalizeCallbackGroupEvent
{
  rclcpp::CallbackGroup::SharedPtr callback_group;

  // Will be moved to the DeleteCallbackGroupEvent
  std::promise<void> deleted;
};

/**
 * Requests the removal of a node. Queued at the scheduler. Queues a
 * DeleteCallbackGroupEvent for every callback group that was added by the node.
 */
struct FinalizeNodeEvent
{
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node;

  // Will be moved to the NodeRemoval
  std::promise<void> removed;
};

/**
 * State of an ongoing removal of a node, shared
 * by the delete events of its callback groups.
 */
struct NodeRemoval
{
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node;

  // Will be set, after the last callback group was deleted. If the events are
  // dropped, because of a shutdown, the future reports a broken promise.
  std::promise<void> removed;

  // number of callback groups that were not deleted yet
  std::atomic<size_t> pending_groups = 0;
};

/**
 * Deletes the callback group it is queued at. Queued at the handle of the
 * callback group, as nothing of the callback group may be executing.
 */
struct DeleteCallbackGroupEvent
{
  // Keeps the callback group alive until it was deleted. Empty, if the
  // callback group was already destroyed, before its node was removed.
  rclcpp::CallbackGroup::SharedPtr callback_group;

  // Will be set, after the callback group was deleted. If the event is dropped, because the
  // deletion was already requested or of a shutdown, the future reports a broken promise.
  std::promise<void> deleted;

  // Set, if the callback group is deleted because its node is removed
  std::shared_ptr<NodeRemoval> node_removal;
};

/**
 * Events that manage a callback group itself, in contrast
 * to the events of the entities inside of the group.
 */
using ManagementEvent = std::variant<AddCallbackGroupEvent, AddNodeEvent,
    SynchronizeNodeEvent, SynchronizeGroupEvent, FinalizeCallbackGroupEvent,
    FinalizeNodeEvent, DeleteCallbackGroupEvent>;

class CBGScheduler
{
public:
  struct CallbackGroupHandle;

  struct ExecutableEntity
  {
    // if called executes the entity
    std::function<void()> execute_function;
    // The callback group associated with the entity. Can be nullptr.
    CallbackGroupHandle *callback_handle = nullptr;
  };

  struct WaitableWithEventType
  {
    rclcpp::Waitable::WeakPtr waitable;
    int internal_event_type;

    bool expired() const
    {
      return waitable.expired();
    }
  };

  struct CallbackGroupHandle
  {
    explicit CallbackGroupHandle(CBGScheduler & scheduler, CallbackGroupType type)
    : scheduler(scheduler), type(type)
    {
    }

    CallbackGroupHandle(const CallbackGroupHandle &) = delete;
    CallbackGroupHandle(CallbackGroupHandle &&) = delete;

    virtual ~CallbackGroupHandle() = default;

    CallbackGroupHandle & operator=(const CallbackGroupHandle &) = delete;
    CallbackGroupHandle & operator=(CallbackGroupHandle &&) = delete;

    virtual std::function<void(size_t)> get_ready_callback_for_entity(
      const rclcpp::SubscriptionBase::WeakPtr & entity) = 0;
    virtual std::function<void(std::function<void()> executed_callback)>
    get_ready_callback_for_entity(const rclcpp::TimerBase::WeakPtr & entity) = 0;
    virtual std::function<void(size_t)> get_ready_callback_for_entity(
      const rclcpp::ClientBase::WeakPtr & entity) = 0;
    virtual std::function<void(size_t)> get_ready_callback_for_entity(
      const rclcpp::ServiceBase::WeakPtr & entity) = 0;
    virtual std::function<void(size_t,
      int)> get_ready_callback_for_entity(const rclcpp::Waitable::WeakPtr & entity) = 0;

    CallbackGroupType get_type() {return type;}

protected:
    CBGScheduler & scheduler;

    /**
     * Will always be called under lock of ready_mutex
     */
    virtual bool has_ready_entities() const = 0;

    /**
     * Executes the given function to add an entity
     * under the ready mutex. Afterwards the function
     * checks if the scheduler needs to be informed
     * that the callback group got ready and informs
     * it if needed.
     */
    template<typename add_fun>
    void add_ready_entity(const add_fun & fun)
    {
      {
        std::lock_guard l(ready_mutex);

        fun();

        // The scheduler already knows about this group. Either it is queued, or
        // something is executing and the group will be queued afterwards.
        if(!idle) {
          return;
        }

        idle = false;
      }

      // We had no work before, therefore the scheduler needs to check,
      // if this callback group can be moved into the list of ready callback groups.
      scheduler.callback_group_ready(this);
    }

    // Protects the ready entities and idle. May be acquired while holding the
    // ready_callback_groups_mutex of the scheduler, but never the other way around.
    std::mutex ready_mutex;

    // True, if the scheduler must be informed about the next ready entity.
    // Protected by ready_mutex
    bool idle = true;

private:
    friend class CBGScheduler;

    // The following members are only accessed by the scheduler,
    // and are protected by its ready_callback_groups_mutex.

    // pending management events
    std::deque<ManagementEvent> management_events;

    // number of entities and management events, that are currently executing
    size_t nr_executing = 0;

    // will be set if a management event is executing, or if
    // cbg is mutual exclusive and something is executing
    bool not_ready = false;

    // true if this cbg is inside the scheduler's queue. This is
    // never the case, while a management event is pending or executing.
    bool in_queue = false;

    // true if this cbg is inside the scheduler's queue for management events
    bool in_management_queue = false;

    // type of the underlying callback group
    CallbackGroupType type;
  };

  CBGScheduler() = default;
  CBGScheduler(const CBGScheduler &) = delete;
  CBGScheduler(CBGScheduler &&) = delete;
  virtual ~CBGScheduler() = default;

  CBGScheduler & operator=(const CBGScheduler &) = delete;
  CBGScheduler & operator=(CBGScheduler &&) = delete;

  /**
   * Must be called once, before any worker is used.
   */
  void create_workers(size_t number_of_workers)
  {
    all_workers = std::vector<Worker>(number_of_workers);
  }

  /**
   * Returns the worker of the given thread. It must
   * only be used by one thread at the same time.
   */
  Worker & get_worker(size_t thread_number)
  {
    return all_workers.at(thread_number);
  }

  CallbackGroupHandle * add_callback_group(const rclcpp::CallbackGroup::SharedPtr & callback_group)
  {
    auto uPtr = get_handle_for_callback_group(callback_group);
    CallbackGroupHandle * ret = uPtr.get();

    std::lock_guard lk(ready_callback_groups_mutex);

    callback_groups.push_back(std::move(uPtr));
    return ret;
  }

  void remove_callback_group(const CallbackGroupHandle *callback_handle)
  {
    std::lock_guard lk(ready_callback_groups_mutex);

    auto cbg_it = std::find(ready_callback_groups.begin(),
          ready_callback_groups.end(), callback_handle);
    if (cbg_it != ready_callback_groups.end()) {
      ready_callback_groups.erase(cbg_it);
    }

    auto management_it = std::find(ready_management_groups.begin(),
          ready_management_groups.end(), callback_handle);
    if (management_it != ready_management_groups.end()) {
      ready_management_groups.erase(management_it);
    }

    callback_groups.remove_if([&callback_handle] (const auto & e) {
        return e.get() == callback_handle;
    });
  }

  /**
   * Will be called, by CallbackGroupHandle if any entity in the cb group is ready for execution
   * and the cb group was idle before
   */
  void callback_group_ready(CallbackGroupHandle *handle)
  {
    Worker * worker = nullptr;
    {
      std::lock_guard l(ready_callback_groups_mutex);

      if(handle->not_ready || !handle->management_events.empty()) {
        // will be queued by mark_as_executed
        return;
      }

      if(!handle->in_queue) {
        ready_callback_groups.push_back(handle);
        handle->in_queue = true;
      }

      // decided under the same lock, to avoid locking the mutex a second time
      worker = pop_worker_to_unblock();
    }

    if(worker != nullptr) {
      worker->unblock();
    }
  }

  /**
   * Queues a management event at a callback group.
   *
   * Management events are executed before all pending entity events, but never
   * in parallel to another event of this group. This also applies to reentrant
   * groups: While a management event is pending, no further entity event is
   * started, until the executing ones are done.
   *
   * If an event of the same type is already pending, the new one is dropped.
   */
  void add_management_event(CallbackGroupHandle *handle, ManagementEvent event)
  {
    {
      std::lock_guard l(ready_callback_groups_mutex);

      for(const ManagementEvent & pending : handle->management_events) {
        // This primary filters multiple sync events in series
        if(pending.index() == event.index()) {
          return;
        }
      }

      handle->management_events.push_back(std::move(event));

      if(handle->in_queue) {
        ready_callback_groups.erase(
          std::find(ready_callback_groups.begin(), ready_callback_groups.end(), handle));
        handle->in_queue = false;
      }

      enqueue_if_executable(handle);

      if(!handle->in_management_queue) {
        // will be queued by mark_as_executed, as soon as nothing is executing
        return;
      }
    }

    unblock_one_worker_thread();
  }

  /**
   * Returns true if a DeleteCallbackGroupEvent is queued at the callback group.
   */
  bool is_delete_pending(const CallbackGroupHandle *handle)
  {
    std::lock_guard l(ready_callback_groups_mutex);
    return std::any_of(
      handle->management_events.begin(), handle->management_events.end(),
      [](const ManagementEvent & event) {
        return std::holds_alternative<DeleteCallbackGroupEvent>(event);
      });
  }

  /**
   * Queues a management event, that does not need to wait for a callback group.
   * E.g. because the callback group is not known to the scheduler yet.
   */
  void add_management_event(ManagementEvent event)
  {
    {
      std::lock_guard l(ready_callback_groups_mutex);
      management_events.push_back(std::move(event));
    }
    unblock_one_worker_thread();
  }

  struct ManagementEventWithHandle
  {
    ManagementEvent event;
    // The callback group the event was queued at. Can be nullptr. If set,
    // mark_management_event_as_executed must be called after the event was executed,
    // unless the event deleted the callback group.
    CallbackGroupHandle *callback_handle = nullptr;
  };

  /**
   * Returns the next management event that shall be
   * executed, or nullopt if there is none.
   */
  std::optional<ManagementEventWithHandle> get_next_management_event()
  {
    std::lock_guard l(ready_callback_groups_mutex);

    if(!management_events.empty()) {
      ManagementEventWithHandle ret{std::move(management_events.front()), nullptr};
      management_events.pop_front();
      return ret;
    }

    if(!ready_management_groups.empty()) {
      CallbackGroupHandle * handle = ready_management_groups.front();
      ready_management_groups.pop_front();
      handle->in_management_queue = false;

      // A group is only queued, if it has a pending event and nothing is executing
      ManagementEventWithHandle ret{std::move(handle->management_events.front()), handle};
      handle->management_events.pop_front();

      handle->nr_executing++;
      // nothing may be executed in parallel, even if the group is reentrant
      handle->not_ready = true;

      return ret;
    }

    return std::nullopt;
  }

  struct ExecutableEntityWithInfo
  {
    std::optional<ExecutableEntity> entity;
    bool moreEntitiesReady{};
    // If true, no entity is returned, and the caller must execute
    // the pending management events before asking again.
    bool management_event_pending = false;
  };

  /**
   * Returns the next ready entity that shall be executed.
   * If a entity is removed here, the scheduler may assume that
   * it will be executed, and that the function mark_entity_as_executed
   * will be called afterwards.
   *
   * Management events have priority, therefore no entity
   * is returned as long as one of them can be executed.
   */
  ExecutableEntityWithInfo get_next_ready_entity()
  {
    std::lock_guard l(ready_callback_groups_mutex);
    worker_checking_for_work = false;

    if(has_executable_management_event()) {
      return ExecutableEntityWithInfo{.entity = std::nullopt,
        .moreEntitiesReady = !ready_callback_groups.empty(),
        .management_event_pending = true};
    }

    return get_next_ready_entity_intern();
  }

  ExecutableEntityWithInfo get_next_ready_entity(
    GlobalEventIdProvider::MonotonicId max_id)
  {
    std::lock_guard l(ready_callback_groups_mutex);
    worker_checking_for_work = false;

    if(has_executable_management_event()) {
      return ExecutableEntityWithInfo{.entity = std::nullopt,
        .moreEntitiesReady = !ready_callback_groups.empty(),
        .management_event_pending = true};
    }

    return get_next_ready_entity_intern(max_id);
  }

  /**
   * Will be called while holding the ready_callback_groups_mutex lock
   */
  virtual ExecutableEntityWithInfo get_next_ready_entity_intern() = 0;
  virtual ExecutableEntityWithInfo get_next_ready_entity_intern(
    GlobalEventIdProvider::MonotonicId max_id) = 0;

  /**
   * Must be called, after a entity was executed. This function will
   * normally be used, to mark the associated callback group as ready
   * again.
   *
   * @param caller_checks_for_work Must only be true, if the calling thread will call
   *                               get_next_ready_entity() afterwards. Suppresses the wakeup of
   *                               further threads until then, as it would be harmful to wake
   *                               another thread for nothing.
   */
  void mark_entity_as_executed(const ExecutableEntity & e, bool caller_checks_for_work)
  {
    std::lock_guard l(ready_callback_groups_mutex);
    if(caller_checks_for_work) {
      worker_checking_for_work = true;
    }
    if(e.callback_handle != nullptr) {
      mark_as_executed_intern(e.callback_handle);
    }
  }

  /**
   * Must be called, after a management event of the given callback group was
   * executed, unless the event deleted the callback group.
   */
  void mark_management_event_as_executed(CallbackGroupHandle *handle)
  {
    std::lock_guard l(ready_callback_groups_mutex);
    mark_as_executed_intern(handle);
  }

  /**
   * Wakes up one blocked worker thread, unless a worker is already
   * on its way to get_next_ready_entity().
   */
  void unblock_one_worker_thread()
  {
    Worker * worker = nullptr;
    {
      std::lock_guard l(ready_callback_groups_mutex);
      worker = pop_worker_to_unblock();
    }

    if(worker != nullptr) {
      worker->unblock();
    }
  }

  /**
   * Blocks the worker until work is available. Checking for work and
   * registering as blocked happens atomically under the same lock that
   * callback_group_ready / add_management_event use to add work, so no wakeup
   * can be lost in between. Returns immediately if work showed up,
   * or if cancel_requested is set.
   *
   * @param cancel_requested must be set before calling release_all_worker_threads
   */
  void block_worker_thread(Worker * worker, const std::atomic_bool & cancel_requested)
  {
    if(!prepare_and_enqueue_worker(worker, cancel_requested)) {
      return;
    }
    worker->block();
  }

  void block_worker_thread_for(
    Worker * worker, std::chrono::nanoseconds timeout, const std::atomic_bool & cancel_requested)
  {
    if(!prepare_and_enqueue_worker(worker, cancel_requested)) {
      return;
    }
    worker->block_for(timeout);

    // on timeout the worker is still in the queue, remove it, as
    // nobody is waiting any more after this call
    bool removed = false;
    {
      std::lock_guard lk(ready_callback_groups_mutex);
      removed = worker_queue.remove_worker_thread(worker);
    }
    if(!removed) {
      // Somebody took the worker out of the queue, and is going to unblock it. Wait for
      // it, as the wakeup would otherwise hit the next call that blocks this worker.
      worker->block();
    }
  }

  /**
   * Wakes up all blocked workers. Workers that try to block afterwards
   * are only stopped by the cancel_requested flag given to them.
   */
  void release_all_worker_threads()
  {
    std::deque<Worker *> workers;
    {
      std::lock_guard lk(ready_callback_groups_mutex);
      workers = worker_queue.release_all_worker_threads();
    }
    for(Worker * worker : workers) {
      worker->unblock();
    }
  }

protected:
  virtual std::unique_ptr<CallbackGroupHandle> get_handle_for_callback_group(
    const rclcpp::CallbackGroup::SharedPtr & callback_group) = 0;

  /**
   * Returns true if get_next_management_event would return an event.
   * Must be called under lock of ready_callback_groups_mutex.
   */
  bool has_executable_management_event() const
  {
    return !management_events.empty() || !ready_management_groups.empty();
  }

  /**
   * Must be called by derived classes if a ready entity is returned.
   * Must be called under lock of ready_callback_groups_mutex.
   */
  void mark_as_executing(CallbackGroupHandle *handle)
  {
    handle->nr_executing++;
    if(handle->type != CallbackGroupType::Reentrant) {
      handle->not_ready = true;
    }
  }

  /**
   * Must be called by derived classes if they removed the handle from ready_callback_groups.
   * Must be called under lock of ready_callback_groups_mutex.
   */
  void mark_as_dequeued(CallbackGroupHandle *handle)
  {
    handle->in_queue = false;
  }

  /**
   * Adds the callback group to the matching queue, if it has work that can be executed
   * right now. This is the case for management events, if nothing is executing, and for
   * entities, if no management event is pending.
   * Must be called under lock of ready_callback_groups_mutex.
   */
  void enqueue_if_executable(CallbackGroupHandle *handle)
  {
    if(!handle->management_events.empty()) {
      if(handle->nr_executing == 0 && !handle->in_management_queue) {
        ready_management_groups.push_back(handle);
        handle->in_management_queue = true;
      }
      return;
    }

    if(handle->not_ready || handle->in_queue) {
      return;
    }

    {
      std::lock_guard l(handle->ready_mutex);
      handle->idle = !handle->has_ready_entities();
      if(handle->idle) {
        return;
      }
    }

    ready_callback_groups.push_back(handle);
    handle->in_queue = true;
  }

  /**
   * Must be called under lock of ready_callback_groups_mutex. As the callback group may be
   * deleted by another worker as soon as the lock is released, releasing the callback group
   * and adding it to the queue again must happen under the same lock.
   */
  void mark_as_executed_intern(CallbackGroupHandle *handle)
  {
    handle->nr_executing--;
    handle->not_ready = false;
    enqueue_if_executable(handle);
  }

  /**
   * Returns the blocked worker that shall be woken up, or nullptr if no worker is blocked,
   * or if a worker is already on its way to get_next_ready_entity(). The flag is only set
   * if a worker is returned, otherwise no one would ever clear it.
   *
   * Must be called under lock of ready_callback_groups_mutex. The caller
   * must call unblock() on the returned worker after releasing the lock.
   */
  Worker * pop_worker_to_unblock()
  {
    if(worker_checking_for_work) {
      return nullptr;
    }
    Worker * worker = worker_queue.pop_blocked_worker_thread();
    if(worker != nullptr) {
      worker_checking_for_work = true;
    }
    return worker;
  }

  /**
   * Returns true if the worker was enqueued and shall block.
   * Returns false if there is work pending or cancel_requested is set.
   */
  bool prepare_and_enqueue_worker(Worker * worker, const std::atomic_bool & cancel_requested)
  {
    worker->prepare_block();
    std::lock_guard l(ready_callback_groups_mutex);
    if(has_executable_management_event() || !ready_callback_groups.empty()) {
      return false;
    }
    // Must be checked under the lock. Either release_all_worker_threads
    // finds us in the queue, or we see the flag that was set before.
    if(cancel_requested) {
      return false;
    }
    worker_queue.push_blocked_worker_thread(worker);
    return true;
  }

  std::mutex ready_callback_groups_mutex;
  std::deque<CallbackGroupHandle *> ready_callback_groups;

  // Management events that do not belong to a CallbackGroupHandle.
  // Protected by ready_callback_groups_mutex.
  std::deque<ManagementEvent> management_events;

  // Callback groups with a management event that shall be executed.
  // Protected by ready_callback_groups_mutex.
  std::deque<CallbackGroupHandle *> ready_management_groups;

  bool worker_checking_for_work = false;

  std::vector<Worker> all_workers;

  // The workers that are currently blocked.
  // Protected by ready_callback_groups_mutex.
  WorkerQueue worker_queue;

  std::list<std::unique_ptr<CallbackGroupHandle>> callback_groups;
};
}  // namespace cbg_executor
}  // namespace executors
}  // namespace rclcpp
