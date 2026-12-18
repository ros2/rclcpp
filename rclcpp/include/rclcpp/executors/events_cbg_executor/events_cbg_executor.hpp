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

#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "rclcpp/executor.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp/visibility_control.hpp"

namespace rclcpp
{
namespace executors
{

namespace cbg_executor
{
class TimerManager;
struct RegisteredEntityCache;
class CBGScheduler;
struct GlobalWeakExecutableCache;
struct FinalizeCallbackGroupEvent;
struct FinalizeNodeEvent;
struct SynchronizeNodeEvent;
struct NodeRemoval;
}  // namespace cbg_executor

class EventsCBGExecutor : public rclcpp::Executor
{
public:
  RCLCPP_SMART_PTR_DEFINITIONS(EventsCBGExecutor)

  /**
   * For the yield_before_execute option, when true std::this_thread::yield()
   * will be called after acquiring work (as an AnyExecutable) and
   * releasing the spinning lock, but before executing the work.
   * This is useful for reproducing some bugs related to taking work more than
   * once.
   *
   * \param options common options for all executors
   * \param number_of_threads number of threads to have in the thread pool,
   *   the default 0 will use the number of cpu cores found (minimum of 2)
   * \param timeout maximum time to wait
   */
  RCLCPP_PUBLIC
  explicit EventsCBGExecutor(
    const rclcpp::ExecutorOptions & options = rclcpp::ExecutorOptions(),
    size_t number_of_threads = 0,
    std::chrono::nanoseconds timeout = std::chrono::nanoseconds(-1));

  RCLCPP_PUBLIC
  virtual ~EventsCBGExecutor();

  RCLCPP_PUBLIC
  void
  add_callback_group(
    const rclcpp::CallbackGroup::SharedPtr & group_ptr,
    const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr,
    bool notify = true) override;

  RCLCPP_PUBLIC
  std::vector<rclcpp::CallbackGroup::WeakPtr>
  get_all_callback_groups() override;

  RCLCPP_PUBLIC
  std::vector<rclcpp::CallbackGroup::WeakPtr>
  get_manually_added_callback_groups() override;

  RCLCPP_PUBLIC
  std::vector<rclcpp::CallbackGroup::WeakPtr>
  get_automatically_added_callback_groups_from_nodes() override;

  RCLCPP_PUBLIC
  void
  remove_callback_group(
    const rclcpp::CallbackGroup::SharedPtr & group_ptr,
    bool notify = true) override;

  /// Request to add a callback group to the executor, without waiting for it.
  /**
   * The callback group is added by one of the threads spinning this executor. If the executor
   * is not spinning, it is added directly by the calling thread.
   *
   * Until the returned future is ready, the callback group can not be removed again.
   *
   * \warning Never wait for the returned future inside of a callback executed by this executor.
   *   This can deadlock, as the waiting thread may be the only one that could add the callback
   *   group. Use add_callback_group_blocking() in this case.
   *
   * \param[in] group_ptr the callback group to add
   * \return A future that gets ready after the callback group was added. It contains a
   *   std::future_error (broken promise), if the executor was shut down before.
   * \throws std::runtime_error if the callback group is already associated with an executor.
   *   This is also the case, as long as it is still being added or removed.
   */
  RCLCPP_PUBLIC
  std::shared_future<void>
  add_callback_group_async(const rclcpp::CallbackGroup::SharedPtr & group_ptr);

  /// Add a callback group to the executor, and wait until this is done.
  /**
   * May be called from any thread, and also if the executor is not spinning. The
   * calling thread helps to process pending add and remove requests of this executor.
   *
   * In contrast to remove_callback_group_blocking(), this does not wait for any
   * callback, and may therefore be called inside of a callback.
   *
   * \param[in] group_ptr the callback group to add
   * \throws std::runtime_error see add_callback_group_async()
   * \throws std::future_error if the executor was shut down
   */
  RCLCPP_PUBLIC
  void
  add_callback_group_blocking(const rclcpp::CallbackGroup::SharedPtr & group_ptr);

  /// Request to remove a callback group from the executor, without waiting for it.
  /**
   * The callback group is removed by one of the threads spinning this executor, as soon as none
   * of its callbacks is executing any more. If the executor is not spinning, it is removed directly
   * by the calling thread. Callbacks of the group may still be executed, until the returned future
   * is ready.
   *
   * The callback group stays associated with this executor until the returned future is ready.
   * Before that, it can neither be added to this, nor to any other executor.
   *
   * It is safe to call this function inside of a callback of the callback group that shall be
   * removed. The callback group is removed after the callback returned.
   *
   * \warning Waiting for the returned future can deadlock:
   *   - Never wait for it inside of a callback executed by this executor. If the callback
   *     belongs to the callback group that shall be removed, this is always a deadlock, as
   *     the removal waits for the callback, and the callback for the removal.
   *   - Never wait for it while holding a mutex, that is needed by a callback of the group.
   *
   * \param[in] group_ptr the callback group to remove
   * \return A future that gets ready after the callback group was removed. From there on, none of
   *   its callbacks is executing, or will be executed by this executor. It contains a
   *   std::future_error (broken promise), if the executor was destroyed before.
   * \throws std::runtime_error if the callback group was not added to this
   *   executor, or if it is still being added or removed.
   */
  RCLCPP_PUBLIC
  std::shared_future<void>
  remove_callback_group_async(const rclcpp::CallbackGroup::SharedPtr & group_ptr);

  /// Remove a callback group from the executor, and wait until this is done.
  /**
   * After this function returned, none of the callbacks of the
   * group is executing, or will be executed by this executor.
   *
   * May also be called if the executor is not spinning. The calling thread
   * helps to process pending add and remove requests of this executor.
   *
   * \warning This function waits for executing callbacks of the group, and can deadlock:
   *   - Never call it inside of a callback that belongs to the callback group that shall be
   *     removed. This is always a deadlock, as the callback would wait for its own end.
   *   - Be careful inside of callbacks of other callback groups. If two callbacks remove the
   *     callback group of each other, both of them wait forever.
   *   - Never call it while holding a mutex, that is needed by a callback of the group.
   *   - Never call it in a thread a callback of the group is waiting for, e.g. by joining it.
   *   Use remove_callback_group_async() without waiting for the future in these cases.
   *
   * \param[in] group_ptr the callback group to remove
   * \throws std::runtime_error see remove_callback_group_async()
   */
  RCLCPP_PUBLIC
  void
  remove_callback_group_blocking(const rclcpp::CallbackGroup::SharedPtr & group_ptr);

  RCLCPP_PUBLIC
  void
  add_node(
    const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr,
    bool notify = true) override;

  /// Convenience function which takes Node and forwards NodeBaseInterface.
  /**
   * \see rclcpp::Executor::add_node
   */
  RCLCPP_PUBLIC
  void
  add_node(const std::shared_ptr<rclcpp::Node> & node_ptr, bool notify = true) override;

  RCLCPP_PUBLIC
  void
  remove_node(
    const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr,
    bool notify = true) override;

  /// Convenience function which takes Node and forwards NodeBaseInterface.
  /**
   * \see rclcpp::Executor::remove_node
   */
  RCLCPP_PUBLIC
  void
  remove_node(const std::shared_ptr<rclcpp::Node> & node_ptr, bool notify = true) override;

  /// Request to add a node to the executor, without waiting for it.
  /**
   * Adds all callback groups of the node, that shall be added automatically. This is done by one
   * of the threads spinning this executor. If the executor is not spinning, they are added
   * directly by the calling thread.
   *
   * Until the returned future is ready, the node can not be removed again.
   *
   * \warning Never wait for the returned future inside of a callback executed by this executor.
   *   This can deadlock, as the waiting thread may be the only one that could add the node.
   *   Use add_node_blocking() in this case.
   *
   * \param[in] node_ptr the node to add
   * \return A future that gets ready after all callback groups were added. It contains a
   *   std::future_error (broken promise), if the executor was shut down before.
   * \throws std::runtime_error if the node is already associated with an executor.
   *   This is also the case, as long as it is still being added or removed.
   */
  RCLCPP_PUBLIC
  std::shared_future<void>
  add_node_async(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr);

  /// Convenience function which takes Node and forwards NodeBaseInterface.
  /**
   * \see add_node_async
   */
  RCLCPP_PUBLIC
  std::shared_future<void>
  add_node_async(const std::shared_ptr<rclcpp::Node> & node_ptr);

  /// Add a node to the executor, and wait until this is done.
  /**
   * May be called from any thread, and also if the executor is not spinning. The
   * calling thread helps to process pending add and remove requests of this executor.
   *
   * In contrast to remove_node_blocking(), this does not wait for any
   * callback, and may therefore be called inside of a callback.
   *
   * \param[in] node_ptr the node to add
   * \throws std::runtime_error see add_node_async()
   * \throws std::future_error if the executor was shut down
   */
  RCLCPP_PUBLIC
  void
  add_node_blocking(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr);

  /// Convenience function which takes Node and forwards NodeBaseInterface.
  /**
   * \see add_node_blocking
   */
  RCLCPP_PUBLIC
  void
  add_node_blocking(const std::shared_ptr<rclcpp::Node> & node_ptr);

  /// Request to remove a node from the executor, without waiting for it.
  /**
   * Removes all callback groups that were added automatically with the node. Every callback
   * group is removed as soon as none of its callbacks is executing any more. This is done by the
   * threads spinning this executor. If the executor is not spinning, they are removed directly
   * by the calling thread. Callbacks of the node may still be executed, until the returned
   * future is ready.
   *
   * Callback groups of the node that were added manually are not removed.
   *
   * The node stays associated with this executor until the returned future is ready.
   * Before that, it can neither be added to this, nor to any other executor.
   *
   * It is safe to call this function inside of a callback of the node that shall be removed.
   * The callback group of the callback is removed after the callback returned.
   *
   * \warning Waiting for the returned future can deadlock:
   *   - Never wait for it inside of a callback executed by this executor. If the callback
   *     belongs to the node that shall be removed, this is always a deadlock, as the
   *     removal waits for the callback, and the callback for the removal.
   *   - Never wait for it while holding a mutex, that is needed by a callback of the node.
   *
   * \param[in] node_ptr the node to remove
   * \return A future that gets ready after all callback groups were removed. From there on, none of
   *   their callbacks is executing, or will be executed by this executor. It contains a
   *   std::future_error (broken promise), if the executor was destroyed before.
   * \throws std::runtime_error if the node was not added to this
   *   executor, or if it is still being added or removed.
   */
  RCLCPP_PUBLIC
  std::shared_future<void>
  remove_node_async(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr);

  /// Convenience function which takes Node and forwards NodeBaseInterface.
  /**
   * \see remove_node_async
   */
  RCLCPP_PUBLIC
  std::shared_future<void>
  remove_node_async(const std::shared_ptr<rclcpp::Node> & node_ptr);

  /// Remove a node from the executor, and wait until this is done.
  /**
   * After this function returned, none of the callbacks of the node is executing, or will be
   * executed by this executor. Callback groups that were added manually are not removed.
   *
   * May also be called if the executor is not spinning. The calling thread
   * helps to process pending add and remove requests of this executor.
   *
   * \warning This function waits for executing callbacks of the node, and can deadlock:
   *   - Never call it inside of a callback of the node that shall be removed, e.g. in one of its
   *     timers or services. This is always a deadlock, as the callback would wait for its own end.
   *   - Be careful inside of callbacks of other nodes. If two callbacks remove
   *     the node of each other, both of them wait forever.
   *   - Never call it while holding a mutex, that is needed by a callback of the node.
   *   - Never call it in a thread a callback of the node is waiting for, e.g. by joining it.
   *   Use remove_node_async() without waiting for the future in these cases.
   *
   * \param[in] node_ptr the node to remove
   * \throws std::runtime_error see remove_node_async()
   */
  RCLCPP_PUBLIC
  void
  remove_node_blocking(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr);

  /// Convenience function which takes Node and forwards NodeBaseInterface.
  /**
   * \see remove_node_blocking
   */
  RCLCPP_PUBLIC
  void
  remove_node_blocking(const std::shared_ptr<rclcpp::Node> & node_ptr);

  // add a callback group to the executor, not bound to any node
  void add_callback_group_only(const rclcpp::CallbackGroup::SharedPtr & group_ptr);

  /**
   * \sa rclcpp::Executor:spin() for more details
   * \throws std::runtime_error when spin() called while already spinning
   */
  RCLCPP_PUBLIC
  void
  spin() override;

  /**
   * \sa rclcpp::Executor:spin() for more details
   * \throws std::runtime_error when spin() called while already spinning
   * @param exception_handler will be called for every exception in the processing threads
   *
   * The exception_handler can be called from multiple threads at the same time.
   * The exception_handler shall rethrow the exception it if wants to terminate the program.
   */
  RCLCPP_PUBLIC
  void
  spin(const std::function<void(const std::exception &)> & exception_handler);

  RCLCPP_PUBLIC
  void
  spin_once(std::chrono::nanoseconds timeout = std::chrono::nanoseconds(-1)) override;

  RCLCPP_PUBLIC
  void
  spin_some(std::chrono::nanoseconds max_duration = std::chrono::nanoseconds(0)) override;

  /**
   * @return true if work was available and executed
   */
  RCLCPP_PUBLIC
  bool collect_and_execute_ready_events(
    std::chrono::nanoseconds max_duration,
    bool recollect_if_no_work_available);

  RCLCPP_PUBLIC
  void
  spin_all(std::chrono::nanoseconds max_duration) override;

  /// Cancel any running spin* function, causing it to return.
  /**
   * This function can be called asynchonously from any thread.
   * \throws std::runtime_error if there is an issue triggering the guard condition
   */
  RCLCPP_PUBLIC
  void
  cancel() override;

  RCLCPP_PUBLIC
  size_t
  get_number_of_threads() const;

  bool
  is_spinning()
  {
    return spinning;
  }

  template<typename FutureT, typename TimeRepT = int64_t, typename TimeT = std::milli>
  FutureReturnCode
  spin_until_future_complete(
    const FutureT & future,
    std::chrono::duration<TimeRepT, TimeT> timeout = std::chrono::duration<TimeRepT, TimeT>(-1))
  {
    // TODO(wjwwood): does not work recursively; can't call spin_node_until_future_complete
    // inside a callback executed by an executor.

    // Check the future before entering the while loop.
    // If the future is already complete, don't try to spin.
    std::future_status status = future.wait_for(std::chrono::seconds(0));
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
    RCPPUTILS_SCOPE_EXIT(this->stop_spinning(); );
    if (cancel_requested_.load()) {
      return FutureReturnCode::INTERRUPTED;
    }
    while (rclcpp::ok(this->context_) && !cancel_requested_.load()) {
      // Do one item of work.
      spin_once_internal(timeout_left);

      // Check if the future is set, return SUCCESS if it is.
      status = future.wait_for(std::chrono::seconds(0));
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

  /// We need these function to be public, as we use them in the callback_group_scheduler
  using rclcpp::Executor::execute_subscription;
  using rclcpp::Executor::execute_timer;
  using rclcpp::Executor::execute_service;
  using rclcpp::Executor::execute_client;

protected:
  RCLCPP_PUBLIC
  void
  run(size_t this_thread_number, bool block_initially);

  RCLCPP_PUBLIC
  void
  run(
    size_t this_thread_number,
    const std::function<void(const std::exception &)> & exception_handler);

  /**
   * Te be called in termination case. E.g. destructor of shutdown callback.
   * Stops the scheduler and cleans up the internal data structures.
   */
  RCLCPP_PUBLIC
  void shutdown();

  std::unique_ptr<cbg_executor::CBGScheduler> scheduler;

  struct CallbackGroupData
  {
    enum class Origin
    {
      Node,
      ManualAdded,
    };

    CallbackGroup::WeakPtr callback_group;

    std::unique_ptr<cbg_executor::RegisteredEntityCache> registered_entities;

    Origin origin;

    // The node that added the callback group. Empty, if it was added manually.
    node_interfaces::NodeBaseInterface::WeakPtr node;
  };

  /// State of a manually added callback group or node
  enum class AssociationState
  {
    // The async add function was called, but the event was not executed yet
    Adding,
    Added,
    // The async remove function was called, but not all callback groups were deleted yet
    Removing,
  };

  /// A manually added callback group
  struct AddedCallbackGroup
  {
    CallbackGroup::WeakPtr callback_group;

    AssociationState state;
  };

  struct NodeData
  {
    node_interfaces::NodeBaseInterface::WeakPtr node;

    // Triggered if a callback group or entity was added to the node. Stored
    // separately, as it can not be accessed any more if the node was destroyed.
    rclcpp::GuardCondition::SharedPtr notify_guard_condition;

    AssociationState state;

    // True if a SynchronizeNodeEvent is queued or waits for its turn.
    // Shared with the callback of the guard condition and with the event.
    std::shared_ptr<std::atomic_bool> sync_pending;
  };

  void set_callbacks(CallbackGroupData & cgd);

  /**
   * This function will execute all available executables,
   * that were ready, before this function was called.
   *
   * @param management_events_executed will be set to true, if management events were
   *                                   executed, and there may be new entities
   */
  bool execute_previous_ready_executables_until(
    const std::chrono::time_point<std::chrono::steady_clock> & stop_time,
    bool & management_events_executed);

  void unregister_event_callbacks(const rclcpp::CallbackGroup::SharedPtr & cbg) const;

private:
  void remove_all_nodes_and_callback_groups();

  /**
   * Executes all pending management events of the scheduler.
   */
  void execute_management_events();

  /**
   * Must be called after a management event was queued by a thread that does not spin this
   * executor. If nobody is spinning, the event would not be executed before the next spin.
   */
  void execute_management_events_if_not_spinning();

  /**
   * Must be called at the end of every spin function. Clears the spinning
   * state, and executes the management events the workers left behind.
   */
  RCLCPP_PUBLIC
  void stop_spinning();

  /**
   * Queues a management event, that adds the given callback group.
   *
   * @return A future that gets ready after the callback group was added. It contains a
   *         std::future_error (broken promise), if the executor was shut down before.
   */
  std::shared_future<void> queue_add_callback_group_event(
    const rclcpp::CallbackGroup::SharedPtr & callback_group);

  /**
   * Queues a management event, that adds all callback groups of the given node.
   *
   * @return A future that gets ready after all callback groups were added. It contains a
   *         std::future_error (broken promise), if the executor was shut down before.
   */
  std::shared_future<void> queue_add_node_event(
    const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node);

  /**
   * Queues a management event, that finalizes the given callback group. It will be
   * deleted as soon as nothing of the callback group is executing any more.
   *
   * @return A future that gets ready after the callback group was deleted. It contains a
   *         std::future_error (broken promise), if the deletion was already requested
   *         before, or if the executor was shut down.
   */
  std::shared_future<void> queue_finalize_callback_group_event(
    const rclcpp::CallbackGroup::SharedPtr & callback_group);

  /**
   * Queues a management event, that removes all callback groups that were added by the node.
   *
   * @return A future that gets ready after all callback groups were deleted. It contains
   *         a std::future_error (broken promise), if the executor was destroyed before.
   */
  std::shared_future<void> queue_finalize_node_event(
    const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node);

  /**
   * Adds a single callback group.
   *
   * @return true if the callback group is part of the executor afterwards
   */
  bool handle_add_callback_group_event(
    const rclcpp::CallbackGroup::SharedPtr & callback_group);

  /**
   * Adds all callback groups of the node, that shall be added automatically,
   * while holding the callback_groups_mutex.
   *
   * @return true if the callback groups are part of the executor afterwards
   */
  bool handle_add_node_event(
    const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node);

  /**
   * Adds callback groups that were created after the node was added.
   */
  void handle_synchronize_node_event(const cbg_executor::SynchronizeNodeEvent & event);

  /**
   * Creates all callback groups of the node that shall be added automatically,
   * and are not known yet. Must be called while holding the callback_groups_mutex.
   */
  void create_callback_groups_of_node(
    const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node);

  /**
   * Removes nodes that were destroyed without removing them from the executor, and queues the
   * deletion of their callback groups. Must be called while holding the callback_groups_mutex.
   */
  void remove_destroyed_nodes();

  /**
   * Queues the deletion at the handle of the callback group. It
   * will be executed, as soon as the callback group is idle.
   */
  void handle_finalize_callback_group_event(cbg_executor::FinalizeCallbackGroupEvent event);

  /**
   * Unregisters the guard condition of the node, and queues
   * the deletion of all callback groups that were added by it.
   */
  void handle_finalize_node_event(cbg_executor::FinalizeNodeEvent event);

  /**
   * Must be called after the last callback group of the node was deleted.
   */
  void finish_node_removal(cbg_executor::NodeRemoval & removal);

  bool is_manually_added(const rclcpp::CallbackGroup::WeakPtr & callback_group);

  /**
   * Registers new entities of the callback group, and unregisters removed ones. If the
   * callback group was destroyed, its handle is deleted. Must only be called if nothing
   * of the callback group is executing.
   *
   * This and the following functions are templates, as the nested
   * type CBGScheduler::CallbackGroupHandle can not be forward declared.
   *
   * @return true if the handle was deleted
   */
  template<typename CallbackGroupHandleT>
  bool handle_synchronize_group_event(CallbackGroupHandleT & handle);

  /**
   * Deletes the callback group, and clears its association with this executor.
   * Must only be called if nothing of the callback group is executing.
   *
   * @param callback_group may be empty, if the callback group was already destroyed
   */
  template<typename CallbackGroupHandleT>
  void handle_delete_callback_group_event(
    CallbackGroupHandleT & handle, const rclcpp::CallbackGroup::SharedPtr & callback_group);

  /**
   * Unregisters all entities of the callback group and deletes the handle.
   * Must only be called if nothing of the callback group is executing,
   * and while holding the callback_groups_mutex.
   */
  template<typename CallbackGroupHandleT>
  void delete_callback_group_data(CallbackGroupHandleT & handle);

  /**
   * Creates the callback group handle, and registers all entities of the callback
   * group. Does nothing if the callback group was already added.
   * Must be called while holding the callback_groups_mutex.
   *
   * @param node the node that adds the callback group, empty if it is added manually
   */
  void create_callback_group_data(
    const rclcpp::CallbackGroup::SharedPtr & callback_group, CallbackGroupData::Origin origin,
    const node_interfaces::NodeBaseInterface::WeakPtr & node);

  /**
   * Removes the callback group from added_callback_groups, and clears the association with this
   * executor. Afterwards it may be added to any executor again.
   */
  void release_added_callback_group(const rclcpp::CallbackGroup::SharedPtr & callback_group);

  /**
   * Removes the node from added_nodes, and clears the association with this
   * executor. Afterwards it may be added to any executor again.
   */
  void release_added_node(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node);

  RCLCPP_PUBLIC
  void spin_once_internal(std::chrono::nanoseconds timeout);

  RCLCPP_DISABLE_COPY(EventsCBGExecutor)

  std::mutex added_callback_groups_mutex_;
  std::vector<AddedCallbackGroup> added_callback_groups;

  std::mutex added_nodes_mutex_;
  std::vector<NodeData> added_nodes;

  std::mutex callback_groups_mutex;

  std::vector<CallbackGroupData> callback_groups;

  size_t number_of_threads_;

  std::chrono::nanoseconds next_exec_timeout_;

  /// Spinning state, used to prevent multi threaded calls to spin.
  /**
   * This flag is only set and cleared by the spin functions themselves, so it
   * stays true until a spin actually returns, even after cancel() was called.
   * Cancellation is signaled via cancel_requested_ (inherited from Executor).
   */
  std::atomic_bool spinning;

  /// set if we are shutting down.
  bool in_shutdown = false;

  /// Guard condition for signaling the rmw layer to wake up for special events.
  std::shared_ptr<rclcpp::GuardCondition> interrupt_guard_condition_;

  /// Guard condition for signaling the rmw layer to wake up for system shutdown.
  std::shared_ptr<rclcpp::GuardCondition> shutdown_guard_condition_;

  /// shutdown callback handle registered to Context
  rclcpp::OnShutdownCallbackHandle shutdown_callback_handle_;

  /// The context associated with this executor.
  std::shared_ptr<rclcpp::Context> context_;

  std::unique_ptr<cbg_executor::TimerManager> timer_manager;

  /// Stores the executables for the internal guard conditions
  /// e.g. interrupt_guard_condition_ and shutdown_guard_condition_
  std::unique_ptr<cbg_executor::GlobalWeakExecutableCache> global_executable_cache;
};

}  // namespace executors
}  // namespace rclcpp
