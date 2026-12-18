Servers and clients in depth
============================

This page goes through the parts of an action server and client.
It uses the server and client from ``ros2/examples`` shown in :doc:`getting_started`, and short snippets for the
parts they don't cover.
Each command runs in its own terminal.

.. contents:: On this page
   :local:

The life of a goal
------------------

Every goal goes through these states.
The server moves it from one state to the next by calling the methods of its
``rclcpp_action::ServerGoalHandle``:

.. image:: images/goal_states.png
   :alt: ACCEPTED goes to EXECUTING with execute() or to CANCELING when a cancel request is accepted.
         EXECUTING goes to CANCELING, SUCCEEDED with succeed() or ABORTED with abort().
         CANCELING goes to CANCELED with canceled(), SUCCEEDED or ABORTED.

* SUCCEEDED, ABORTED and CANCELED are final: the goal can't change any more.
* A goal in CANCELING can still finish as SUCCEEDED or ABORTED.
  A cancel request is a request, not an order.
* The client sees the state with ``ClientGoalHandle::get_status()``, which returns the
  ``action_msgs::msg::GoalStatus`` value: 1 ACCEPTED, 2 EXECUTING, 3 CANCELING, 4 SUCCEEDED, 5 CANCELED, 6 ABORTED.

The server publishes every state change on the ``<action>/_action/status`` topic.
That topic is ``TRANSIENT_LOCAL`` with a depth of 1, so a client that starts later still gets the current
list of goals:

.. code-block:: console

   $ ros2 topic info -v /fibonacci/_action/status | grep -E "Durability|Reliability|Depth|History"
     Reliability: RELIABLE
     History (Depth): KEEP_LAST (1)
     Durability: TRANSIENT_LOCAL

Accepting and rejecting goals
-----------------------------

``handle_goal`` gets the goal ID and the goal, and returns a ``rclcpp_action::GoalResponse``:

* ``REJECT``: the goal is not accepted; the client's future is set to ``nullptr``.
* ``ACCEPT_AND_EXECUTE``: the goal is accepted and goes to EXECUTING right away.
* ``ACCEPT_AND_DEFER``: the goal is accepted but stays in ACCEPTED.
  Call ``goal_handle->execute()`` later, for example when the goals before it are done.

The example server rejects orders over 9000:

.. code-block:: cpp

   rclcpp_action::GoalResponse handle_goal(
     const rclcpp_action::GoalUUID & uuid,
     std::shared_ptr<const Fibonacci::Goal> goal)
   {
     RCLCPP_INFO(this->get_logger(), "Received goal request with order %d", goal->order);
     (void)uuid;
     // Let's reject sequences that are over 9000
     if (goal->order > 9000) {
       return rclcpp_action::GoalResponse::REJECT;
     }
     return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
   }

With the server running, send a goal it rejects:

.. code-block:: console

   $ ros2 run examples_rclcpp_minimal_action_server action_server_member_functions
   $ ros2 action send_goal /fibonacci example_interfaces/action/Fibonacci '{order: 10000}'
   Waiting for an action server to become available...
   Sending goal:
        order: 10000

   Goal was rejected.

``rclcpp_action::to_string()`` turns the goal ID into text, for example to log it.

Don't block the executor
------------------------

``handle_goal``, ``handle_cancel`` and ``handle_accepted`` are called by the executor that spins the node.
While one of them runs, that executor can't serve anything else of the node:
no new goals, no cancel requests, no result requests.

That's why the example server runs each goal in its own thread, as shown in :doc:`getting_started`.
If ``handle_accepted`` ran the goal itself:

.. code-block:: cpp

   void handle_accepted(const std::shared_ptr<GoalHandleFibonacci> goal_handle)
   {
     execute(goal_handle);  // Don't do this: the executor is blocked until the goal is done.
   }

a cancel request would wait until the goal is over: ``handle_cancel`` would never run, and the goal would
succeed even though the client asked to cancel it.

A thread per goal is the simplest option.
Other ways to keep the executor free are a ``rclcpp::executors::MultiThreadedExecutor`` with the server in a
reentrant callback group, or doing the work in small steps from a timer.

Feedback
--------

``publish_feedback()`` sends a feedback message for one goal.
It can be called from any thread, as the example does from the goal's thread:

.. code-block:: cpp

   // Update sequence
   sequence.push_back(sequence[i] + sequence[i - 1]);
   // Publish feedback
   goal_handle->publish_feedback(feedback);

On the client, the feedback arrives in ``SendGoalOptions::feedback_callback`` with the goal handle it belongs
to.

Feedback is a topic, so it can be lost.
In particular, feedback published right after the goal is accepted can reach the client before the client
knows about the goal, and is then dropped.
Don't rely on every feedback message arriving; send what the client needs in the result.

Ending a goal
-------------

The server ends a goal with one of these ``ServerGoalHandle`` methods, each with a result message:

* ``succeed(result)``: SUCCEEDED.
* ``abort(result)``: ABORTED, the server couldn't finish the goal.
* ``canceled(result)``: CANCELED, only after a cancel request was accepted (the goal is in CANCELING).

The client gets the result in ``SendGoalOptions::result_callback`` as a ``WrappedResult``, whose ``code`` is a
``rclcpp_action::ResultCode``:

.. code-block:: cpp

   void result_callback(const GoalHandleFibonacci::WrappedResult & result)
   {
     this->goal_done_ = true;
     switch (result.code) {
       case rclcpp_action::ResultCode::SUCCEEDED:
         break;
       case rclcpp_action::ResultCode::ABORTED:
         RCLCPP_ERROR(this->get_logger(), "Goal was aborted");
         return;
       case rclcpp_action::ResultCode::CANCELED:
         RCLCPP_ERROR(this->get_logger(), "Goal was canceled");
         return;
       default:
         RCLCPP_ERROR(this->get_logger(), "Unknown result code");
         return;
     }
     // ... log the result
   }

``result.result`` is the result message the server passed to ``succeed()``, ``abort()`` or ``canceled()``.

Canceling goals
---------------

On the server, ``handle_cancel`` returns ``CancelResponse::ACCEPT`` or ``CancelResponse::REJECT``.
Accepting only moves the goal to CANCELING; the code running the goal has to notice it with
``is_canceling()`` and call ``canceled()``:

.. code-block:: cpp

   // Check if there is a cancel request
   if (goal_handle->is_canceling()) {
     result->sequence = sequence;
     goal_handle->canceled(result);
     RCLCPP_INFO(this->get_logger(), "Goal Canceled");
     return;
   }

On the client there are three calls, each returning a future to the ``action_msgs::srv::CancelGoal``
response:

* ``async_cancel_goal(goal_handle)``: one goal.
* ``async_cancel_all_goals()``: every goal of the action, including goals sent by other clients.
* ``async_cancel_goals_before(stamp)``: every goal accepted at or before a time.
  ``ClientGoalHandle::get_goal_stamp()`` gives the time the server accepted a goal, so
  ``async_cancel_goals_before(goal_handle->get_goal_stamp())`` cancels that goal and every older one.

The response's ``goals_canceling`` lists the goals whose cancel request the server accepted.

Several goals with futures
--------------------------

Callbacks are not the only way to use a client.
Every ``async_*`` call returns a ``std::shared_future`` that you can wait on with
``rclcpp::spin_until_future_complete()``, with a timeout.
This program sends three goals, waits until the first one is done and cancels the rest.
To try it, build it in a package of your own, set up as in :ref:`own-package` (``my_package`` below):

.. code-block:: cpp

   #include <chrono>
   #include <memory>
   #include <vector>

   #include "example_interfaces/action/fibonacci.hpp"
   #include "rclcpp/rclcpp.hpp"
   #include "rclcpp_action/rclcpp_action.hpp"

   using namespace std::chrono_literals;
   using Fibonacci = example_interfaces::action::Fibonacci;
   using GoalHandle = rclcpp_action::ClientGoalHandle<Fibonacci>;

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     auto node = rclcpp::Node::make_shared("multi_goal_client");
     auto client = rclcpp_action::create_client<Fibonacci>(node, "fibonacci");
     if (!client->wait_for_action_server(5s)) {
       RCLCPP_ERROR(node->get_logger(), "The action server is not available");
       return 1;
     }

     // Send the goals. Each future is set when the server accepts or rejects the goal.
     std::vector<GoalHandle::SharedPtr> goal_handles;
     for (const int order : {3, 20, 30}) {
       Fibonacci::Goal goal;
       goal.order = order;
       auto goal_future = client->async_send_goal(goal);
       if (rclcpp::spin_until_future_complete(node, goal_future, 5s) !=
         rclcpp::FutureReturnCode::SUCCESS)
       {
         RCLCPP_ERROR(node->get_logger(), "No answer for the goal with order %d", order);
         return 1;
       }
       auto goal_handle = goal_future.get();
       RCLCPP_INFO(
         node->get_logger(), "Goal %s (order %d) accepted, status %d",
         rclcpp_action::to_string(goal_handle->get_goal_id()).c_str(), order,
         goal_handle->get_status());
       goal_handles.push_back(goal_handle);
     }

     // Ask for the results, wait until the first goal is done, then cancel every goal
     // that is still running.
     std::vector<std::shared_future<GoalHandle::WrappedResult>> result_futures;
     for (const auto & goal_handle : goal_handles) {
       result_futures.push_back(client->async_get_result(goal_handle));
     }
     rclcpp::spin_until_future_complete(node, result_futures[0], 10s);

     auto cancel_future = client->async_cancel_all_goals();
     rclcpp::spin_until_future_complete(node, cancel_future, 5s);
     RCLCPP_INFO(
       node->get_logger(), "Cancel request: %zu goals are canceling",
       cancel_future.get()->goals_canceling.size());

     for (size_t i = 0; i < result_futures.size(); ++i) {
       rclcpp::spin_until_future_complete(node, result_futures[i], 10s);
       const auto result = result_futures[i].get();
       RCLCPP_INFO(
         node->get_logger(), "Goal %zu: result code %d, %zu numbers, status %d", i,
         static_cast<int>(result.code), result.result->sequence.size(),
         goal_handles[i]->get_status());
     }

     rclcpp::shutdown();
     return 0;
   }

Against the example server, which computes one number per second:

.. code-block:: console

   $ ros2 run examples_rclcpp_minimal_action_server action_server_member_functions
   $ ros2 run my_package multi_goal_client
   [INFO] [multi_goal_client]: Goal 16f68cc4-8611-4292-ca8c-ad06a25b9743 (order 3) accepted, status 1
   [INFO] [multi_goal_client]: Goal 38e35798-f2e5-63e2-2a64-beaf2b96ca52 (order 20) accepted, status 1
   [INFO] [multi_goal_client]: Goal 57bffab6-1861-4620-79c5-3244a469b3e2 (order 30) accepted, status 1
   [INFO] [multi_goal_client]: Cancel request: 2 goals are canceling
   [INFO] [multi_goal_client]: Goal 0: result code 4, 4 numbers, status 4
   [INFO] [multi_goal_client]: Goal 1: result code 5, 5 numbers, status 5
   [INFO] [multi_goal_client]: Goal 2: result code 5, 4 numbers, status 5

Status 1 is ACCEPTED; result code and status 4 is SUCCEEDED and 5 is CANCELED.
The server runs the three goals at the same time, one thread each.

The first goal was already done when the cancel request arrived, so only two goals were canceling.
If a goal is still running, a cancel request can be accepted and the goal can still succeed, when the server
finishes it before it checks ``is_canceling()``.

Some notes on the futures:

* ``async_send_goal()`` returns a future to the goal handle, or ``nullptr`` if the goal was rejected.
* ``async_get_result()`` throws ``rclcpp_action::exceptions::UnknownGoalHandleError`` if the goal handle is not
  known to this client.
* ``wait_for_action_server()`` waits until the server's services and topics are ready; it returns ``false`` after
  the timeout.
* ``spin_until_future_complete()`` spins the node until the future is ready.
  Don't call it from a callback of a node that is already spinning.

The generic client
------------------

``rclcpp_action::create_generic_client()`` creates a client for an action type given as a string at run time,
for tools that don't know the type when they are compiled.
Include ``rclcpp_action/create_generic_client.hpp``; it is not part of ``rclcpp_action/rclcpp_action.hpp``.

The goal is passed as a pointer to a message of the right type, with its size.
Feedback and result come as ``const void *`` that you cast to the message type.
This is the main part of a program that sends a goal with ``order`` 5:

.. code-block:: cpp

   auto client = rclcpp_action::create_generic_client(
     node, "fibonacci", "example_interfaces/action/Fibonacci");
   if (!client->wait_for_action_server(5s)) {
     RCLCPP_ERROR(node->get_logger(), "The action server is not available");
     return 1;
   }

   // The goal is passed as a pointer to a message of the right type and its size.
   Fibonacci::Goal goal;
   goal.order = 5;

   rclcpp_action::GenericClient::SendGoalOptions options;
   options.feedback_callback = [&node](
     rclcpp_action::GenericClientGoalHandle::SharedPtr, const void * feedback) {
       const auto * msg = static_cast<const Fibonacci::Feedback *>(feedback);
       RCLCPP_INFO(node->get_logger(), "Feedback: %zu numbers", msg->sequence.size());
     };
   auto goal_future = client->async_send_goal(&goal, sizeof(goal), options);
   rclcpp::spin_until_future_complete(node, goal_future);
   auto goal_handle = goal_future.get();
   if (!goal_handle) {
     RCLCPP_ERROR(node->get_logger(), "Goal was rejected by the server");
     return 1;
   }

   auto result_future = client->async_get_result(goal_handle);
   rclcpp::spin_until_future_complete(node, result_future);
   const auto wrapped = result_future.get();
   const auto * result = static_cast<const Fibonacci::Result *>(wrapped.result);
   RCLCPP_INFO(
     node->get_logger(), "Result code %d, last number %d",
     static_cast<int>(wrapped.code), result->sequence.back());

.. code-block:: console

   $ ros2 run examples_rclcpp_minimal_action_server action_server_member_functions
   $ ros2 run my_package generic_fibonacci_client
   [INFO] [generic_fibonacci_client]: Feedback: 3 numbers
   [INFO] [generic_fibonacci_client]: Feedback: 4 numbers
   [INFO] [generic_fibonacci_client]: Feedback: 5 numbers
   [INFO] [generic_fibonacci_client]: Feedback: 6 numbers
   [INFO] [generic_fibonacci_client]: Result code 4, last number 5

``GenericClientGoalHandle`` has its own ``ResultCode`` and ``WrappedResult``, with the same values as the typed
client.

Introspection
-------------

``configure_introspection()`` on a server or a client publishes the calls to the goal, cancel and result services,
so you can see them with ``ros2 action echo``.
For example:

.. code-block:: cpp

   action_server_->configure_introspection(
     get_clock(), rclcpp::SystemDefaultsQoS(), RCL_SERVICE_INTROSPECTION_CONTENTS);

The Fibonacci server of ``action_tutorials_cpp``, in
`ros2/demos <https://github.com/ros2/demos/tree/rolling/action_tutorials/action_tutorials_cpp>`__, turns it on
with its ``action_server_configure_introspection`` parameter.
Start it and ``ros2 action echo``:

.. code-block:: console

   $ ros2 run action_tutorials_cpp fibonacci_action_server --ros-args -p action_server_configure_introspection:=contents
   $ ros2 action echo /fibonacci example_interfaces/action/Fibonacci -i 'GOAL_SERVICE|RESULT_SERVICE' --flow-style

and send a goal with ``ros2 action send_goal /fibonacci example_interfaces/action/Fibonacci '{order: 3}'``.
The echo shows the request and the response of each service, for example the goal request:

.. code-block:: text

   interface: GOAL_SERVICE
   info:
     event_type: REQUEST_RECEIVED
     stamp:
       sec: 1797635793
       nanosec: 611818557
     client_gid: [1, 15, 220, 42, 246, 144, 212, 70, 0, 0, 0, 0, 0, 0, 19, 4]
     sequence_number: 1
   request: [{goal_id: {uuid: [63, 9, 163, 216, 79, 60, 73, 86, 154, 149, 129, 4, 148, 38, 79, 121]}, goal: {order: 3}}]
   response: []
   ---

``RCL_SERVICE_INTROSPECTION_METADATA`` publishes only the ``info`` part, without the messages.
See `Action introspection
<https://docs.ros.org/en/rolling/ROS-Framework/interfaces/actions/Working-with-actions/Action-Introspection.html>`__
on docs.ros.org for more.
