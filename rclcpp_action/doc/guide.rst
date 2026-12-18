Servers and clients in depth
============================

This page goes through the parts of an action server and client.
It uses the programs of the ``fibonacci_action_cpp`` package from :doc:`getting_started`.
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

The example server rejects orders outside 1-100:

.. literalinclude:: examples/fibonacci_action_cpp/src/fibonacci_server.cpp
   :language: cpp
   :start-at: rclcpp_action::GoalResponse handle_goal(
   :end-before: rclcpp_action::CancelResponse handle_cancel(

Start the server (``period_ms`` makes it faster than the default of 500 ms per number):

.. code-block:: console

   $ ros2 run fibonacci_action_cpp fibonacci_server --ros-args -p period_ms:=100

and send an invalid goal:

.. code-block:: console

   $ ros2 run fibonacci_action_cpp fibonacci_client --ros-args -p order:=0
   [INFO] [fibonacci_client]: Sending goal: order 0
   [ERROR] [fibonacci_client]: Goal was rejected by the server

The server logs:

.. code-block:: text

   [INFO] [fibonacci_server]: Goal request 2063e787-dd0b-2205-2229-27bc259fc25a: order 0
   [WARN] [fibonacci_server]: Rejecting the goal: order must be between 1 and 100

``rclcpp_action::to_string()`` turns the goal ID into the text shown in the log.

Don't block the executor
------------------------

``handle_goal``, ``handle_cancel`` and ``handle_accepted`` are called by the executor that spins the node.
While one of them runs, that executor can't serve anything else of the node:
no new goals, no cancel requests, no result requests.

That's why the example server runs each goal in its own thread:

.. literalinclude:: examples/fibonacci_action_cpp/src/fibonacci_server.cpp
   :language: cpp
   :start-at: void handle_accepted(
   :end-before: void execute(

With ``blocking:=true`` the server runs the goal inside ``handle_accepted`` instead.
Compare what happens when the client cancels the goal 0.35 seconds after sending it.
With the default (a thread per goal):

.. code-block:: console

   $ ros2 run fibonacci_action_cpp fibonacci_server --ros-args -p period_ms:=100
   $ ros2 run fibonacci_action_cpp fibonacci_client --ros-args -p order:=20 -p cancel_after:=0.35
   [INFO] [fibonacci_client]: Sending goal: order 20
   [INFO] [fibonacci_client]: Goal accepted, waiting for the result
   [INFO] [fibonacci_client]: Canceling the goal
   [WARN] [fibonacci_client]: Canceled: 0 1 1 2 3 5

With ``blocking:=true``:

.. code-block:: console

   $ ros2 run fibonacci_action_cpp fibonacci_server --ros-args -p period_ms:=100 -p blocking:=true
   $ ros2 run fibonacci_action_cpp fibonacci_client --ros-args -p order:=20 -p cancel_after:=0.35
   [INFO] [fibonacci_client]: Sending goal: order 20
   [INFO] [fibonacci_client]: Goal accepted, waiting for the result
   [INFO] [fibonacci_client]: Canceling the goal
   [INFO] [fibonacci_client]: Succeeded: 0 1 1 2 3 5 8 13 21 34 55 89 144 233 377 610 987 1597 2584 4181 6765

The server never ran ``handle_cancel``: the cancel request waited until the goal was over.
Its log only has the goal request and ``Goal succeeded``.
(Feedback lines are left out of both outputs.)

A thread per goal is the simplest option.
Other ways to keep the executor free are a ``rclcpp::executors::MultiThreadedExecutor`` with the server in a
reentrant callback group, or doing the work in small steps from a timer.

Feedback
--------

``publish_feedback()`` sends a feedback message for one goal.
It can be called from any thread, as the example does from the goal's thread:

.. literalinclude:: examples/fibonacci_action_cpp/src/fibonacci_server.cpp
   :language: cpp
   :start-at: sequence.push_back(
   :end-at: goal_handle->publish_feedback(feedback);

On the client, the feedback arrives in ``SendGoalOptions::feedback_callback`` with the goal handle it belongs
to.

Feedback is a topic, so it can be lost.
In particular, feedback published right after the goal is accepted can reach the client before the client
knows about the goal, and is then dropped.
In five runs of ``fibonacci_client`` with ``order:=5`` against the same server, the server published four
feedback messages each time, and the client got all four in three runs and three in the other two.
Don't rely on every feedback message arriving; send what the client needs in the result.

Ending a goal
-------------

The server ends a goal with one of these ``ServerGoalHandle`` methods, each with a result message:

* ``succeed(result)``: SUCCEEDED.
* ``abort(result)``: ABORTED, the server couldn't finish the goal.
* ``canceled(result)``: CANCELED, only after a cancel request was accepted (the goal is in CANCELING).

The client gets the result in ``SendGoalOptions::result_callback`` as a ``WrappedResult``, whose ``code`` is a
``rclcpp_action::ResultCode``:

.. literalinclude:: examples/fibonacci_action_cpp/src/fibonacci_client.cpp
   :language: cpp
   :start-at: options.result_callback =
   :end-before: client_->async_send_goal(goal, options);

The example server aborts a goal when the next number doesn't fit in an ``int32``, which happens after 47
numbers:

.. code-block:: console

   $ ros2 run fibonacci_action_cpp fibonacci_client --ros-args -p order:=50
   [INFO] [fibonacci_client]: Sending goal: order 50
   [INFO] [fibonacci_client]: Goal accepted, waiting for the result
   [ERROR] [fibonacci_client]: Aborted after 47 numbers

and the server logs ``Goal aborted: the next number doesn't fit in an int32``.

Canceling goals
---------------

On the server, ``handle_cancel`` returns ``CancelResponse::ACCEPT`` or ``CancelResponse::REJECT``.
Accepting only moves the goal to CANCELING; the code running the goal has to notice it with
``is_canceling()`` and call ``canceled()``:

.. literalinclude:: examples/fibonacci_action_cpp/src/fibonacci_server.cpp
   :language: cpp
   :start-at: if (goal_handle->is_canceling()) {
   :end-before: const int64_t next =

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
This program sends three goals, waits until the first one is done and cancels the rest:

.. literalinclude:: examples/fibonacci_action_cpp/src/multi_goal_client.cpp
   :language: cpp
   :start-at: int main(

With the server running with its default speed:

.. code-block:: console

   $ ros2 run fibonacci_action_cpp fibonacci_server
   $ ros2 run fibonacci_action_cpp multi_goal_client
   [INFO] [multi_goal_client]: Goal 74e8c70d-7b58-9b0d-83d3-05628a19c73f (order 3) accepted, status 1
   [INFO] [multi_goal_client]: Goal d2a5dbb3-0d7d-9540-c223-dabb2d2987c6 (order 20) accepted, status 1
   [INFO] [multi_goal_client]: Goal 94ce01b9-f551-1150-0134-368612da3f1a (order 30) accepted, status 1
   [INFO] [multi_goal_client]: Cancel request: 2 goals are canceling
   [INFO] [multi_goal_client]: Goal 0: result code 4, 4 numbers, status 4
   [INFO] [multi_goal_client]: Goal 1: result code 5, 5 numbers, status 5
   [INFO] [multi_goal_client]: Goal 2: result code 5, 5 numbers, status 5

Status 1 is ACCEPTED; result code and status 4 is SUCCEEDED and 5 is CANCELED.
The server runs the three goals at the same time, one thread each.

The first goal was already done when the cancel request arrived, so only two goals were canceling.
If a goal is still running, a cancel request can be accepted and the goal can still succeed:
in an earlier version of this program the first goal had order 5 and was about to finish, and that run printed
``Cancel request: 3 goals are canceling`` and then ``Goal 0: result code 4``, which is SUCCEEDED.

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
Feedback and result come as ``const void *`` that you cast to the message type:

.. literalinclude:: examples/fibonacci_action_cpp/src/generic_fibonacci_client.cpp
   :language: cpp
   :start-at: auto client = rclcpp_action::create_generic_client(
   :end-before: rclcpp::shutdown();

.. code-block:: console

   $ ros2 run fibonacci_action_cpp fibonacci_server --ros-args -p period_ms:=200
   $ ros2 run fibonacci_action_cpp generic_fibonacci_client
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
The example server turns it on with the ``introspection`` parameter:

.. literalinclude:: examples/fibonacci_action_cpp/src/fibonacci_server.cpp
   :language: cpp
   :start-at: if (declare_parameter("introspection", false)) {
   :end-before: private:

Start the server and ``ros2 action echo``:

.. code-block:: console

   $ ros2 run fibonacci_action_cpp fibonacci_server --ros-args -p period_ms:=200 -p introspection:=true
   $ ros2 action echo /fibonacci example_interfaces/action/Fibonacci -i 'GOAL_SERVICE|RESULT_SERVICE' --flow-style

and send a goal with ``fibonacci_client --ros-args -p order:=3``.
The echo shows the request and the response of each service, for example the goal request:

.. code-block:: text

   interface: GOAL_SERVICE
   info:
     event_type: REQUEST_RECEIVED
     stamp:
       sec: 1797593173
       nanosec: 598922640
     client_gid: [1, 15, 86, 159, 229, 220, 115, 21, 0, 0, 0, 0, 0, 0, 19, 4]
     sequence_number: 1
   request: [{goal_id: {uuid: [174, 143, 173, 33, 13, 135, 69, 2, 127, 36, 105, 56, 205, 95, 253, 153]}, goal: {order: 3}}]
   response: []
   ---

``RCL_SERVICE_INTROSPECTION_METADATA`` publishes only the ``info`` part, without the messages.
See `Action introspection
<https://docs.ros.org/en/rolling/ROS-Framework/interfaces/actions/Working-with-actions/Action-Introspection.html>`__
on docs.ros.org for more.
