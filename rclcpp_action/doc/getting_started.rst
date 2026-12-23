Getting started
===============

``rclcpp_action`` is the C++ API for ROS 2 actions.
An action is a long-running request: a client sends a **goal**, the server sends **feedback** while it works,
and at the end the client gets a **result**.
The client can also ask the server to **cancel** the goal.

If actions are new to you, read
`About actions <https://docs.ros.org/en/rolling/ROS-Framework/interfaces/About-Actions.html>`__ first.
The `action server and client tutorial
<https://docs.ros.org/en/rolling/ROS-Framework/interfaces/actions/Working-with-actions/Writing-an-Action-Server-Client/Cpp.html>`__
on docs.ros.org builds a similar example step by step, and
`Creating an action
<https://docs.ros.org/en/rolling/ROS-Framework/interfaces/actions/Working-with-actions/Creating-an-Action.html>`__
explains how to define your own action type.
This page walks through a server and a client from ``ros2/examples``; the :doc:`guide` explains each part in more
detail.

.. contents:: On this page
   :local:

How it works
------------

An action is made of three services and two topics, all under ``<action name>/_action/``.
``rclcpp_action::Client`` and ``rclcpp_action::Server`` hide them behind futures and callbacks:

.. image:: images/message_flow.png
   :alt: The client calls the send_goal, cancel_goal and get_result services of the server.
         The server publishes the feedback and status topics.

For an action called ``fibonacci``, these are the real names and types:

.. code-block:: console

   $ ros2 service list --include-hidden-services -t | grep fibonacci/_action
   /fibonacci/_action/cancel_goal [action_msgs/srv/CancelGoal]
   /fibonacci/_action/get_result [example_interfaces/action/Fibonacci_GetResult]
   /fibonacci/_action/send_goal [example_interfaces/action/Fibonacci_SendGoal]
   $ ros2 topic list --include-hidden-topics -t | grep fibonacci/_action
   /fibonacci/_action/feedback [example_interfaces/action/Fibonacci_FeedbackMessage]
   /fibonacci/_action/status [action_msgs/msg/GoalStatusArray]

The examples
------------

These pages use the action server and client of the
`ros2/examples <https://github.com/ros2/examples/tree/rolling/rclcpp/actions>`__ repository:

* ``examples_rclcpp_minimal_action_server``
  (`source <https://github.com/ros2/examples/tree/rolling/rclcpp/actions/minimal_action_server>`__)
* ``examples_rclcpp_minimal_action_client``
  (`source <https://github.com/ros2/examples/tree/rolling/rclcpp/actions/minimal_action_client>`__)

They are part of a ROS 2 desktop install.
On their own, install them with:

.. code-block:: console

   $ sudo apt install ros-rolling-examples-rclcpp-minimal-action-server ros-rolling-examples-rclcpp-minimal-action-client

They use the ``Fibonacci`` action from ``example_interfaces``.
The goal is the number of Fibonacci numbers to compute after the first one, and the feedback and the result are
the sequence so far:

.. code-block:: text

   # Goal
   int32 order
   ---
   # Result
   int32[] sequence
   ---
   # Feedback
   int32[] sequence

The parts below come from their ``member_functions.cpp`` files.

The server
----------

``rclcpp_action::create_server()`` takes the node interfaces (or the node itself), the action name and three
callbacks:

.. code-block:: cpp

   this->action_server_ = rclcpp_action::create_server<Fibonacci>(
     this->get_node_base_interface(),
     this->get_node_clock_interface(),
     this->get_node_logging_interface(),
     this->get_node_waitables_interface(),
     "fibonacci",
     std::bind(&MinimalActionServer::handle_goal, this, _1, _2),
     std::bind(&MinimalActionServer::handle_cancel, this, _1),
     std::bind(&MinimalActionServer::handle_accepted, this, _1));

* ``handle_goal`` decides whether to accept a new goal.
* ``handle_cancel`` decides whether to try to cancel a goal.
* ``handle_accepted`` receives the goal handle of an accepted goal, and starts the work.

All three run in the executor, so they must return quickly.
That's why ``handle_accepted`` runs the goal in a new thread:

.. code-block:: cpp

   void handle_accepted(const std::shared_ptr<GoalHandleFibonacci> goal_handle)
   {
     using namespace std::placeholders;
     // this needs to return quickly to avoid blocking the executor, so spin up a new thread
     std::thread{std::bind(&MinimalActionServer::execute, this, _1), goal_handle}.detach();
   }

``execute`` computes one number per second, publishes feedback after each one, and ends the goal with
``succeed()``, or with ``canceled()`` if a cancel request was accepted:

.. code-block:: cpp

   for (int i = 1; (i < goal->order) && rclcpp::ok(); ++i) {
     // Check if there is a cancel request
     if (goal_handle->is_canceling()) {
       result->sequence = sequence;
       goal_handle->canceled(result);
       RCLCPP_INFO(this->get_logger(), "Goal Canceled");
       return;
     }
     // Update sequence
     sequence.push_back(sequence[i] + sequence[i - 1]);
     // Publish feedback
     goal_handle->publish_feedback(feedback);
     RCLCPP_INFO(this->get_logger(), "Publish Feedback");

     loop_rate.sleep();
   }

   // Check if goal is done
   if (rclcpp::ok()) {
     result->sequence = sequence;
     goal_handle->succeed(result);
     RCLCPP_INFO(this->get_logger(), "Goal Succeeded");
   }

The client
----------

``rclcpp_action::create_client()`` creates the client.
``wait_for_action_server()`` waits until the server is available, and ``async_send_goal()`` sends the goal.
The ``SendGoalOptions`` callbacks tell you whether the goal was accepted, give you each feedback message, and give
you the result:

.. code-block:: cpp

   auto send_goal_options = rclcpp_action::Client<Fibonacci>::SendGoalOptions();
   send_goal_options.goal_response_callback =
     std::bind(&MinimalActionClient::goal_response_callback, this, _1);
   send_goal_options.feedback_callback =
     std::bind(&MinimalActionClient::feedback_callback, this, _1, _2);
   send_goal_options.result_callback =
     std::bind(&MinimalActionClient::result_callback, this, _1);
   auto goal_handle_future = this->client_ptr_->async_send_goal(goal_msg, send_goal_options);

The goal response callback gets ``nullptr`` if the server rejected the goal:

.. code-block:: cpp

   void goal_response_callback(GoalHandleFibonacci::SharedPtr goal_handle)
   {
     if (!goal_handle) {
       RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
     } else {
       RCLCPP_INFO(this->get_logger(), "Goal accepted by server, waiting for result");
     }
   }

Run them
--------

Start the server in one terminal:

.. code-block:: console

   $ ros2 run examples_rclcpp_minimal_action_server action_server_member_functions

and the client, which sends a goal with ``order`` 10, in another terminal:

.. code-block:: console

   $ ros2 run examples_rclcpp_minimal_action_client action_client_member_functions
   [INFO] [minimal_action_client]: Sending goal
   [INFO] [minimal_action_client]: Goal accepted by server, waiting for result
   [INFO] [minimal_action_client]: Next number in sequence received: 1
   [INFO] [minimal_action_client]: Next number in sequence received: 2
   [INFO] [minimal_action_client]: Next number in sequence received: 3
   ...
   [INFO] [minimal_action_client]: Next number in sequence received: 55
   [INFO] [minimal_action_client]: Result received
   [INFO] [minimal_action_client]: 0
   [INFO] [minimal_action_client]: 1
   [INFO] [minimal_action_client]: 1
   ...
   [INFO] [minimal_action_client]: 55

The server terminal shows:

.. code-block:: text

   [INFO] [minimal_action_server]: Received goal request with order 10
   [INFO] [minimal_action_server]: Executing goal
   [INFO] [minimal_action_server]: Publish Feedback
   ...
   [INFO] [minimal_action_server]: Goal Succeeded

Some lines are left out (``...``).
The outputs in these pages were recorded with
``RCUTILS_CONSOLE_OUTPUT_FORMAT="[{severity}] [{name}]: {message}"`` to leave out the time stamps.
Stop the server with :kbd:`Ctrl+C`.

Use the server from the command line
------------------------------------

The ``ros2 action`` commands work with any action server, which is handy to test a server before writing a
client:

.. code-block:: console

   $ ros2 action list -t
   /fibonacci [example_interfaces/action/Fibonacci]
   $ ros2 action info /fibonacci
   Action: /fibonacci
   Type: example_interfaces/action/Fibonacci
   Action clients: 0
   Action servers: 1
       /minimal_action_server
   $ ros2 action send_goal /fibonacci example_interfaces/action/Fibonacci '{order: 4}' --feedback
   Waiting for an action server to become available...
   Sending goal:
        order: 4

   Goal accepted with ID: 9137473e57004f2c8934379550c36620

   Feedback:
       sequence:
       - 0
       - 1
       - 1

   ...

   Result:
       sequence:
       - 0
       - 1
       - 1
       - 2
       - 3

   Goal finished with status: SUCCEEDED

(Two of the three feedback messages are left out.)
See `Understanding actions
<https://docs.ros.org/en/rolling/ROS-Framework/interfaces/actions/Working-with-actions/Understanding-ROS2-Actions/Understanding-ROS2-Actions.html>`__
for more about these commands.

.. _own-package:

Your own package
----------------

To write your own server or client, add ``rclcpp_action`` and the package of your action type to
``package.xml``:

.. code-block:: xml

   <depend>example_interfaces</depend>
   <depend>rclcpp</depend>
   <depend>rclcpp_action</depend>

and link your programs to ``rclcpp_action::rclcpp_action`` in ``CMakeLists.txt``:

.. code-block:: cmake

   find_package(example_interfaces REQUIRED)
   find_package(rclcpp REQUIRED)
   find_package(rclcpp_action REQUIRED)

   add_executable(action_server_member_functions member_functions.cpp)
   target_link_libraries(action_server_member_functions PRIVATE
     example_interfaces::example_interfaces
     rclcpp::rclcpp
     rclcpp_action::rclcpp_action)

The `action server and client tutorial
<https://docs.ros.org/en/rolling/ROS-Framework/interfaces/actions/Working-with-actions/Writing-an-Action-Server-Client/Cpp.html>`__
on docs.ros.org goes through it step by step.

Next steps
----------

* :doc:`guide`: accepting and rejecting goals, canceling, result codes, threads, several goals with futures,
  the generic client and introspection.
* :doc:`reference`: the main classes and functions, with links to the C++ API.
* The other ``rclcpp`` packages:
  `rclcpp <https://docs.ros.org/en/rolling/p/rclcpp/>`__,
  `rclcpp_components <https://docs.ros.org/en/rolling/p/rclcpp_components/>`__ and
  `rclcpp_lifecycle <https://docs.ros.org/en/rolling/p/rclcpp_lifecycle/>`__.
