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
This page is a short, complete example; the :doc:`guide` explains each part in more detail.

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

The example package
-------------------

The example uses the ``Fibonacci`` action from ``example_interfaces``.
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

Create an ``ament_cmake`` package (here ``fibonacci_action_cpp``) with this ``package.xml``:

.. literalinclude:: examples/fibonacci_action_cpp/package.xml
   :language: xml

and this ``CMakeLists.txt``.
Link your programs to ``rclcpp_action::rclcpp_action``:

.. literalinclude:: examples/fibonacci_action_cpp/CMakeLists.txt
   :language: cmake

The ``foreach`` builds the four programs used in these pages.
For this page you only need ``fibonacci_server`` and ``fibonacci_client``.

The server
----------

``rclcpp_action::create_server()`` takes the action name and three callbacks:

* ``handle_goal`` decides whether to accept a new goal.
* ``handle_cancel`` decides whether to try to cancel a goal.
* ``handle_accepted`` receives the goal handle of an accepted goal, and starts the work.

All three run in the executor, so they must return quickly.
The server below runs each goal in its own thread, publishes feedback after every new number,
and ends the goal with ``succeed()``, ``abort()`` or ``canceled()``.
Save it as ``src/fibonacci_server.cpp``:

.. literalinclude:: examples/fibonacci_action_cpp/src/fibonacci_server.cpp
   :language: cpp
   :start-at: #include <chrono>

The ``period_ms``, ``blocking`` and ``introspection`` parameters are used in the :doc:`guide`.

The client
----------

``rclcpp_action::create_client()`` creates the client.
``async_send_goal()`` sends the goal; the ``SendGoalOptions`` callbacks tell you whether the goal was accepted,
give you each feedback message, and give you the result.
Save it as ``src/fibonacci_client.cpp``:

.. literalinclude:: examples/fibonacci_action_cpp/src/fibonacci_client.cpp
   :language: cpp
   :start-at: #include <chrono>

Build and run
-------------

Build the package and source the workspace:

.. code-block:: console

   $ colcon build --packages-select fibonacci_action_cpp
   $ source install/setup.bash

Start the server in one terminal:

.. code-block:: console

   $ ros2 run fibonacci_action_cpp fibonacci_server

and send a goal from another terminal:

.. code-block:: console

   $ ros2 run fibonacci_action_cpp fibonacci_client --ros-args -p order:=5
   [INFO] [fibonacci_client]: Sending goal: order 5
   [INFO] [fibonacci_client]: Goal accepted, waiting for the result
   [INFO] [fibonacci_client]: Feedback: 0 1 1
   [INFO] [fibonacci_client]: Feedback: 0 1 1 2
   [INFO] [fibonacci_client]: Feedback: 0 1 1 2 3
   [INFO] [fibonacci_client]: Feedback: 0 1 1 2 3 5
   [INFO] [fibonacci_client]: Succeeded: 0 1 1 2 3 5

The server terminal shows:

.. code-block:: text

   [INFO] [fibonacci_server]: Goal request f0100694-a8fe-e107-9ba1-db6bb00870e1: order 5
   [INFO] [fibonacci_server]: Feedback: 3 numbers
   [INFO] [fibonacci_server]: Feedback: 4 numbers
   [INFO] [fibonacci_server]: Feedback: 5 numbers
   [INFO] [fibonacci_server]: Feedback: 6 numbers
   [INFO] [fibonacci_server]: Goal succeeded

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
       /fibonacci_server
   $ ros2 action send_goal /fibonacci example_interfaces/action/Fibonacci '{order: 4}' --feedback
   Waiting for an action server to become available...
   Sending goal:
        order: 4

   Goal accepted with ID: f6badc8abd6e45119055bb38bccebf7c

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

Next steps
----------

* :doc:`guide`: accepting and rejecting goals, canceling, result codes, threads, several goals with futures,
  the generic client and introspection.
* :doc:`reference`: the main classes and functions, with links to the C++ API.
* The other ``rclcpp`` packages:
  `rclcpp <https://docs.ros.org/en/rolling/p/rclcpp/>`__,
  `rclcpp_components <https://docs.ros.org/en/rolling/p/rclcpp_components/>`__ and
  `rclcpp_lifecycle <https://docs.ros.org/en/rolling/p/rclcpp_lifecycle/>`__.
