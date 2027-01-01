Reference
=========

A summary of the main parts of ``rclcpp_action``.
The full C++ API is in the generated API pages of this package.

.. contents:: On this page
   :local:

Headers
-------

``#include "rclcpp_action/rclcpp_action.hpp"`` brings in the whole public API:
the typed client and server (``client.hpp``, ``client_goal_handle.hpp``, ``create_client.hpp``,
``create_server.hpp``, ``server.hpp``, ``server_goal_handle.hpp``), the generic client
(``generic_client.hpp``, ``generic_client_goal_handle.hpp``, ``create_generic_client.hpp``),
``graph.hpp``, ``exceptions.hpp``, ``qos.hpp`` and ``types.hpp``.

In CMake, link to ``rclcpp_action::rclcpp_action``, and add ``<depend>rclcpp_action</depend>`` to
``package.xml``.

Creating clients and servers
----------------------------

:cpp:func:`rclcpp_action::create_server`
   ``create_server<ActionT>(node, name, handle_goal, handle_cancel, handle_accepted, options, group)``.
   ``node`` is any node-like object (``rclcpp::Node``, ``rclcpp_lifecycle::LifecycleNode``, ...).
   Another overload takes the node interfaces one by one.
   ``options`` is an ``rcl_action_server_options_t``; by default the server keeps the result of a finished
   goal for 10 seconds (``result_timeout``) so clients can still ask for it.

:cpp:func:`rclcpp_action::create_client`
   ``create_client<ActionT>(node, name, group, options, enable_feedback_msg_optimization)``.
   With ``enable_feedback_msg_optimization``, the client uses a content filter so it only receives the feedback
   of its own goals. It works for up to 6 goals at a time and only with RMW implementations that support content
   filters; otherwise it is turned off automatically.

:cpp:func:`rclcpp_action::create_generic_client`
   ``create_generic_client(node, name, type, group, options, enable_feedback_msg_optimization)``, with the
   action type as a string such as
   ``"example_interfaces/action/Fibonacci"``.

All of them add the server or client to the given callback group, or to the node's default one.

Server callbacks
----------------

.. list-table::
   :header-rows: 1
   :widths: 20 40 40

   * - Callback
     - Arguments
     - Returns
   * - ``handle_goal``
     - ``const GoalUUID &``, ``std::shared_ptr<const ActionT::Goal>``
     - ``GoalResponse``
   * - ``handle_cancel``
     - ``std::shared_ptr<ServerGoalHandle<ActionT>>``
     - ``CancelResponse``
   * - ``handle_accepted``
     - ``std::shared_ptr<ServerGoalHandle<ActionT>>``
     - nothing

The three callbacks run in the executor and must return quickly.

``GoalResponse``
   ``REJECT``, ``ACCEPT_AND_EXECUTE`` (the goal goes to EXECUTING at once) or ``ACCEPT_AND_DEFER`` (it stays
   ACCEPTED until ``execute()`` is called).

``CancelResponse``
   ``REJECT`` or ``ACCEPT`` (the goal goes to CANCELING).

``ServerGoalHandle<ActionT>``
-----------------------------

``get_goal()``, ``get_goal_id()``
   The goal message and its ID.

``is_active()``, ``is_executing()``, ``is_canceling()``
   The state of the goal.

``execute()``
   ACCEPTED to EXECUTING, for goals accepted with ``ACCEPT_AND_DEFER``.

``publish_feedback(feedback)``
   Sends a feedback message for this goal. Can be called from any thread.

``succeed(result)``, ``abort(result)``, ``canceled(result)``
   End the goal as SUCCEEDED, ABORTED or CANCELED and send the result. ``canceled()`` needs the goal to be in
   CANCELING.

See :doc:`guide` for the goal states and the allowed transitions.

``Client<ActionT>``
-------------------

``wait_for_action_server(timeout)``, ``action_server_is_ready()``
   Whether the server's services and topics are available.

``async_send_goal(goal, options)``
   Returns a future to the ``ClientGoalHandle``, or to ``nullptr`` if the goal was rejected.

``async_get_result(goal_handle, result_callback)``
   Returns a future to the ``WrappedResult``. Throws ``exceptions::UnknownGoalHandleError`` if the goal handle
   is not known to this client.

``async_cancel_goal(goal_handle, cancel_callback)``, ``async_cancel_all_goals(cancel_callback)``, ``async_cancel_goals_before(stamp, cancel_callback)``
   Return a future to the ``action_msgs::srv::CancelGoal::Response``.

``configure_introspection(clock, qos, state)``
   Publishes the client's service calls for ``ros2 action echo``.

``SendGoalOptions``
   ``goal_response_callback`` (goal handle, or ``nullptr`` if rejected), ``feedback_callback`` (goal handle and
   feedback message) and ``result_callback`` (``WrappedResult``).

``ClientGoalHandle<ActionT>``
   ``get_goal_id()``, ``get_goal_stamp()`` (the time the server accepted the goal, from the goal response),
   ``get_status()`` (an ``action_msgs::msg::GoalStatus`` value), ``is_feedback_aware()``,
   ``is_result_aware()``.

``WrappedResult``
   ``goal_id``, ``code`` (a ``ResultCode``) and ``result`` (the result message).

``ResultCode``
   ``UNKNOWN`` (0), ``SUCCEEDED`` (4), ``CANCELED`` (5), ``ABORTED`` (6), the values of
   ``action_msgs::msg::GoalStatus``.

``GenericClient``
-----------------

The same calls as ``Client<ActionT>``, but:

* ``async_send_goal(goal, goal_size, options)`` takes a pointer to the goal message and its size, or
  ``async_send_goal(goal_request, options)`` with a pointer to a full ``SendGoal`` request.
* Feedback and result are ``const void *`` pointers to the messages.
* ``GenericClientGoalHandle`` has ``get_status_code()``, which returns a ``GoalStatusCode``.

Other functions and types
-------------------------

``GoalUUID``
   ``std::array<uint8_t, 16>``. ``rclcpp_action::to_string(goal_id)`` formats it as an RFC 4122 string.

``GoalStatusCode``
   ``UNKNOWN``, ``ACCEPTED``, ``EXECUTING``, ``CANCELING``, ``SUCCEEDED``, ``CANCELED``, ``ABORTED``.

``rclcpp_action::exceptions``
   ``UnknownGoalHandleError``, ``UnawareGoalHandleError``, ``InvalidGoalStatusError``.

Topics and services
-------------------

For an action called ``<name>``:

.. list-table::
   :header-rows: 1
   :widths: 40 15 45

   * - Name
     - Kind
     - Used by
   * - ``<name>/_action/send_goal``
     - service
     - ``async_send_goal()``
   * - ``<name>/_action/cancel_goal``
     - service
     - ``async_cancel_*()``
   * - ``<name>/_action/get_result``
     - service
     - ``async_get_result()``
   * - ``<name>/_action/feedback``
     - topic
     - ``publish_feedback()``
   * - ``<name>/_action/status``
     - topic
     - every state change (transient local, depth 1)

Hidden names (starting with ``_``) only show with ``--include-hidden-services`` and ``--include-hidden-topics``.

Further reading
---------------

* `Actions design document <https://design.ros2.org/articles/actions.html>`__.
* `About actions <https://docs.ros.org/en/rolling/ROS-Framework/interfaces/About-Actions.html>`__ and the
  `C++ action tutorial
  <https://docs.ros.org/en/rolling/ROS-Framework/interfaces/actions/Working-with-actions/Writing-an-Action-Server-Client/Cpp.html>`__
  on docs.ros.org.
