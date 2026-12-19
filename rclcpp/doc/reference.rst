Reference
=========

The full C++ API is in the generated API pages of this package.
These are the classes and functions the guide uses, grouped by topic.

Initialization and spinning
---------------------------

``rclcpp::init()``, ``rclcpp::shutdown()``, ``rclcpp::ok()``
  Start and stop the ROS 2 context of the process.

``rclcpp::init_and_remove_ros_arguments()``
  Like ``init()``, and returns the arguments that aren't ROS arguments.

``rclcpp::spin()``, ``rclcpp::spin_some()``, ``rclcpp::spin_until_future_complete()``
  Spin a node with a temporary ``SingleThreadedExecutor``.

Nodes
-----

:cpp:class:`rclcpp::Node`
  Creates publishers, subscriptions, services, clients, timers and callback groups, and holds parameters.

:cpp:class:`rclcpp::NodeOptions`
  Options for a node: parameter overrides, arguments, intra-process communication, parameter services.

Executors and callback groups
-----------------------------

:cpp:class:`rclcpp::Executor`
  Base class: ``add_node()``, ``spin()``, ``spin_some()``, ``spin_until_future_complete()``, ``cancel()``.

:cpp:class:`rclcpp::executors::SingleThreadedExecutor`, :cpp:class:`rclcpp::executors::MultiThreadedExecutor`, :cpp:class:`rclcpp::executors::EventsCBGExecutor`
  The executors described in :doc:`nodes_and_executors`.

:cpp:class:`rclcpp::CallbackGroup`
  Created with ``Node::create_callback_group()``; ``rclcpp::CallbackGroupType::MutuallyExclusive`` or ``Reentrant``.

Topics
------

:cpp:class:`rclcpp::Publisher`, :cpp:class:`rclcpp::Subscription`
  Typed publishers and subscriptions, created with ``create_publisher()`` and ``create_subscription()``.

:cpp:class:`rclcpp::PublisherOptionsWithAllocator`, :cpp:class:`rclcpp::SubscriptionOptionsWithAllocator`
  ``rclcpp::PublisherOptions`` and ``rclcpp::SubscriptionOptions``: callback group, event callbacks and more.

:cpp:class:`rclcpp::GenericPublisher`, :cpp:class:`rclcpp::GenericSubscription`
  Publish and receive serialized messages of a type given at run time.

:cpp:class:`rclcpp::SerializedMessage`, :cpp:class:`rclcpp::Serialization`
  A serialized message and the class that converts to and from it.

``rclcpp::TypeAdapter``
  Specialize it to use your own type on a topic (see :doc:`topics_and_qos`).

:cpp:class:`rclcpp::QoS`
  A QoS profile, and the predefined ones: ``SensorDataQoS``, ``ServicesQoS``, ``ClockQoS``, ``ParametersQoS``,
  ``ParameterEventsQoS``, ``RosoutQoS``, ``SystemDefaultsQoS``, ``BestAvailableQoS``.

``rclcpp::WaitSet``
  Waits for subscriptions, timers, services, clients, guard conditions and waitables without an executor.

Services
--------

:cpp:class:`rclcpp::Service`, :cpp:class:`rclcpp::Client`
  Created with ``create_service()`` and ``create_client()``.
  ``Client::async_send_request()`` returns a future, or calls a callback with the response.

Parameters
----------

:cpp:class:`rclcpp::Parameter`, :cpp:class:`rclcpp::ParameterValue`
  A parameter name and value, and the value alone.

``Node::declare_parameter()``, ``get_parameter()``, ``set_parameter()``, ``set_parameters()``
  Declare, read and change the node's parameters.

``Node::add_pre_set_parameters_callback()``, ``add_on_set_parameters_callback()``, ``add_post_set_parameters_callback()``
  The callbacks described in :doc:`parameters`. Keep the returned handle.

:cpp:class:`rclcpp::ParameterEventHandler`
  Calls your callbacks when parameters of any node change.

:cpp:class:`rclcpp::AsyncParametersClient`, :cpp:class:`rclcpp::SyncParametersClient`
  Get and set the parameters of another node.

Time
----

:cpp:class:`rclcpp::Time`, :cpp:class:`rclcpp::Duration`, :cpp:class:`rclcpp::Clock`
  Time points, durations, and the clocks they come from (system, steady or ROS time).

``Node::create_wall_timer()``, ``Node::create_timer()``
  Timers on the steady clock and on the node's clock.

Logging
-------

``RCLCPP_DEBUG``, ``RCLCPP_INFO``, ``RCLCPP_WARN``, ``RCLCPP_ERROR``, ``RCLCPP_FATAL``
  Each with the ``_ONCE``, ``_EXPRESSION``, ``_FUNCTION``, ``_SKIPFIRST``, ``_THROTTLE`` and ``_SKIPFIRST_THROTTLE``
  variants, and a ``_STREAM`` form of each that takes a ``<<`` expression.

:cpp:class:`rclcpp::Logger`
  Returned by ``Node::get_logger()`` and ``rclcpp::get_logger()``.

Design notes
------------

The ``doc`` folder of this package also has design notes written during rclcpp's development.
They are kept for reference and may not match the current API:

* :doc:`api_review_march_2020`
* :doc:`notes_on_statically_typed_parameters`
* :doc:`proposed_node_parameter_callbacks`
