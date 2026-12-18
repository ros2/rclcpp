Reference
=========

The complete C++ API, generated from the headers, is in the API section of this documentation.
This page summarizes the parts used most.

Classes
-------

:cpp:class:`rclcpp_lifecycle::LifecycleNode`
   A node with the lifecycle state machine.
   It offers the same interfaces as ``rclcpp::Node`` (publishers, subscriptions, services, timers,
   parameters, ...), plus the lifecycle callbacks, the transition functions and the lifecycle services.
   Spin it with ``node->get_node_base_interface()``.

:cpp:class:`rclcpp_lifecycle::LifecyclePublisher`
   The publisher returned by ``LifecycleNode::create_publisher()``.
   It only publishes while it's activated; otherwise ``publish()`` drops the message.
   ``is_activated()``, ``on_activate()`` and ``on_deactivate()`` give and change its state.

:cpp:class:`rclcpp_lifecycle::State`
   A state: ``id()`` (from ``lifecycle_msgs/msg/State``) and ``label()``.

:cpp:class:`rclcpp_lifecycle::Transition`
   A transition: ``id()``, ``label()``, ``start_state()`` and ``goal_state()``.

:cpp:class:`rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface`
   The callbacks (``on_configure()`` and the rest) and the ``CallbackReturn`` enum.
   ``LifecycleNode`` derives from it.

:cpp:class:`rclcpp_lifecycle::ManagedEntityInterface` and :cpp:class:`rclcpp_lifecycle::SimpleManagedEntity`
   The interface of objects that follow the node's activation, and a simple implementation with an
   activated flag. ``LifecyclePublisher`` derives from ``SimpleManagedEntity``.

Constructors
------------

.. code-block:: cpp

   LifecycleNode(
     const std::string & node_name,
     const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
     bool enable_communication_interface = true);

   LifecycleNode(
     const std::string & node_name,
     const std::string & namespace_,
     const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
     bool enable_communication_interface = true);

With ``enable_communication_interface`` set to ``false``, the lifecycle services are not created; the
``~/transition_event`` publisher still is.

Callbacks
---------

Override them in a class derived from ``LifecycleNode``, or register functions with the
``register_on_*()`` functions.
All take the state the transition started from and return a ``CallbackReturn``.

.. list-table::
   :header-rows: 1

   * - Callback
     - Called during
     - Registration function
   * - ``on_configure``
     - configure
     - ``register_on_configure``
   * - ``on_cleanup``
     - cleanup
     - ``register_on_cleanup``
   * - ``on_activate``
     - activate
     - ``register_on_activate``
   * - ``on_deactivate``
     - deactivate
     - ``register_on_deactivate``
   * - ``on_shutdown``
     - shutdown
     - ``register_on_shutdown``
   * - ``on_error``
     - error processing
     - ``register_on_error``

``CallbackReturn`` values:

.. list-table::
   :header-rows: 1

   * - Value
     - Result
   * - ``SUCCESS``
     - The node goes to the goal state.
   * - ``FAILURE``
     - The node goes back to the start state (*Finalized* for shutdown).
   * - ``ERROR``
     - The node goes to *ErrorProcessing* and ``on_error`` runs. An exception thrown by a callback counts
       as ``ERROR``.

The base implementations of ``on_activate`` and ``on_deactivate`` activate and deactivate the managed
entities; the other callbacks return ``SUCCESS`` and do nothing.

Transition functions
--------------------

All run the transition in the calling thread and return the new :cpp:class:`rclcpp_lifecycle::State`.
The overloads with a ``CallbackReturn &`` argument also return the callback's result.

.. list-table::
   :header-rows: 1

   * - Function
     - Transition
   * - ``configure()``
     - configure
   * - ``cleanup()``
     - cleanup
   * - ``activate()``
     - activate
   * - ``deactivate()``
     - deactivate
   * - ``shutdown()``
     - shutdown, from any primary state except *Finalized*
   * - ``trigger_transition(...)``
     - the transition given by id, label or ``Transition``

``get_current_state()``, ``get_available_states()``, ``get_available_transitions()`` and
``get_transition_graph()`` return the same information as the services below.

Services and topics
-------------------

.. list-table::
   :header-rows: 1

   * - Name
     - Type
   * - ``~/change_state``
     - ``lifecycle_msgs/srv/ChangeState``
   * - ``~/get_state``
     - ``lifecycle_msgs/srv/GetState``
   * - ``~/get_available_states``
     - ``lifecycle_msgs/srv/GetAvailableStates``
   * - ``~/get_available_transitions``
     - ``lifecycle_msgs/srv/GetAvailableTransitions``
   * - ``~/get_transition_graph``
     - ``lifecycle_msgs/srv/GetAvailableTransitions``
   * - ``~/transition_event`` (topic)
     - ``lifecycle_msgs/msg/TransitionEvent``

States and transitions
----------------------

.. list-table::
   :header-rows: 1

   * - Primary state
     - Id
   * - Unconfigured
     - 1
   * - Inactive
     - 2
   * - Active
     - 3
   * - Finalized
     - 4

.. list-table::
   :header-rows: 1

   * - Transition state
     - Id
   * - Configuring
     - 10
   * - CleaningUp
     - 11
   * - ShuttingDown
     - 12
   * - Activating
     - 13
   * - Deactivating
     - 14
   * - ErrorProcessing
     - 15

.. list-table::
   :header-rows: 1

   * - Transition
     - Id
     - From
   * - configure
     - 1
     - Unconfigured
   * - cleanup
     - 2
     - Inactive
   * - activate
     - 3
     - Inactive
   * - deactivate
     - 4
     - Active
   * - shutdown
     - 5, 6, 7
     - Unconfigured, Inactive, Active

The ids are constants of ``lifecycle_msgs/msg/State`` and ``lifecycle_msgs/msg/Transition``, for example
``lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE``.

Messages
--------

The destructor of a node that isn't *Finalized* logs:

.. code-block:: text

   [WARN] [<time>] [rclcpp_lifecycle]: LifecycleNode is not shut down: Node still in state(N) in destructor

A callback that returns ``ERROR`` logs:

.. code-block:: text

   [WARN] [<time>] [<node>]: Callback returned ERROR during the transition: <transition>

A callback that throws logs the transition state, the callback and the exception:

.. code-block:: text

   [ERROR] [<time>] [<node>]: Caught exception in callback for transition state configuring (on_configure)
   [ERROR] [<time>] [<node>]: Original error: something went wrong

A transition that isn't possible from the current state logs (in ``rcl_lifecycle``):

.. code-block:: text

   [WARN] [<time>] [rcl_lifecycle]: No transition matching 2 found for current state active

A lifecycle publisher that drops a message logs, once after it was created or deactivated:

.. code-block:: text

   [WARN] [<time>] [LifecyclePublisher]: Trying to publish message on the topic '<topic>', but the publisher is not activated
