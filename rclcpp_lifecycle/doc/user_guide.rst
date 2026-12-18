User guide
==========

This guide assumes you have read :doc:`getting_started`.
The examples are in the same ``lifecycle_tutorial`` package.

The state machine
-----------------

A lifecycle node is always in one of four *primary states*:

Unconfigured (1)
   The node was just created, or was cleaned up. It holds no resources.
Inactive (2)
   The node is configured but does no work. Lifecycle publishers drop messages.
Active (3)
   The node does its work.
Finalized (4)
   The node was shut down. No transition leaves this state; the process can exit.

Between two primary states, the node goes through a *transition state*, where its callback runs:

configure (1)
   From *Unconfigured*, through *Configuring* (10), calls ``on_configure``.
   ``SUCCESS``: *Inactive*. ``FAILURE``: back to *Unconfigured*.
cleanup (2)
   From *Inactive*, through *CleaningUp* (11), calls ``on_cleanup``.
   ``SUCCESS``: *Unconfigured*. ``FAILURE``: back to *Inactive*.
activate (3)
   From *Inactive*, through *Activating* (13), calls ``on_activate``.
   ``SUCCESS``: *Active*. ``FAILURE``: back to *Inactive*.
deactivate (4)
   From *Active*, through *Deactivating* (14), calls ``on_deactivate``.
   ``SUCCESS``: *Inactive*. ``FAILURE``: back to *Active*.
shutdown (5, 6, 7)
   From *Unconfigured*, *Inactive* or *Active*, through *ShuttingDown* (12), calls ``on_shutdown``.
   ``SUCCESS`` or ``FAILURE``: *Finalized*.

Each transition has an id and a label, both defined in ``lifecycle_msgs/msg/Transition``.
The three shutdown transitions start from different states, but all have the label ``shutdown``.
The full diagram is in :doc:`getting_started`.

A transition that isn't possible in the current state is rejected and the state doesn't change.

Return codes and errors
-----------------------

Every callback returns a
:cpp:enum:`rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn`:

``SUCCESS``
   The transition completes and the node reaches the goal state.
``FAILURE``
   The transition is undone: the node goes back to the state it started from.
``ERROR``
   Something went wrong that the node may not recover from.
   The node goes to *ErrorProcessing* (15) and its ``on_error`` callback runs.
   If ``on_error`` returns ``SUCCESS`` the node goes to *Unconfigured*, otherwise to *Finalized*.

An exception thrown by a callback is caught and treated as ``ERROR``.
Callbacks that you don't override return ``SUCCESS``; for ``on_error`` that means a node that returns
``ERROR`` goes back to *Unconfigured* unless it overrides ``on_error``.

The ``return_codes`` example returns what its parameters say, so all the cases can be tried:

.. code-block:: cpp

   #include <memory>
   #include <stdexcept>
   #include <string>

   #include "rclcpp/rclcpp.hpp"
   #include "rclcpp_lifecycle/lifecycle_node.hpp"

   using CallbackReturn =
     rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

   // Each callback returns what its parameter says: "success", "failure" or "error",
   // or throws an exception if it says "throw".
   class ReturnCodes : public rclcpp_lifecycle::LifecycleNode
   {
   public:
     ReturnCodes()
     : rclcpp_lifecycle::LifecycleNode("return_codes")
     {
       declare_parameter("configure_result", "success");
       declare_parameter("activate_result", "success");
       declare_parameter("error_result", "success");
     }

     CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
     {
       return result("configure_result", "on_configure");
     }

     CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
     {
       return result("activate_result", "on_activate");
     }

     CallbackReturn on_error(const rclcpp_lifecycle::State & state) override
     {
       RCLCPP_INFO(get_logger(), "on_error called from state %s", state.label().c_str());
       return result("error_result", "on_error");
     }

   private:
     CallbackReturn result(const std::string & parameter, const char * callback)
     {
       const auto value = get_parameter(parameter).as_string();
       RCLCPP_INFO(get_logger(), "%s returns %s", callback, value.c_str());
       if (value == "failure") {
         return CallbackReturn::FAILURE;
       }
       if (value == "error") {
         return CallbackReturn::ERROR;
       }
       if (value == "throw") {
         throw std::runtime_error("something went wrong");
       }
       return CallbackReturn::SUCCESS;
     }
   };

   int main(int argc, char * argv[])
   {
     rclcpp::init(argc, argv);
     auto node = std::make_shared<ReturnCodes>();
     rclcpp::spin(node->get_node_base_interface());
     rclcpp::shutdown();
     return 0;
   }

``on_configure`` returns ``FAILURE``: the node stays unconfigured.

.. code-block:: console

   $ ros2 run lifecycle_tutorial return_codes --ros-args -p configure_result:=failure

.. code-block:: console

   $ ros2 lifecycle set /return_codes configure
   Transitioning failed
   $ ros2 lifecycle get /return_codes
   unconfigured [1]

.. code-block:: text

   [INFO] [<time>] [return_codes]: on_configure returns failure

``on_activate`` returns ``ERROR`` and ``on_error`` returns ``SUCCESS``: the node is back to unconfigured,
not to inactive.

.. code-block:: console

   $ ros2 run lifecycle_tutorial return_codes --ros-args \
       -p activate_result:=error -p error_result:=success

.. code-block:: console

   $ ros2 lifecycle set /return_codes configure
   Transitioning successful
   $ ros2 lifecycle get /return_codes
   inactive [2]
   $ ros2 lifecycle set /return_codes activate
   Transitioning failed
   $ ros2 lifecycle get /return_codes
   unconfigured [1]

.. code-block:: text

   [INFO] [<time>] [return_codes]: on_configure returns success
   [INFO] [<time>] [return_codes]: on_activate returns error
   [WARN] [<time>] [return_codes]: Callback returned ERROR during the transition: activate
   [INFO] [<time>] [return_codes]: on_error called from state inactive
   [INFO] [<time>] [return_codes]: on_error returns success

``on_activate`` returns ``ERROR`` and ``on_error`` returns ``FAILURE``: the node is finalized.

.. code-block:: console

   $ ros2 run lifecycle_tutorial return_codes --ros-args \
       -p activate_result:=error -p error_result:=failure

.. code-block:: console

   $ ros2 lifecycle set /return_codes configure
   Transitioning successful
   $ ros2 lifecycle get /return_codes
   inactive [2]
   $ ros2 lifecycle set /return_codes activate
   Transitioning failed
   $ ros2 lifecycle get /return_codes
   finalized [4]

.. code-block:: text

   [INFO] [<time>] [return_codes]: on_configure returns success
   [INFO] [<time>] [return_codes]: on_activate returns error
   [WARN] [<time>] [return_codes]: Callback returned ERROR during the transition: activate
   [INFO] [<time>] [return_codes]: on_error called from state inactive
   [INFO] [<time>] [return_codes]: on_error returns failure

``on_configure`` throws: the exception is logged and handled as ``ERROR``.

.. code-block:: console

   $ ros2 run lifecycle_tutorial return_codes --ros-args -p configure_result:=throw

.. code-block:: console

   $ ros2 lifecycle set /return_codes configure
   Transitioning failed
   $ ros2 lifecycle get /return_codes
   unconfigured [1]

.. code-block:: text

   [INFO] [<time>] [return_codes]: on_configure returns throw
   [ERROR] [<time>] [return_codes]: Caught exception in callback for transition 10
   [ERROR] [<time>] [return_codes]: Original error: something went wrong
   [WARN] [<time>] [return_codes]: Callback returned ERROR during the transition: configure
   [INFO] [<time>] [return_codes]: on_error called from state unconfigured
   [INFO] [<time>] [return_codes]: on_error returns success

The ``State`` passed to ``on_error`` is the state the failed transition started from (``inactive`` and
``unconfigured`` above), not *ErrorProcessing*.
In the "Caught exception" message, ``10`` is the id of the *Configuring* state.

.. _managed-entities:

Managed entities
----------------

A *managed entity* is an object that follows the node's activation.
:cpp:func:`rclcpp_lifecycle::LifecycleNode::create_publisher` creates a
:cpp:class:`rclcpp_lifecycle::LifecyclePublisher` and registers it as a managed entity.
The base implementations of ``on_activate()`` and ``on_deactivate()`` activate and deactivate all the
registered entities, so an override must call them:

.. code-block:: cpp

   CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
   {
     LifecycleNode::on_activate(state);  // activates the lifecycle publishers
     // ...
     return CallbackReturn::SUCCESS;
   }

While a lifecycle publisher is not activated, ``publish()`` drops the message, and logs a warning the first
time it does so after the publisher was created or deactivated:

.. code-block:: text

   [WARN] [<time>] [LifecyclePublisher]: Trying to publish message on the topic '/chatter', but the publisher is not activated

``is_activated()`` tells whether the publisher is active, so the node can skip the work of preparing a
message.

Only publishers are managed.
Subscriptions, services, clients and timers created by a lifecycle node keep working in every state,
including *Unconfigured* and *Inactive*.
In :doc:`getting_started`, the timer ran while the node was inactive, and its first messages were dropped by
the publisher.
To stop that work while the node is inactive, create those entities in ``on_configure`` or ``on_activate``
and destroy or cancel them in ``on_cleanup`` or ``on_deactivate``, or check the node's state in their
callbacks.
The protected ``add_timer_handle()`` doesn't make a timer managed: it has no effect, and it's deprecated.

Your own classes can be managed entities too: derive from
:cpp:class:`rclcpp_lifecycle::SimpleManagedEntity` and register them with the protected
``add_managed_entity()`` of your node class.

.. _services-and-events:

Services and transition events
------------------------------

Each lifecycle node offers five services and publishes a topic, all under its name:

.. code-block:: console

   $ ros2 service list | grep lifecycle_talker
   /lifecycle_talker/change_state
   /lifecycle_talker/describe_parameters
   /lifecycle_talker/get_available_states
   /lifecycle_talker/get_available_transitions
   /lifecycle_talker/get_parameter_types
   /lifecycle_talker/get_parameters
   /lifecycle_talker/get_state
   /lifecycle_talker/get_transition_graph
   /lifecycle_talker/get_type_description
   /lifecycle_talker/list_parameters
   /lifecycle_talker/set_parameters
   /lifecycle_talker/set_parameters_atomically

.. code-block:: console

   $ ros2 topic list | grep lifecycle_talker
   /lifecycle_talker/transition_event

``~/change_state`` (``lifecycle_msgs/srv/ChangeState``)
   Triggers a transition, by id or by label.
``~/get_state`` (``lifecycle_msgs/srv/GetState``)
   Returns the current state.
``~/get_available_states`` (``lifecycle_msgs/srv/GetAvailableStates``)
   Returns all the states of the state machine.
``~/get_available_transitions`` (``lifecycle_msgs/srv/GetAvailableTransitions``)
   Returns the transitions possible from the current state.
``~/get_transition_graph`` (``lifecycle_msgs/srv/GetAvailableTransitions``)
   Returns all the transitions of the state machine.
``~/transition_event`` (``lifecycle_msgs/msg/TransitionEvent``)
   A topic, published on every transition.

``ros2 lifecycle`` uses these services, and any node can call them:

.. code-block:: console

   $ ros2 service call /lifecycle_talker/get_state lifecycle_msgs/srv/GetState
   waiting for service to become available...
   requester: making request: lifecycle_msgs.srv.GetState_Request()

   response:
   lifecycle_msgs.srv.GetState_Response(current_state=lifecycle_msgs.msg.State(id=1, label='unconfigured'))

.. code-block:: console

   $ ros2 service call /lifecycle_talker/change_state lifecycle_msgs/srv/ChangeState "{transition: {id: 1}}"
   waiting for service to become available...
   requester: making request: lifecycle_msgs.srv.ChangeState_Request(transition=lifecycle_msgs.msg.Transition(id=1, label=''))

   response:
   lifecycle_msgs.srv.ChangeState_Response(success=True)

A transition publishes two events on ``~/transition_event``: one when it enters the transition state and
one when it leaves it.
These are the events of the ``configure`` above:

.. code-block:: console

   $ ros2 topic echo /lifecycle_talker/transition_event

.. code-block:: text

   stamp:
     sec: 1797592959
     nanosec: 840667550
   transition:
     id: 1
     label: configure
   start_state:
     id: 1
     label: unconfigured
   goal_state:
     id: 10
     label: configuring
   ---
   stamp:
     sec: 1797592959
     nanosec: 841737763
   transition:
     id: 10
     label: transition_success
   start_state:
     id: 10
     label: configuring
   goal_state:
     id: 2
     label: inactive
   ---

Parameters work as in any node, in every state:

.. code-block:: console

   $ ros2 param list /lifecycle_talker
     start_type_description_service
     use_sim_time

The ``return_codes`` example declares its parameters in the constructor and reads them in the callbacks.
Declaring parameters in the constructor makes them visible, and settable from the command line, before the
node is configured.

Driving a node from code
------------------------

A node can change its own state.
:cpp:class:`rclcpp_lifecycle::LifecycleNode` has a function for each transition (``configure()``,
``cleanup()``, ``activate()``, ``deactivate()``, ``shutdown()``), and ``trigger_transition()``, which takes a
transition id, a label or a ``Transition``.
They run the callback in the calling thread and return the new state.
Overloads with a ``CallbackReturn &`` argument also give the value the callback returned.

.. code-block:: cpp

   #include <memory>

   #include "lifecycle_msgs/msg/transition.hpp"
   #include "rclcpp/rclcpp.hpp"
   #include "rclcpp_lifecycle/lifecycle_node.hpp"

   using CallbackReturn =
     rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
   using lifecycle_msgs::msg::Transition;

   class SelfDriving : public rclcpp_lifecycle::LifecycleNode
   {
   public:
     SelfDriving()
     : rclcpp_lifecycle::LifecycleNode("self_driving")
     {
     }

     CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
     {
       RCLCPP_INFO(get_logger(), "on_configure");
       return CallbackReturn::SUCCESS;
     }

     CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
     {
       LifecycleNode::on_activate(state);
       RCLCPP_INFO(get_logger(), "on_activate");
       return CallbackReturn::SUCCESS;
     }
   };

   int main(int argc, char * argv[])
   {
     rclcpp::init(argc, argv);
     auto node = std::make_shared<SelfDriving>();

     // Helper functions: they run the transition and return the new state.
     auto state = node->configure();
     RCLCPP_INFO(node->get_logger(), "After configure(): %s", state.label().c_str());

     // trigger_transition() takes a transition id (or a Transition object).
     state = node->trigger_transition(Transition::TRANSITION_ACTIVATE);
     RCLCPP_INFO(node->get_logger(), "After TRANSITION_ACTIVATE: %s", state.label().c_str());

     // A transition that isn't valid in the current state leaves the state unchanged.
     state = node->cleanup();
     RCLCPP_INFO(node->get_logger(), "After cleanup() while active: %s", state.label().c_str());

     // The overloads with a CallbackReturn tell what the callback returned.
     rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn result;
     state = node->shutdown(result);
     RCLCPP_INFO(
       node->get_logger(), "After shutdown(): %s (callback returned %s)",
       state.label().c_str(), result == CallbackReturn::SUCCESS ? "SUCCESS" : "not SUCCESS");

     rclcpp::shutdown();
     return 0;
   }

.. code-block:: console

   $ ros2 run lifecycle_tutorial self_driving
   [INFO] [<time>] [self_driving]: on_configure
   [INFO] [<time>] [self_driving]: After configure(): inactive
   [INFO] [<time>] [self_driving]: on_activate
   [INFO] [<time>] [self_driving]: After TRANSITION_ACTIVATE: active
   [WARN] [<time>] [rcl_lifecycle]: No transition matching 2 found for current state active
   [INFO] [<time>] [self_driving]: After cleanup() while active: active
   [INFO] [<time>] [self_driving]: After shutdown(): finalized (callback returned SUCCESS)

``cleanup()`` isn't possible from *Active*, so ``rcl_lifecycle`` logs a warning and the state stays
*Active*.

.. _lifecycle-components:

Lifecycle nodes as components
-----------------------------

A ``LifecycleNode`` with a constructor that takes ``rclcpp::NodeOptions`` can be registered as a component
and loaded into a container, like an ``rclcpp::Node``:

.. code-block:: cpp

   #include <chrono>
   #include <memory>

   #include "rclcpp/rclcpp.hpp"
   #include "rclcpp_components/register_node_macro.hpp"
   #include "rclcpp_lifecycle/lifecycle_node.hpp"
   #include "rclcpp_lifecycle/lifecycle_publisher.hpp"
   #include "std_msgs/msg/string.hpp"

   using CallbackReturn =
     rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
   using namespace std::chrono_literals;

   namespace lifecycle_tutorial
   {

   class LifecycleComponent : public rclcpp_lifecycle::LifecycleNode
   {
   public:
     explicit LifecycleComponent(const rclcpp::NodeOptions & options)
     : rclcpp_lifecycle::LifecycleNode("lifecycle_component", options)
     {
     }

     CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
     {
       publisher_ = create_publisher<std_msgs::msg::String>("chatter", 10);
       timer_ = create_wall_timer(
         1s, [this]() {
           std_msgs::msg::String msg;
           msg.data = "Hello from a component";
           publisher_->publish(msg);
         });
       RCLCPP_INFO(get_logger(), "on_configure");
       return CallbackReturn::SUCCESS;
     }

     CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
     {
       LifecycleNode::on_activate(state);
       RCLCPP_INFO(get_logger(), "on_activate");
       return CallbackReturn::SUCCESS;
     }

   private:
     rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr publisher_;
     rclcpp::TimerBase::SharedPtr timer_;
   };

   }  // namespace lifecycle_tutorial

   RCLCPP_COMPONENTS_REGISTER_NODE(lifecycle_tutorial::LifecycleComponent)

.. code-block:: cmake

   find_package(rclcpp_components REQUIRED)

   add_library(lifecycle_component SHARED src/lifecycle_component.cpp)
   target_link_libraries(lifecycle_component
     rclcpp::rclcpp rclcpp_components::component rclcpp_lifecycle::rclcpp_lifecycle
     ${std_msgs_TARGETS})
   rclcpp_components_register_nodes(lifecycle_component "lifecycle_tutorial::LifecycleComponent")

   install(TARGETS lifecycle_component
     ARCHIVE DESTINATION lib
     LIBRARY DESTINATION lib
     RUNTIME DESTINATION bin)

Start a container in one terminal, listen to ``/chatter`` in another, and load the component and drive it
from a third:

.. code-block:: console

   $ ros2 run rclcpp_components component_container

.. code-block:: console

   $ ros2 topic echo /chatter std_msgs/msg/String

.. code-block:: console

   $ ros2 component load /ComponentManager lifecycle_tutorial lifecycle_tutorial::LifecycleComponent
   Loaded component 1 into '/ComponentManager' container node as '/lifecycle_component'
   $ ros2 lifecycle nodes
   /lifecycle_component
   $ ros2 lifecycle set /lifecycle_component configure
   Transitioning successful
   $ ros2 lifecycle set /lifecycle_component activate
   Transitioning successful
   $ ros2 component list
   /ComponentManager
     1  /lifecycle_component

The container's output:

.. code-block:: text

   [INFO] [<time>] [ComponentManager]: Load Library: ~/ws/install/lifecycle_tutorial/lib/liblifecycle_component.so
   [INFO] [<time>] [ComponentManager]: Found class: rclcpp_components::NodeFactoryTemplate<lifecycle_tutorial::LifecycleComponent>
   [INFO] [<time>] [ComponentManager]: Instantiate class: rclcpp_components::NodeFactoryTemplate<lifecycle_tutorial::LifecycleComponent>
   [INFO] [<time>] [lifecycle_component]: on_configure
   [WARN] [<time>] [LifecyclePublisher]: Trying to publish message on the topic '/chatter', but the publisher is not activated
   [INFO] [<time>] [lifecycle_component]: on_activate

and the messages received once the component is active:

.. code-block:: text

   data: Hello from a component
   ---
   data: Hello from a component
   ---

The container doesn't change the component's state: the component is loaded unconfigured, and something
must drive its transitions.

Shutting down
-------------

Ctrl+C doesn't run the lifecycle: the node isn't shut down and ``on_shutdown`` is not called.
When the node object is destroyed in a state other than *Finalized*, its destructor logs a warning.
This is the end of the first terminal when the active ``lifecycle_talker`` of :ref:`the services section
<services-and-events>` is stopped with Ctrl+C:

.. code-block:: text

   [INFO] [<time>] [rclcpp]: signal_handler(signum=2)
   [WARN] [<time>] [rclcpp_lifecycle]: LifecycleNode is not shut down: Node still in state(3) in destructor

``state(3)`` is *Active*.
If the node holds hardware or other resources that must be released, call ``shutdown()`` before the node is
destroyed, for example after ``rclcpp::spin()`` returns, or release them in the destructor.

Nodes without the services
--------------------------

The last constructor argument, ``enable_communication_interface``, is ``true`` by default.
With ``false``, the node doesn't create the five lifecycle services, so it can only be driven from its own
code, and ``ros2 lifecycle`` can't see it:

.. code-block:: cpp

   #include <memory>

   #include "rclcpp/rclcpp.hpp"
   #include "rclcpp_lifecycle/lifecycle_node.hpp"

   int main(int argc, char * argv[])
   {
     rclcpp::init(argc, argv);
     // The last argument, enable_communication_interface, is false: the node
     // doesn't create the lifecycle services and the transition_event topic.
     auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
       "no_interface", "", rclcpp::NodeOptions(), false);
     RCLCPP_INFO(node->get_logger(), "State: %s", node->get_current_state().label().c_str());
     rclcpp::spin(node->get_node_base_interface());
     rclcpp::shutdown();
     return 0;
   }

.. code-block:: console

   $ ros2 service list | grep no_interface
   /no_interface/describe_parameters
   /no_interface/get_parameter_types
   /no_interface/get_parameters
   /no_interface/get_type_description
   /no_interface/list_parameters
   /no_interface/set_parameters
   /no_interface/set_parameters_atomically

.. code-block:: console

   $ ros2 topic list | grep no_interface
   /no_interface/transition_event

.. code-block:: console

   $ ros2 lifecycle get /no_interface
   Node '/no_interface' not found

The ``~/transition_event`` topic is still created: only the services are disabled.
