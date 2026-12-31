Getting started
===============

A *lifecycle node* (also called a *managed node*) is a node with a known state.
It starts *unconfigured*, and something outside the node, such as an operator, a launch file or another
node, moves it through *configure*, *activate*, *deactivate*, *cleanup* and *shutdown*.
Each transition runs a callback in the node, so the node only allocates its resources when it's configured
and only does its work when it's active.
The design is explained in the `node lifecycle design article <https://design.ros2.org/articles/node_lifecycle.html>`__.

``rclcpp_lifecycle`` provides :cpp:class:`rclcpp_lifecycle::LifecycleNode`, a node class with that state
machine, and :cpp:class:`rclcpp_lifecycle::LifecyclePublisher`, a publisher that only publishes while the node
is active.

.. figure:: images/state_machine.png
   :alt: The lifecycle state machine: the primary states Unconfigured, Inactive, Active and Finalized,
         the transition states with their callbacks, and the transitions between them.

   The lifecycle state machine. Rounded boxes are the primary states, square boxes are the transition
   states, where the node's callbacks run. Dashed arrows are taken when a callback returns ``FAILURE``,
   and dotted arrows when it returns ``ERROR`` or throws. The numbers are the state and transition ids.

A first lifecycle node
----------------------

This node creates a publisher and a timer when it's configured, publishes ``Hello N`` on ``/chatter``
every second while it's active, and destroys them again on cleanup and shutdown.

``src/lifecycle_talker.cpp``:

.. code-block:: cpp

   #include <chrono>
   #include <memory>
   #include <string>

   #include "rclcpp/rclcpp.hpp"
   #include "rclcpp_lifecycle/lifecycle_node.hpp"
   #include "rclcpp_lifecycle/lifecycle_publisher.hpp"
   #include "std_msgs/msg/string.hpp"

   using CallbackReturn =
     rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
   using namespace std::chrono_literals;

   class LifecycleTalker : public rclcpp_lifecycle::LifecycleNode
   {
   public:
     LifecycleTalker()
     : rclcpp_lifecycle::LifecycleNode("lifecycle_talker")
     {
       RCLCPP_INFO(get_logger(), "Created, state: %s", get_current_state().label().c_str());
     }

     CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
     {
       publisher_ = create_publisher<std_msgs::msg::String>("chatter", 10);
       timer_ = create_wall_timer(1s, [this]() {publish();});
       RCLCPP_INFO(get_logger(), "on_configure: publisher and timer created");
       return CallbackReturn::SUCCESS;
     }

     CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
     {
       // Activate the managed entities (the LifecyclePublisher).
       LifecycleNode::on_activate(state);
       RCLCPP_INFO(get_logger(), "on_activate: publishing");
       return CallbackReturn::SUCCESS;
     }

     CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override
     {
       // Deactivate the managed entities.
       LifecycleNode::on_deactivate(state);
       RCLCPP_INFO(get_logger(), "on_deactivate: not publishing");
       return CallbackReturn::SUCCESS;
     }

     CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
     {
       timer_.reset();
       publisher_.reset();
       RCLCPP_INFO(get_logger(), "on_cleanup: publisher and timer destroyed");
       return CallbackReturn::SUCCESS;
     }

     CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override
     {
       timer_.reset();
       publisher_.reset();
       RCLCPP_INFO(get_logger(), "on_shutdown from state %s", state.label().c_str());
       return CallbackReturn::SUCCESS;
     }

   private:
     void publish()
     {
       std_msgs::msg::String msg;
       msg.data = "Hello " + std::to_string(count_++);
       if (publisher_->is_activated()) {
         RCLCPP_INFO(get_logger(), "Publishing: '%s'", msg.data.c_str());
       }
       // A LifecyclePublisher drops the message while it is not activated.
       publisher_->publish(msg);
     }

     rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr publisher_;
     rclcpp::TimerBase::SharedPtr timer_;
     size_t count_ = 0;
   };

   int main(int argc, char * argv[])
   {
     rclcpp::init(argc, argv);
     auto node = std::make_shared<LifecycleTalker>();
     rclcpp::spin(node->get_node_base_interface());
     rclcpp::shutdown();
     return 0;
   }

Some things to notice:

* The class derives from :cpp:class:`rclcpp_lifecycle::LifecycleNode` instead of ``rclcpp::Node``,
  and overrides the callbacks it needs.
  Every callback returns ``SUCCESS``, ``FAILURE`` or ``ERROR`` (see :doc:`user_guide`).
* ``create_publisher()`` on a lifecycle node returns a
  :cpp:class:`rclcpp_lifecycle::LifecyclePublisher`.
  The node activates and deactivates it in the base implementations of ``on_activate()`` and
  ``on_deactivate()``, so an override has to call ``LifecycleNode::on_activate(state)`` and
  ``LifecycleNode::on_deactivate(state)``.
* The executor spins ``node->get_node_base_interface()``: ``rclcpp::spin()`` has no overload that takes a
  ``LifecycleNode`` directly.

Add the dependencies to ``package.xml``:

.. code-block:: xml

   <depend>rclcpp</depend>
   <depend>rclcpp_lifecycle</depend>
   <depend>std_msgs</depend>

and link the executable in ``CMakeLists.txt``:

.. code-block:: cmake

   find_package(rclcpp REQUIRED)
   find_package(rclcpp_lifecycle REQUIRED)
   find_package(std_msgs REQUIRED)

   add_executable(lifecycle_talker src/lifecycle_talker.cpp)
   target_link_libraries(lifecycle_talker
     rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle ${std_msgs_TARGETS})

   install(TARGETS lifecycle_talker DESTINATION lib/${PROJECT_NAME})

The examples in this documentation are in a package called ``lifecycle_tutorial``.
Build it with ``colcon build`` and source ``install/setup.bash`` in every terminal.

Driving the node
----------------

Start the node in a first terminal:

.. code-block:: console

   $ ros2 run lifecycle_tutorial lifecycle_talker

In a second terminal, listen to ``/chatter``:

.. code-block:: console

   $ ros2 topic echo /chatter std_msgs/msg/String

Use a third terminal to change the node's state with `ros2lifecycle <https://docs.ros.org/en/rolling/p/ros2lifecycle/>`__.
The node is unconfigured, and only two transitions are possible:

.. code-block:: console

   $ ros2 lifecycle nodes
   /lifecycle_talker
   $ ros2 lifecycle get /lifecycle_talker
   unconfigured [1]
   $ ros2 lifecycle list /lifecycle_talker
   - configure [1]
   	Start: unconfigured
   	Goal: configuring
   - shutdown [5]
   	Start: unconfigured
   	Goal: shuttingdown

Configure it.
The publisher and the timer are created, but the node isn't active, so nothing is published:

.. code-block:: console

   $ ros2 lifecycle set /lifecycle_talker configure
   Transitioning successful
   $ ros2 lifecycle get /lifecycle_talker
   inactive [2]

Activate it, wait a few seconds, deactivate it, clean it up and shut it down:

.. code-block:: console

   $ ros2 lifecycle set /lifecycle_talker activate
   Transitioning successful
   $ ros2 lifecycle set /lifecycle_talker deactivate
   Transitioning successful
   $ ros2 lifecycle set /lifecycle_talker cleanup
   Transitioning successful
   $ ros2 lifecycle set /lifecycle_talker shutdown
   Transitioning successful
   $ ros2 lifecycle get /lifecycle_talker
   finalized [4]

The first terminal shows each callback, and the messages published while the node was active:

.. code-block:: text

   [INFO] [<time>] [lifecycle_talker]: Created, state: unconfigured
   [INFO] [<time>] [lifecycle_talker]: on_configure: publisher and timer created
   [WARN] [<time>] [LifecyclePublisher]: Trying to publish message on the topic '/chatter', but the publisher is not activated
   [INFO] [<time>] [lifecycle_talker]: on_activate: publishing
   [INFO] [<time>] [lifecycle_talker]: Publishing: 'Hello 4'
   [INFO] [<time>] [lifecycle_talker]: Publishing: 'Hello 5'
   [INFO] [<time>] [lifecycle_talker]: Publishing: 'Hello 6'
   [INFO] [<time>] [lifecycle_talker]: Publishing: 'Hello 7'
   [INFO] [<time>] [lifecycle_talker]: Publishing: 'Hello 8'
   [INFO] [<time>] [lifecycle_talker]: on_deactivate: not publishing
   [WARN] [<time>] [LifecyclePublisher]: Trying to publish message on the topic '/chatter', but the publisher is not activated
   [INFO] [<time>] [lifecycle_talker]: on_cleanup: publisher and timer destroyed
   [INFO] [<time>] [lifecycle_talker]: on_shutdown from state unconfigured
   [INFO] [<time>] [rclcpp]: signal_handler(signum=2)

The second terminal only receives the messages published while the node was active:

.. code-block:: text

   data: Hello 4
   ---
   data: Hello 5
   ---
   data: Hello 6
   ---

The timer kept running while the node was inactive: ``Hello 0`` to ``Hello 3`` were given to the publisher
before the node was activated, and it dropped them.
The publisher prints a warning the first time it drops a message, and again after each activation.
Timers are not managed by the lifecycle; see :ref:`managed-entities`.

A finalized node can't be configured again.
Stop it with Ctrl+C.

Where to go next
----------------

* :doc:`user_guide` explains the state machine, the return codes, the services and events, driving a node
  from code, components and shutdown.
* :doc:`reference` lists the classes, callbacks and services.
* The `ros2lifecycle documentation <https://docs.ros.org/en/rolling/p/ros2lifecycle/>`__ describes the ``ros2 lifecycle`` commands.
* The ``launch_ros`` documentation describes how to start lifecycle nodes and drive their transitions from
  launch files: `launch_ros <https://docs.ros.org/en/rolling/p/launch_ros/>`__.
* Lifecycle nodes can be composed like any other node: see :ref:`lifecycle-components` and the
  `rclcpp_components documentation <https://docs.ros.org/en/rolling/p/rclcpp_components/>`__.
