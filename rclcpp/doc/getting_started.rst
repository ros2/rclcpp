Getting started
===============

``rclcpp`` is the C++ client library of ROS 2.
It gives you nodes, publishers and subscriptions, services and clients, timers,
parameters, executors and the rest of the API you use to write a ROS 2 program in C++.

This page builds a first package with a publisher and a subscription.
The other pages of this guide cover the parts of the API you need next,
each with a small program you can build and run.

The ROS 2 documentation has step-by-step tutorials that explain the same steps in more detail:

* `Creating your first ROS 2 package <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Creating-Your-First-ROS2-Package.html>`__
* `Writing a simple publisher and subscriber (C++) <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Writing-A-Simple-Cpp-Publisher-And-Subscriber.html>`__
* `Writing a simple service and client (C++) <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Writing-A-Simple-Cpp-Service-And-Client.html>`__

Create a package
----------------

Create a workspace and an ``ament_cmake`` package that depends on ``rclcpp`` and ``std_msgs``:

.. code-block:: bash

   mkdir -p ~/ws/src
   cd ~/ws/src
   ros2 pkg create my_first_node --build-type ament_cmake --license Apache-2.0 --dependencies rclcpp std_msgs

``ros2 pkg create`` writes the ``package.xml`` with both dependencies and a ``CMakeLists.txt`` that finds them.

A publisher with a timer
------------------------

Save this as ``src/talker.cpp``.
The node publishes a ``std_msgs/msg/String`` on ``chatter`` every 500 ms:

.. code-block:: cpp

   #include <chrono>
   #include <memory>
   #include <string>

   #include "rclcpp/rclcpp.hpp"
   #include "std_msgs/msg/string.hpp"

   using namespace std::chrono_literals;

   class Talker : public rclcpp::Node
   {
   public:
     Talker()
     : Node("talker")
     {
       publisher_ = create_publisher<std_msgs::msg::String>("chatter", 10);
       timer_ = create_wall_timer(500ms, [this]() {
             std_msgs::msg::String msg;
             msg.data = "Hello " + std::to_string(count_++);
             RCLCPP_INFO(get_logger(), "Publishing: '%s'", msg.data.c_str());
             publisher_->publish(msg);
         });
     }

   private:
     rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
     rclcpp::TimerBase::SharedPtr timer_;
     size_t count_ = 0;
   };

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     rclcpp::spin(std::make_shared<Talker>());
     rclcpp::shutdown();
     return 0;
   }

``create_wall_timer()`` calls the lambda every 500 ms of real time.
``rclcpp::spin()`` runs the node's callbacks until you press :kbd:`Ctrl+C`.

A subscription
--------------

Save this as ``src/listener.cpp``:

.. code-block:: cpp

   #include <memory>

   #include "rclcpp/rclcpp.hpp"
   #include "std_msgs/msg/string.hpp"

   class Listener : public rclcpp::Node
   {
   public:
     Listener()
     : Node("listener")
     {
       subscription_ = create_subscription<std_msgs::msg::String>(
         "chatter", 10,
         [this](const std_msgs::msg::String & msg) {
           RCLCPP_INFO(get_logger(), "I heard: '%s'", msg.data.c_str());
         });
     }

   private:
     rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
   };

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     rclcpp::spin(std::make_shared<Listener>());
     rclcpp::shutdown();
     return 0;
   }

The ``10`` in ``create_publisher()`` and ``create_subscription()`` is the queue depth of the default QoS profile
(see :doc:`topics_and_qos`).

Build and run
-------------

Add the two programs to ``CMakeLists.txt``, before ``ament_package()``:

.. code-block:: cmake

   add_executable(talker src/talker.cpp)
   target_link_libraries(talker PUBLIC rclcpp::rclcpp ${std_msgs_TARGETS})

   add_executable(listener src/listener.cpp)
   target_link_libraries(listener PUBLIC rclcpp::rclcpp ${std_msgs_TARGETS})

   install(TARGETS talker listener
     DESTINATION lib/${PROJECT_NAME})

Build the package:

.. code-block:: bash

   cd ~/ws
   colcon build --packages-select my_first_node

Run the talker in one terminal:

.. code-block:: bash

   source ~/ws/install/setup.bash
   ros2 run my_first_node talker

.. code-block:: text

   [INFO] [talker]: Publishing: 'Hello 0'
   [INFO] [talker]: Publishing: 'Hello 1'
   [INFO] [talker]: Publishing: 'Hello 2'
   [INFO] [talker]: Publishing: 'Hello 3'

And the listener in another:

.. code-block:: bash

   source ~/ws/install/setup.bash
   ros2 run my_first_node listener

.. code-block:: text

   [INFO] [listener]: I heard: 'Hello 2'
   [INFO] [listener]: I heard: 'Hello 3'
   [INFO] [listener]: I heard: 'Hello 4'

The listener only receives what is published after it starts, which is why it begins at ``Hello 2``.

.. note::

   The outputs in this guide were captured with
   ``RCUTILS_CONSOLE_OUTPUT_FORMAT='[{severity}] [{name}]: {message}'``, which leaves out the time stamp.

Stop both with :kbd:`Ctrl+C`.

Next steps
----------

* :doc:`nodes_and_executors`: node options, executors, callback groups, and calling a service from a callback.
* :doc:`parameters`: declaring parameters and reacting to changes.
* :doc:`topics_and_qos`: QoS and its events, generic and serialized messages, type adaptation, intra-process
  communication and wait sets.
* :doc:`time_and_logging`: timers, ROS time and simulated time, and the logging macros.
* :doc:`reference`: the main classes, with links to the C++ API.

The related packages have their own documentation:
`rclcpp_action <https://docs.ros.org/en/rolling/p/rclcpp_action/>`__ (actions),
`rclcpp_components <https://docs.ros.org/en/rolling/p/rclcpp_components/>`__ (nodes loaded at run time) and
`rclcpp_lifecycle <https://docs.ros.org/en/rolling/p/rclcpp_lifecycle/>`__ (managed nodes).
