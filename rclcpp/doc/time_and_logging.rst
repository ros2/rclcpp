Time and logging
================

Timers and clocks
-----------------

A node has two kinds of timers:

``create_wall_timer()``
  Uses the steady clock of the computer: it always follows real time.

``create_timer()``
  Uses the node's clock, which is ROS time.
  ROS time is the system time, unless the node's ``use_sim_time`` parameter is ``true``:
  then it follows the time published on ``/clock``, for example by a simulator or by ``ros2 bag play --clock``.

``node->now()`` returns the current ROS time.
This node has one timer of each kind, both every second:

.. code-block:: cpp

   // A wall timer and a ROS-time timer, both every second.
   // With use_sim_time:=true the ROS timer follows /clock.
   #include <chrono>
   #include <memory>

   #include "rclcpp/rclcpp.hpp"

   using namespace std::chrono_literals;

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     auto node = std::make_shared<rclcpp::Node>("timers");
     auto steady = std::chrono::steady_clock::now();
     auto elapsed = [steady]() {
         return std::chrono::duration<double>(std::chrono::steady_clock::now() - steady).count();
       };

     auto wall = node->create_wall_timer(1s, [&]() {
           RCLCPP_INFO(node->get_logger(), "wall timer  at %5.2f s (ROS time %.1f)",
           elapsed(), node->now().seconds());
         });
     auto ros = node->create_timer(1s, [&]() {
           RCLCPP_INFO(node->get_logger(), "ROS timer   at %5.2f s (ROS time %.1f)",
           elapsed(), node->now().seconds());
         });

     rclcpp::spin(node);
     rclcpp::shutdown();
     return 0;
   }

With the system clock both timers fire every second, and ROS time is the current date in seconds:

.. code-block:: bash

   ros2 run rclcpp_guide timers

.. code-block:: text

   [INFO] [timers]: ROS timer   at  1.00 s (ROS time 1797592994.2)
   [INFO] [timers]: wall timer  at  1.00 s (ROS time 1797592994.2)
   [INFO] [timers]: ROS timer   at  2.00 s (ROS time 1797592995.2)
   [INFO] [timers]: wall timer  at  2.00 s (ROS time 1797592995.2)

To try simulated time, this program publishes ``/clock`` four times faster than real time, starting at 0:

.. code-block:: cpp

   // Publish /clock running 4 times faster than real time, starting at 0.
   #include <chrono>
   #include <memory>

   #include "rclcpp/rclcpp.hpp"
   #include "rosgraph_msgs/msg/clock.hpp"

   using namespace std::chrono_literals;

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     auto node = std::make_shared<rclcpp::Node>("clock_publisher");
     auto pub = node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
     int64_t sim_ns = 0;
     auto timer = node->create_wall_timer(10ms, [&]() {
           sim_ns += 40000000;  // 10 ms of real time = 40 ms of simulated time
           rosgraph_msgs::msg::Clock msg;
           msg.clock = rclcpp::Time(sim_ns);
           pub->publish(msg);
         });
     rclcpp::spin(node);
     rclcpp::shutdown();
     return 0;
   }

Run it in one terminal:

.. code-block:: bash

   ros2 run rclcpp_guide clock_publisher

And the timers with ``use_sim_time`` in another:

.. code-block:: bash

   ros2 run rclcpp_guide timers --ros-args -p use_sim_time:=true

.. code-block:: text

   [INFO] [timers]: ROS timer   at  0.11 s (ROS time 4.4)
   [INFO] [timers]: ROS timer   at  0.25 s (ROS time 5.0)
   [INFO] [timers]: ROS timer   at  0.50 s (ROS time 6.0)
   [INFO] [timers]: ROS timer   at  0.75 s (ROS time 7.0)
   [INFO] [timers]: wall timer  at  1.00 s (ROS time 8.0)
   [INFO] [timers]: ROS timer   at  1.00 s (ROS time 8.0)
   [INFO] [timers]: ROS timer   at  1.25 s (ROS time 9.0)
   [INFO] [timers]: ROS timer   at  1.50 s (ROS time 10.0)
   [INFO] [timers]: ROS timer   at  1.75 s (ROS time 11.0)
   [INFO] [timers]: wall timer  at  2.00 s (ROS time 12.0)

The ROS timer now fires every simulated second, which is every 0.25 s of real time.
The wall timer still fires every real second.
Until the first ``/clock`` message arrives, ROS time is 0.
When it jumps to the current simulated time, the ROS timer fires once straight away.

Logging
-------

Every node has a logger, ``node->get_logger()``, named after the node.
The ``RCLCPP_DEBUG``, ``RCLCPP_INFO``, ``RCLCPP_WARN``, ``RCLCPP_ERROR`` and ``RCLCPP_FATAL`` macros take a logger
and a ``printf``-style format.
Variants of each macro filter the messages:

.. code-block:: cpp

   // The logging macros that filter messages.
   #include <chrono>
   #include <memory>
   #include <thread>

   #include "rclcpp/rclcpp.hpp"

   using namespace std::chrono_literals;

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     auto node = std::make_shared<rclcpp::Node>("logging");
     auto logger = node->get_logger();
     auto clock = node->get_clock();

     for (int i = 0; i < 5; ++i) {
       RCLCPP_INFO_ONCE(logger, "ONCE: only the first time (i=%d)", i);
       RCLCPP_INFO_SKIPFIRST(logger, "SKIPFIRST: every time but the first (i=%d)", i);
       RCLCPP_INFO_EXPRESSION(logger, i % 2 == 0, "EXPRESSION: when i is even (i=%d)", i);
       RCLCPP_INFO_THROTTLE(logger, *clock, 1000, "THROTTLE: at most once per second (i=%d)", i);
       RCLCPP_INFO_STREAM(logger, "STREAM: i=" << i);
       RCLCPP_DEBUG(logger, "DEBUG: hidden unless the level is debug (i=%d)", i);
       std::this_thread::sleep_for(400ms);
     }
     rclcpp::shutdown();
     return 0;
   }

.. code-block:: bash

   ros2 run rclcpp_guide logging

.. code-block:: text

   [INFO] [logging]: ONCE: only the first time (i=0)
   [INFO] [logging]: EXPRESSION: when i is even (i=0)
   [INFO] [logging]: THROTTLE: at most once per second (i=0)
   [INFO] [logging]: STREAM: i=0
   [INFO] [logging]: SKIPFIRST: every time but the first (i=1)
   [INFO] [logging]: STREAM: i=1
   [INFO] [logging]: SKIPFIRST: every time but the first (i=2)
   [INFO] [logging]: EXPRESSION: when i is even (i=2)
   [INFO] [logging]: STREAM: i=2
   [INFO] [logging]: SKIPFIRST: every time but the first (i=3)
   [INFO] [logging]: THROTTLE: at most once per second (i=3)
   [INFO] [logging]: STREAM: i=3
   [INFO] [logging]: SKIPFIRST: every time but the first (i=4)
   [INFO] [logging]: EXPRESSION: when i is even (i=4)
   [INFO] [logging]: STREAM: i=4

The loop runs 5 times, 400 ms apart, so the throttled message is printed at the start and again 1.2 s later.
The ``DEBUG`` message is hidden, because the default level is ``INFO``.
Lower the level of this node's logger from the command line:

.. code-block:: bash

   ros2 run rclcpp_guide logging --ros-args --log-level logging:=debug

.. code-block:: text

   [DEBUG] [logging]: DEBUG: hidden unless the level is debug (i=0)
   [DEBUG] [logging]: DEBUG: hidden unless the level is debug (i=1)

The output format, levels and log files are configured outside the code; see
`About logging <https://docs.ros.org/en/rolling/ROS-Framework/nodes/About-Logging/About-Logging.html>`__.

