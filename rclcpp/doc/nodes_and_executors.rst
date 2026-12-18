Nodes and executors
===================

A node is the unit of a ROS 2 program: it owns the publishers, subscriptions, services, clients,
timers and parameters.
An executor runs the callbacks of one or more nodes.
Callback groups decide which callbacks may run at the same time.

.. image:: images/executor.png
   :alt: An executor runs nodes; each node has callback groups; each group holds subscriptions, timers, services and clients

The example package
-------------------

The programs on these pages are in one package, ``rclcpp_guide``.
Its ``package.xml`` depends on the message packages the examples use:

.. code-block:: xml

   <?xml version="1.0"?>
   <?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
   <package format="3">
     <name>rclcpp_guide</name>
     <version>0.0.0</version>
     <description>Examples for the rclcpp user guide</description>
     <maintainer email="user@example.com">user</maintainer>
     <license>Apache-2.0</license>

     <buildtool_depend>ament_cmake</buildtool_depend>

     <depend>example_interfaces</depend>
     <depend>rclcpp</depend>
     <depend>rosgraph_msgs</depend>
     <depend>std_msgs</depend>

     <export>
       <build_type>ament_cmake</build_type>
     </export>
   </package>

and its ``CMakeLists.txt`` builds one executable per file in ``src/``:

.. code-block:: cmake

   cmake_minimum_required(VERSION 3.20)
   project(rclcpp_guide)

   if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
     add_compile_options(-Wall -Wextra -Wpedantic)
   endif()

   find_package(ament_cmake REQUIRED)
   find_package(example_interfaces REQUIRED)
   find_package(rclcpp REQUIRED)
   find_package(rosgraph_msgs REQUIRED)
   find_package(std_msgs REQUIRED)

   set(programs
     node_options
     callback_groups
     parameters
     parameter_watcher
     qos_events
     timers
     clock_publisher
     add_two_ints_server
     add_two_ints_client
     client_in_callback
     generic_echo
     serialized_publisher
     type_adapter
     intra_process
     wait_set
     logging
   )
   foreach(program ${programs})
     add_executable(${program} src/${program}.cpp)
     target_link_libraries(${program} PUBLIC
       rclcpp::rclcpp
       ${example_interfaces_TARGETS}
       ${rosgraph_msgs_TARGETS}
       ${std_msgs_TARGETS})
   endforeach()

   install(TARGETS ${programs} DESTINATION lib/${PROJECT_NAME})

   ament_package()

Build it like any other package, then source ``install/setup.bash`` in every terminal you use:

.. code-block:: bash

   cd ~/ws
   colcon build --packages-select rclcpp_guide
   source install/setup.bash

Node options
------------

``rclcpp::NodeOptions`` configures a node when it is created.
This program creates four nodes with different options and prints what changed:

.. code-block:: cpp

   // Create nodes with different rclcpp::NodeOptions and print what changed.
   #include <memory>
   #include <string>

   #include "rclcpp/rclcpp.hpp"
   #include "std_msgs/msg/string.hpp"

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);

     // 1. Parameter overrides: the value is used when the parameter is declared.
     auto options = rclcpp::NodeOptions()
       .parameter_overrides({{"speed", 2.5}});
     auto node = std::make_shared<rclcpp::Node>("configured", options);
     double speed = node->declare_parameter("speed", 1.0);
     RCLCPP_INFO(node->get_logger(), "speed = %.1f (default was 1.0)", speed);

     // 2. Node-specific arguments: rename the node and remap a topic.
     auto remapped = std::make_shared<rclcpp::Node>(
       "original_name",
       rclcpp::NodeOptions().arguments(
         {"--ros-args", "-r", "__node:=renamed", "-r", "chatter:=news"}));
     auto pub = remapped->create_publisher<std_msgs::msg::String>("chatter", 10);
     RCLCPP_INFO(
       remapped->get_logger(), "node name: %s, publishes on: %s",
       remapped->get_fully_qualified_name(), pub->get_topic_name());

     // 3. Without parameter services, other nodes can't get or set parameters.
     //    The type description service is turned off with a parameter instead.
     for (bool type_description : {true, false}) {
       auto quiet = std::make_shared<rclcpp::Node>(
         "quiet", rclcpp::NodeOptions()
         .start_parameter_services(false)
         .parameter_overrides({{"start_type_description_service", type_description}}));
       std::string names;
       for (const auto & [name, types] : quiet->get_service_names_and_types_by_node("quiet", "/")) {
         names += " " + name;
       }
       RCLCPP_INFO(
         quiet->get_logger(), "start_type_description_service=%s, services:%s",
         type_description ? "true" : "false", names.empty() ? " none" : names.c_str());
     }

     // 4. Intra-process communication is off unless you enable it.
     auto ipc = std::make_shared<rclcpp::Node>(
       "ipc", rclcpp::NodeOptions().use_intra_process_comms(true));
     RCLCPP_INFO(
       ipc->get_logger(), "intra-process enabled: %s",
       ipc->get_node_options().use_intra_process_comms() ? "true" : "false");

     rclcpp::shutdown();
     return 0;
   }

.. code-block:: bash

   ros2 run rclcpp_guide node_options

.. code-block:: text

   [INFO] [configured]: speed = 2.5 (default was 1.0)
   [INFO] [renamed]: node name: /renamed, publishes on: /news
   [INFO] [quiet]: start_type_description_service=true, services: /quiet/get_type_description
   [INFO] [quiet]: start_type_description_service=false, services: none
   [INFO] [ipc]: intra-process enabled: true

* ``parameter_overrides()`` gives a parameter its value; the value passed to ``declare_parameter()`` is only the default.
* ``arguments()`` takes the same ``--ros-args`` as the command line, but only for this node.
  Here they rename the node and remap ``chatter`` to ``news``.
* ``start_parameter_services(false)`` removes the services other nodes use to get and set parameters
  (``ros2 param`` won't work on this node).
  Every node also offers ``~/get_type_description``; it is turned off with the ``start_type_description_service``
  parameter, not with a node option.
* ``use_intra_process_comms(true)`` is explained in :doc:`topics_and_qos`.

Executors
---------

``rclcpp::spin(node)`` creates a ``SingleThreadedExecutor``, adds the node and spins it.
To run several nodes in one process, or to use more threads, create the executor yourself:

.. code-block:: cpp

   rclcpp::executors::MultiThreadedExecutor executor;
   executor.add_node(node_a);
   executor.add_node(node_b);
   executor.spin();

``rclcpp`` provides these executors:

``SingleThreadedExecutor``
  Runs one callback at a time, in the thread that calls ``spin()``.

``MultiThreadedExecutor``
  Runs callbacks in a pool of threads: by default one per CPU core, and at least two.
  Which callbacks may run at the same time depends on their callback groups.

``EventsCBGExecutor``
  An event-driven executor that respects callback groups.
  Like the ``MultiThreadedExecutor``, it uses one thread per CPU core by default;
  pass ``number_of_threads = 1`` to its constructor for a single thread.

``rclcpp::experimental::executors::EventsExecutor`` is deprecated: its deprecation message recommends the
``EventsCBGExecutor`` in single-threaded mode instead.

`About executors <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/About-Executors/About-Executors.html>`__
in the ROS 2 documentation explains how executors pick the next callback.

Callback groups
---------------

Every callback belongs to a callback group.
If you don't pass one, it goes into the node's default group, which is *mutually exclusive*:
its callbacks never run at the same time, even with a multi-threaded executor.
Callbacks in a *reentrant* group may run at the same time, also with themselves.

This node has two timers in one group, and each callback takes 300 ms.
The first argument chooses the executor, the second the type of group:

.. code-block:: cpp

   // Two timers that each take 300 ms, run by a chosen executor in a chosen
   // kind of callback group. Usage: callback_groups <single|multi|events_cbg> <exclusive|reentrant>
   #include <chrono>
   #include <memory>
   #include <string>
   #include <thread>

   #include "rclcpp/rclcpp.hpp"

   using namespace std::chrono_literals;

   class Worker : public rclcpp::Node
   {
   public:
     explicit Worker(rclcpp::CallbackGroupType type)
     : Node("worker"), start_(std::chrono::steady_clock::now())
     {
       group_ = create_callback_group(type);
       timer_a_ = create_wall_timer(1s, [this]() {work("A");}, group_);
       timer_b_ = create_wall_timer(1s, [this]() {work("B");}, group_);
     }

   private:
     void work(const std::string & name)
     {
       RCLCPP_INFO(get_logger(), "[%6.3f] %s start", now_s(), name.c_str());
       std::this_thread::sleep_for(300ms);
       RCLCPP_INFO(get_logger(), "[%6.3f] %s end", now_s(), name.c_str());
     }

     double now_s() const
     {
       return std::chrono::duration<double>(std::chrono::steady_clock::now() - start_).count();
     }

     std::chrono::steady_clock::time_point start_;
     rclcpp::CallbackGroup::SharedPtr group_;
     rclcpp::TimerBase::SharedPtr timer_a_;
     rclcpp::TimerBase::SharedPtr timer_b_;
   };

   int main(int argc, char ** argv)
   {
     auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
     const std::string executor_name = args.size() > 1 ? args[1] : "single";
     const std::string group_name = args.size() > 2 ? args[2] : "exclusive";

     auto type = group_name == "reentrant" ?
       rclcpp::CallbackGroupType::Reentrant : rclcpp::CallbackGroupType::MutuallyExclusive;
     auto node = std::make_shared<Worker>(type);

     std::shared_ptr<rclcpp::Executor> executor;
     if (executor_name == "multi") {
       executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
     } else if (executor_name == "events_cbg") {
       executor = std::make_shared<rclcpp::executors::EventsCBGExecutor>();
     } else {
       executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
     }
     executor->add_node(node);
     executor->spin();
     rclcpp::shutdown();
     return 0;
   }

With a single-threaded executor, the callbacks always run one after the other:

.. code-block:: bash

   ros2 run rclcpp_guide callback_groups single exclusive

.. code-block:: text

   [INFO] [worker]: [ 1.003] B start
   [INFO] [worker]: [ 1.304] B end
   [INFO] [worker]: [ 1.304] A start
   [INFO] [worker]: [ 1.604] A end

A multi-threaded executor doesn't change that while the timers share a mutually exclusive group:

.. code-block:: bash

   ros2 run rclcpp_guide callback_groups multi exclusive

.. code-block:: text

   [INFO] [worker]: [ 1.000] B start
   [INFO] [worker]: [ 1.300] B end
   [INFO] [worker]: [ 1.301] A start
   [INFO] [worker]: [ 1.601] A end

With a reentrant group, both callbacks run at the same time:

.. code-block:: bash

   ros2 run rclcpp_guide callback_groups multi reentrant

.. code-block:: text

   [INFO] [worker]: [ 1.000] B start
   [INFO] [worker]: [ 1.000] A start
   [INFO] [worker]: [ 1.300] B end
   [INFO] [worker]: [ 1.300] A end

The ``EventsCBGExecutor`` gives the same result:

.. code-block:: bash

   ros2 run rclcpp_guide callback_groups events_cbg reentrant

.. code-block:: text

   [INFO] [worker]: [ 1.000] A start
   [INFO] [worker]: [ 1.000] B start
   [INFO] [worker]: [ 1.300] A end
   [INFO] [worker]: [ 1.300] B end

A common pattern is one mutually exclusive group per resource: callbacks that use the same data share a group,
and independent ones go into different groups.
See `Using callback groups <https://docs.ros.org/en/rolling/ROS-Framework/nodes/Working-with-nodes/Using-callback-groups.html>`__
for more examples.

Services and clients
--------------------

A service server answers each request in a callback:

.. code-block:: cpp

   #include <memory>

   #include "example_interfaces/srv/add_two_ints.hpp"
   #include "rclcpp/rclcpp.hpp"

   using AddTwoInts = example_interfaces::srv::AddTwoInts;

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     auto node = std::make_shared<rclcpp::Node>("add_two_ints_server");
     auto service = node->create_service<AddTwoInts>(
       "add_two_ints",
       [&node](const std::shared_ptr<AddTwoInts::Request> request,
       std::shared_ptr<AddTwoInts::Response> response) {
         response->sum = request->a + request->b;
         RCLCPP_INFO(node->get_logger(), "%ld + %ld = %ld", request->a, request->b, response->sum);
       });
     rclcpp::spin(node);
     rclcpp::shutdown();
     return 0;
   }

From ``main()``, a client sends the request with ``async_send_request()`` and spins until the future is ready:

.. code-block:: cpp

   // Call the service from main() and wait for the result by spinning.
   #include <chrono>
   #include <memory>

   #include "example_interfaces/srv/add_two_ints.hpp"
   #include "rclcpp/rclcpp.hpp"

   using namespace std::chrono_literals;
   using AddTwoInts = example_interfaces::srv::AddTwoInts;

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     auto node = std::make_shared<rclcpp::Node>("add_two_ints_client");
     auto client = node->create_client<AddTwoInts>("add_two_ints");

     if (!client->wait_for_service(5s)) {
       RCLCPP_ERROR(node->get_logger(), "service not available");
       return 1;
     }

     auto request = std::make_shared<AddTwoInts::Request>();
     request->a = 2;
     request->b = 3;
     auto future = client->async_send_request(request);

     if (rclcpp::spin_until_future_complete(node, future, 5s) ==
       rclcpp::FutureReturnCode::SUCCESS)
     {
       RCLCPP_INFO(node->get_logger(), "sum: %ld", future.get()->sum);
     } else {
       RCLCPP_ERROR(node->get_logger(), "no response");
     }
     rclcpp::shutdown();
     return 0;
   }

Start the server in one terminal:

.. code-block:: bash

   ros2 run rclcpp_guide add_two_ints_server

and the client in another:

.. code-block:: bash

   ros2 run rclcpp_guide add_two_ints_client

.. code-block:: text

   [INFO] [add_two_ints_client]: sum: 5

Calling a service from a callback
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Inside a callback you can't spin the node again, and waiting on the future can block forever:
the response is processed by the executor, and the executor is busy running your callback.
This node calls the service from a timer in three ways:

.. code-block:: cpp

   // Call a service from a timer callback in three ways.
   // Usage: client_in_callback <wait|callback|groups>
   #include <chrono>
   #include <memory>
   #include <string>

   #include "example_interfaces/srv/add_two_ints.hpp"
   #include "rclcpp/rclcpp.hpp"

   using namespace std::chrono_literals;
   using AddTwoInts = example_interfaces::srv::AddTwoInts;

   class Caller : public rclcpp::Node
   {
   public:
     explicit Caller(const std::string & mode)
     : Node("caller"), mode_(mode)
     {
       // With "groups", the client gets its own callback group, so a second
       // thread of a MultiThreadedExecutor can process the response.
       if (mode_ == "groups") {
         client_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
       }
       client_ = create_client<AddTwoInts>("add_two_ints", rclcpp::ServicesQoS(), client_group_);
       timer_ = create_wall_timer(1s, [this]() {call();});
     }

   private:
     void call()
     {
       auto request = std::make_shared<AddTwoInts::Request>();
       request->a = 1;
       request->b = ++count_;

       if (mode_ == "callback") {
         // Don't wait: the executor calls this lambda when the response arrives.
         client_->async_send_request(
           request, [this](rclcpp::Client<AddTwoInts>::SharedFuture future) {
             RCLCPP_INFO(get_logger(), "response: %ld", future.get()->sum);
           });
         return;
       }

       // "wait" and "groups": block this callback until the response arrives.
       auto future = client_->async_send_request(request).future.share();
       if (future.wait_for(2s) == std::future_status::ready) {
         RCLCPP_INFO(get_logger(), "response: %ld", future.get()->sum);
       } else {
         RCLCPP_ERROR(get_logger(), "timed out waiting for the response");
       }
     }

     std::string mode_;
     int64_t count_ = 0;
     rclcpp::CallbackGroup::SharedPtr client_group_;
     rclcpp::Client<AddTwoInts>::SharedPtr client_;
     rclcpp::TimerBase::SharedPtr timer_;
   };

   int main(int argc, char ** argv)
   {
     auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
     const std::string mode = args.size() > 1 ? args[1] : "wait";
     auto node = std::make_shared<Caller>(mode);
     if (mode == "groups") {
       rclcpp::executors::MultiThreadedExecutor executor;
       executor.add_node(node);
       executor.spin();
     } else {
       rclcpp::executors::SingleThreadedExecutor executor;
       executor.add_node(node);
       executor.spin();
     }
     rclcpp::shutdown();
     return 0;
   }

With the server running in another terminal, waiting inside the callback of a single-threaded executor never
gets the response.
The server answers every request, but the response is only processed after the callback returns:

.. code-block:: bash

   ros2 run rclcpp_guide client_in_callback wait

.. code-block:: text

   [ERROR] [caller]: timed out waiting for the response
   [ERROR] [caller]: timed out waiting for the response

Passing a callback to ``async_send_request()`` doesn't wait at all.
The executor calls it when the response arrives:

.. code-block:: bash

   ros2 run rclcpp_guide client_in_callback callback

.. code-block:: text

   [INFO] [caller]: response: 2
   [INFO] [caller]: response: 3
   [INFO] [caller]: response: 4

If you do need to wait, put the client in its own callback group and use a multi-threaded executor,
so another thread can process the response:

.. code-block:: bash

   ros2 run rclcpp_guide client_in_callback groups

.. code-block:: text

   [INFO] [caller]: response: 2
   [INFO] [caller]: response: 3
   [INFO] [caller]: response: 4
