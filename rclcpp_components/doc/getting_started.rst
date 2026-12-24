Getting started
===============

A *component* is a node that is built into a shared library instead of an
executable. A *container* process loads components at runtime and spins them
with an executor. Several components in the same container can talk to each
other with intra-process communication, without serializing messages.

``rclcpp_components`` provides:

* the ``RCLCPP_COMPONENTS_REGISTER_NODE`` macro, which exports a node class
  from its library;
* the ``rclcpp_components_register_node`` and
  ``rclcpp_components_register_nodes`` CMake macros, which register the class
  in the ament index (and can generate a standalone executable);
* the ``component_container`` executable, which loads components on request;
* the ``rclcpp_components::ComponentManager`` class, to write your own
  container.

.. image:: images/loading.png
   :alt: ros2 component load asks the ComponentManager node of a container to
         load a plugin. The manager looks the plugin up in the ament index,
         loads the library with class_loader, creates the node with the
         exported factory and adds it to its executor.

The command line tool to load, unload and list components is documented in
`ros2component <https://docs.ros.org/en/rolling/p/ros2component/>`__, and
loading components from launch files in
`launch_ros <https://docs.ros.org/en/rolling/p/launch_ros/>`__.

Write a component
-----------------

Create a package with a talker and a listener component:

.. code-block:: console

   $ mkdir -p ~/ws/src && cd ~/ws/src
   $ ros2 pkg create comp_tutorial --build-type ament_cmake --dependencies rclcpp rclcpp_components std_msgs

A component is an ``rclcpp::Node`` subclass with two requirements:

* a constructor that takes a single ``const rclcpp::NodeOptions &`` and passes
  it to the ``Node`` constructor, so the container can set the name, namespace,
  parameters, remappings and intra-process option;
* ``RCLCPP_COMPONENTS_REGISTER_NODE(<fully qualified class name>)`` in exactly
  one source file of the library.

It has no ``main()``. ``src/talker.cpp``:

.. code-block:: cpp

   #include <chrono>
   #include <memory>
   #include <string>

   #include "rclcpp/rclcpp.hpp"
   #include "std_msgs/msg/string.hpp"

   namespace comp_tutorial
   {

   class Talker : public rclcpp::Node
   {
   public:
     // A component must have a constructor that takes rclcpp::NodeOptions.
     explicit Talker(const rclcpp::NodeOptions & options)
     : Node("talker", options)
     {
       message_ = declare_parameter("message", "Hello");
       pub_ = create_publisher<std_msgs::msg::String>("chatter", 10);
       timer_ = create_wall_timer(
         std::chrono::seconds(1), [this]() {
           auto msg = std::make_unique<std_msgs::msg::String>();
           msg->data = message_ + " " + std::to_string(count_++);
           RCLCPP_INFO(
             get_logger(), "Publishing '%s' (address %p)",
             msg->data.c_str(), static_cast<void *>(msg.get()));
           pub_->publish(std::move(msg));
         });
     }

   private:
     std::string message_;
     size_t count_ = 0;
     rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
     rclcpp::TimerBase::SharedPtr timer_;
   };

   }  // namespace comp_tutorial

   #include "rclcpp_components/register_node_macro.hpp"

   // Export the class so that it can be found and loaded at runtime.
   RCLCPP_COMPONENTS_REGISTER_NODE(comp_tutorial::Talker)

``src/listener.cpp``:

.. code-block:: cpp

   #include <memory>

   #include "rclcpp/rclcpp.hpp"
   #include "std_msgs/msg/string.hpp"

   namespace comp_tutorial
   {

   class Listener : public rclcpp::Node
   {
   public:
     explicit Listener(const rclcpp::NodeOptions & options)
     : Node("listener", options)
     {
       sub_ = create_subscription<std_msgs::msg::String>(
         "chatter", 10,
         [this](std_msgs::msg::String::UniquePtr msg) {
           RCLCPP_INFO(
             get_logger(), "I heard '%s' (address %p)",
             msg->data.c_str(), static_cast<void *>(msg.get()));
         });
     }

   private:
     rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
   };

   }  // namespace comp_tutorial

   #include "rclcpp_components/register_node_macro.hpp"

   RCLCPP_COMPONENTS_REGISTER_NODE(comp_tutorial::Listener)

The talker publishes ``std::unique_ptr`` messages and prints their address, so
you can check later whether the listener gets the same object (see
:ref:`intra-process`).

Register the components
-----------------------

Build each component as a ``SHARED`` library and register it in
``CMakeLists.txt``:

.. code-block:: cmake

   cmake_minimum_required(VERSION 3.20)
   project(comp_tutorial)

   find_package(ament_cmake REQUIRED)
   find_package(rclcpp REQUIRED)
   find_package(rclcpp_components REQUIRED)
   find_package(std_msgs REQUIRED)

   # One shared library per component.
   add_library(talker_component SHARED src/talker.cpp)
   target_link_libraries(talker_component PRIVATE
     rclcpp::rclcpp rclcpp_components::component ${std_msgs_TARGETS})
   # Register the component and generate a standalone executable for it.
   rclcpp_components_register_node(talker_component
     PLUGIN "comp_tutorial::Talker"
     EXECUTABLE talker)

   add_library(listener_component SHARED src/listener.cpp)
   target_link_libraries(listener_component PRIVATE
     rclcpp::rclcpp rclcpp_components::component ${std_msgs_TARGETS})
   # Register the component only: no standalone executable.
   rclcpp_components_register_nodes(listener_component "comp_tutorial::Listener")

   # A container of your own, with a two-thread executor.
   add_executable(my_container src/my_container.cpp)
   target_link_libraries(my_container PRIVATE rclcpp::rclcpp rclcpp_components::component_manager)
   install(TARGETS my_container DESTINATION lib/${PROJECT_NAME})

   install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

   install(TARGETS talker_component listener_component
     ARCHIVE DESTINATION lib
     LIBRARY DESTINATION lib
     RUNTIME DESTINATION bin)

   ament_package()

* ``rclcpp_components_register_node()`` registers ``comp_tutorial::Talker``
  and also generates a ``talker`` executable that runs it on its own.
* ``rclcpp_components_register_nodes()`` only registers
  ``comp_tutorial::Listener``.
* The libraries must be installed, so the container can load them.
* This ``CMakeLists.txt`` also builds ``my_container`` and installs a launch
  file; both are explained in :doc:`tutorials`.

Build it:

.. code-block:: console

   $ cd ~/ws
   $ colcon build --packages-select comp_tutorial
   $ source install/setup.bash

Registration writes one line per component to the ament index:

.. code-block:: console

   $ cat install/comp_tutorial/share/ament_index/resource_index/rclcpp_components/comp_tutorial
   comp_tutorial::Talker;lib/libtalker_component.so
   comp_tutorial::Listener;lib/liblistener_component.so

and ``ros2 component types`` lists them:

.. code-block:: console

   $ ros2 component types
   ...
   comp_tutorial
     comp_tutorial::Talker
     comp_tutorial::Listener
   ...

Load the components into a container
------------------------------------

Start an empty container in a first terminal:

.. code-block:: console

   $ ros2 run rclcpp_components component_container

In a second terminal, load the talker and then the listener:

.. code-block:: console

   $ ros2 component load /ComponentManager comp_tutorial comp_tutorial::Talker
   Loaded component 1 into '/ComponentManager' container node as '/talker'
   $ ros2 component load /ComponentManager comp_tutorial comp_tutorial::Listener
   Loaded component 2 into '/ComponentManager' container node as '/listener'

``/ComponentManager`` is the name of the container node. The first terminal
shows how the container loads each library and the two components talking:

.. code-block:: text

   [INFO] [1797592849.399465494] [ComponentManager]: Load Library: ~/ws/install/comp_tutorial/lib/libtalker_component.so
   [INFO] [1797592849.400030571] [ComponentManager]: Found class: rclcpp_components::NodeFactoryTemplate<comp_tutorial::Talker>
   [INFO] [1797592849.400041301] [ComponentManager]: Instantiate class: rclcpp_components::NodeFactoryTemplate<comp_tutorial::Talker>
   [INFO] [1797592850.403741185] [talker]: Publishing 'Hello 0' (address 0x61b16245d9f0)
   [INFO] [1797592850.663302686] [ComponentManager]: Load Library: ~/ws/install/comp_tutorial/lib/liblistener_component.so
   [INFO] [1797592850.664265767] [ComponentManager]: Found class: rclcpp_components::NodeFactoryTemplate<comp_tutorial::Listener>
   [INFO] [1797592850.664287431] [ComponentManager]: Instantiate class: rclcpp_components::NodeFactoryTemplate<comp_tutorial::Listener>
   [INFO] [1797592851.403669974] [talker]: Publishing 'Hello 1' (address 0x61b16245da50)
   [INFO] [1797592851.403933321] [listener]: I heard 'Hello 1' (address 0x61b162461fb0)
   [INFO] [1797592852.403670820] [talker]: Publishing 'Hello 2' (address 0x61b16245da50)
   [INFO] [1797592852.403808159] [listener]: I heard 'Hello 2' (address 0x61b162461fb0)

List what is loaded:

.. code-block:: console

   $ ros2 component list
   /ComponentManager
     1  /talker
     2  /listener

Press :kbd:`Ctrl+C` in the first terminal to stop the container and its
components.

Run a component on its own
--------------------------

``rclcpp_components_register_node()`` generated a ``talker`` executable that
loads the same library and spins the component with a
``SingleThreadedExecutor``. It takes the usual ``--ros-args``:

.. code-block:: console

   $ ros2 run comp_tutorial talker --ros-args -p message:=Hola -r chatter:=news
   [INFO] [1797592874.739642590] [talker]: Publishing 'Hola 0' (address 0x5cf526fe0730)
   [INFO] [1797592875.739579438] [talker]: Publishing 'Hola 1' (address 0x5cf526fe0730)
   [INFO] [1797592876.739576562] [talker]: Publishing 'Hola 2' (address 0x5cf526fe0730)

In a second terminal:

.. code-block:: console

   $ ros2 topic echo --once /news
   data: Hola 1
   ---

Next steps
----------

* :doc:`tutorials`: the CMake macros in detail, container options, loading
  with parameters and remappings, intra-process communication, writing your
  own container, launch files and common errors.
* :doc:`reference`: macros, executables and services.
* `rclcpp <https://docs.ros.org/en/rolling/p/rclcpp/>`__ for nodes and
  executors, and
  `rclcpp_lifecycle <https://docs.ros.org/en/rolling/p/rclcpp_lifecycle/>`__
  for lifecycle nodes, which can also be components.
* The `composition concepts
  <https://docs.ros.org/en/rolling/ROS-Framework/nodes/About-Composition.html>`__
  and `tutorial
  <https://docs.ros.org/en/rolling/ROS-Framework/nodes/Working-with-nodes/Composition.html>`__
  on docs.ros.org.
