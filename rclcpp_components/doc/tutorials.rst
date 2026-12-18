Tutorials
=========

These tutorials use the ``comp_tutorial`` package from :doc:`getting_started`
and a second package, ``comp_options``, with a ``Greeter`` component that
prints the thread it runs on every second:

.. code-block:: cpp

   #include <chrono>
   #include <memory>
   #include <sstream>
   #include <thread>

   #include "rclcpp/rclcpp.hpp"

   namespace comp_options
   {

   class Greeter : public rclcpp::Node
   {
   public:
     explicit Greeter(const rclcpp::NodeOptions & options)
     : Node("greeter", options)
     {
       timer_ = create_wall_timer(
         std::chrono::seconds(1), [this]() {
           std::ostringstream id;
           id << std::this_thread::get_id();
           RCLCPP_INFO(get_logger(), "Hello from thread %s", id.str().c_str());
         });
     }

   private:
     rclcpp::TimerBase::SharedPtr timer_;
   };

   // Not exported: RCLCPP_COMPONENTS_REGISTER_NODE is missing for this class.
   class Forgotten : public rclcpp::Node
   {
   public:
     explicit Forgotten(const rclcpp::NodeOptions & options)
     : Node("forgotten", options) {}
   };

   }  // namespace comp_options

   #include "rclcpp_components/register_node_macro.hpp"

   RCLCPP_COMPONENTS_REGISTER_NODE(comp_options::Greeter)

The CMake macros
----------------

``rclcpp_components_register_node()``
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. code-block:: cmake

   rclcpp_components_register_node(<target>
     PLUGIN <class name>
     EXECUTABLE <executable name>
     [EXECUTOR <executor class>]
     [RESOURCE_INDEX <index name>]
     [NO_UNDEFINED_SYMBOLS]
     [SKIP_LIBRARY_DEPENDENCY])

It registers one class of the shared library ``<target>`` and generates an
executable that runs it alone:

* ``PLUGIN`` (required): the fully qualified class name, the same one passed to
  ``RCLCPP_COMPONENTS_REGISTER_NODE``. A single colon (``pkg:Class``) is
  rejected at configure time.
* ``EXECUTABLE`` (required): the name of the generated executable, installed in
  ``lib/<package>``.
* ``EXECUTOR``: the executor class the executable spins the node with, from
  ``rclcpp::executors`` (``SingleThreadedExecutor``, the default,
  ``MultiThreadedExecutor``) or ``rclcpp::experimental::executors``. It only
  affects the generated executable, not containers.
* ``RESOURCE_INDEX``: register in another ament index than
  ``rclcpp_components`` (see below).
* ``NO_UNDEFINED_SYMBOLS``: link the library with ``-Wl,--no-undefined``, so a
  missing symbol is a link error instead of a load error (not on Windows).
* ``SKIP_LIBRARY_DEPENDENCY``: don't make the executable depend on the library
  target.

The generated executable loads the library with ``class_loader`` at startup,
like a container would, so the library must be installed too.

For example, ``comp_options`` generates ``greeter_mt``, which spins the
``Greeter`` with a ``MultiThreadedExecutor``:

.. code-block:: cmake

   rclcpp_components_register_node(greeter_component
     PLUGIN "comp_options::Greeter"
     EXECUTABLE greeter_mt
     EXECUTOR MultiThreadedExecutor)

The timer callbacks run on more than one thread:

.. code-block:: console

   $ ros2 run comp_options greeter_mt
   [INFO] [1797593021.238452150] [greeter]: Hello from thread 138444789976960
   [INFO] [1797593022.237877265] [greeter]: Hello from thread 138444789976960
   [INFO] [1797593023.238393743] [greeter]: Hello from thread 138444311361216
   [INFO] [1797593024.237946955] [greeter]: Hello from thread 138444311361216

``rclcpp_components_register_nodes()``
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. code-block:: cmake

   rclcpp_components_register_nodes(<target> <class name> [<class name> ...]
     [RESOURCE_INDEX <index name>])

It registers one or more classes of ``<target>`` without generating any
executable. ``<target>`` must be a ``SHARED`` library, and the names must be
unique within the call.

Both macros only record the entries: the index file is written by
``ament_package()``, so call them before it. Each line of
``share/ament_index/resource_index/<index>/<package>`` is
``<class name>;<library path>``.

Custom resource index
~~~~~~~~~~~~~~~~~~~~~

With ``RESOURCE_INDEX``, the class is registered in another index:

.. code-block:: cmake

   rclcpp_components_register_nodes(private_component "comp_options::Greeter"
     RESOURCE_INDEX my_components)

.. code-block:: console

   $ cat install/comp_options/share/ament_index/resource_index/my_components/comp_options
   comp_options::Greeter;lib/libprivate_component.so

``component_container`` and ``ros2 component`` only read the
``rclcpp_components`` index, so these components are only visible to a
container of your own that calls ``get_component_resources(package,
"my_components")``.

Containers
----------

``component_container`` is the only container executable. Its options choose
the executor:

.. code-block:: console

   $ ros2 run rclcpp_components component_container --help
   [INFO] [1797593208.592137172] [component_container]: Usage: component_container [--executor-type <single-threaded|multi-threaded|events-cbg>]
                              [--isolated]
          component_container --help|-h
   Defaults: single-threaded, non-isolated
             if multi-threaded: omitting thread_num means the executor will run with max available on system
   Examples: component_container --executor-type single-threaded
             component_container --executor-type multi-threaded --ros_args -p thread_num:=4
             component_container --executor-type events-cbg --isolated --ros_args -p thread_num:=1

``--executor-type``
  ``single-threaded`` (default), ``multi-threaded`` or ``events-cbg``.
``--isolated``
  Give each component its own executor and thread, of the chosen type. The
  container's own services keep running on a separate single-threaded
  executor.
``thread_num`` parameter
  Number of threads of a ``multi-threaded`` or ``events-cbg`` executor.
  Without it, the number of CPU cores is used. A ``single-threaded`` container
  ignores it with a warning.

Pass ``thread_num`` after ``--ros-args`` (the ``--ros_args`` in the help text
above is not recognized, and the parameter is then ignored). The container
logs its configuration at debug level:

.. code-block:: console

   $ ros2 run rclcpp_components component_container --executor-type multi-threaded \
       --ros-args -p thread_num:=4 --log-level component_container:=debug
   [DEBUG] [1797592908.827545024] [component_container]: Creating non-isolated component container with executor_type: multi-threaded, num_threads: 4

.. code-block:: console

   $ ros2 run rclcpp_components component_container --ros-args -p thread_num:=4
   [WARN] [1797592924.236246391] [component_container]: thread_num is not supported by the SingleThreadedExecutor. Ignoring...

.. note::

   ``component_container_mt``, ``component_container_isolated`` and
   ``component_container_event`` were removed in rolling. Use
   ``component_container --executor-type multi-threaded``,
   ``component_container --isolated`` and
   ``component_container --executor-type events-cbg``.

Isolated or shared executor
~~~~~~~~~~~~~~~~~~~~~~~~~~~

With the default container, every component shares one thread. Load the
``Greeter`` twice:

.. code-block:: console

   $ ros2 component load /ComponentManager comp_options comp_options::Greeter -n greeter1
   $ ros2 component load /ComponentManager comp_options comp_options::Greeter -n greeter2

.. code-block:: text

   [INFO] [1797593071.435773462] [greeter1]: Hello from thread 139644706779008
   [INFO] [1797593072.435781037] [greeter1]: Hello from thread 139644706779008
   [INFO] [1797593072.647669052] [greeter2]: Hello from thread 139644706779008
   [INFO] [1797593073.435785478] [greeter1]: Hello from thread 139644706779008
   [INFO] [1797593073.647632872] [greeter2]: Hello from thread 139644706779008
   [INFO] [1797593074.435775067] [greeter1]: Hello from thread 139644706779008
   [INFO] [1797593074.647639925] [greeter2]: Hello from thread 139644706779008
   [INFO] [1797593075.435736644] [greeter1]: Hello from thread 139644706779008
   [INFO] [1797593075.647651535] [greeter2]: Hello from thread 139644706779008

With ``component_container --isolated`` and the same commands, each component
runs on its own thread, so a slow callback in one component doesn't delay the
others:

.. code-block:: text

   [INFO] [1797593061.377964954] [greeter1]: Hello from thread 126320205878976
   [INFO] [1797593062.377883740] [greeter1]: Hello from thread 126320205878976
   [INFO] [1797593062.635400944] [greeter2]: Hello from thread 126320197486272
   [INFO] [1797593063.377883280] [greeter1]: Hello from thread 126320205878976
   [INFO] [1797593063.635392860] [greeter2]: Hello from thread 126320197486272
   [INFO] [1797593064.377887869] [greeter1]: Hello from thread 126320205878976
   [INFO] [1797593064.635398142] [greeter2]: Hello from thread 126320197486272
   [INFO] [1797593065.377885605] [greeter1]: Hello from thread 126320205878976
   [INFO] [1797593065.635390593] [greeter2]: Hello from thread 126320197486272

Loading options
---------------

``ros2 component load`` sets the node name (``-n``), namespace
(``--node-namespace``), parameters (``-p``), remappings (``-r``) and log level
(``--log-level``) of the component. ``-e`` passes extra arguments, which set
``rclcpp::NodeOptions`` of the component (see :doc:`reference` for the list);
here ``use_intra_process_comms``:

.. code-block:: console

   $ ros2 component load /ComponentManager comp_tutorial comp_tutorial::Talker \
       -n my_talker --node-namespace /robot -p message:=Hola -r chatter:=news \
       -e use_intra_process_comms:=true
   Loaded component 1 into '/ComponentManager' container node as '/robot/my_talker'
   $ ros2 component load /ComponentManager comp_tutorial comp_tutorial::Listener \
       --node-namespace /robot -r chatter:=news -e use_intra_process_comms:=true
   Loaded component 2 into '/ComponentManager' container node as '/robot/listener'
   $ ros2 component list
   /ComponentManager
     1  /robot/my_talker
     2  /robot/listener

Extra arguments must be booleans; anything else fails the load:

.. code-block:: console

   $ ros2 component load /ComponentManager comp_options comp_options::Greeter -e use_intra_process_comms:=1
   Failed to load component: Extra component argument 'use_intra_process_comms' must be a boolean

A misspelled extra argument is ignored without a message, so check the names
in :doc:`reference`. For example, ``enable_rosout:=false`` and
``start_parameter_services:=false`` give a component without ``/rosout``
output or parameter services:

.. code-block:: console

   $ ros2 component load /ComponentManager comp_options comp_options::Greeter -n quiet \
       -e enable_rosout:=false -e start_parameter_services:=false
   Loaded component 2 into '/ComponentManager' container node as '/quiet'
   $ ros2 service list | grep -E '^/(greeter|quiet)/'
   /greeter/describe_parameters
   /greeter/get_parameters
   /greeter/get_parameter_types
   /greeter/get_type_description
   /greeter/list_parameters
   /greeter/set_parameters
   /greeter/set_parameters_atomically
   /quiet/get_type_description

Unload a component by its unique ID:

.. code-block:: console

   $ ros2 component unload /ComponentManager 1
   Unloaded component 1 from '/ComponentManager' container node
   $ ros2 component list
   /ComponentManager
     2  /robot/listener

.. _intra-process:

Intra-process communication
---------------------------

With ``use_intra_process_comms:=true`` on both the publisher and the
subscriber, and both in the same process, a ``std::unique_ptr`` message is
handed over without copying or serializing it. In the run above, the listener
gets the same object the talker published:

.. code-block:: text

   [INFO] [1797592885.435800294] [robot.my_talker]: Publishing 'Hola 1' (address 0x5ebbd2b1ee70)
   [INFO] [1797592885.436154846] [robot.listener]: I heard 'Hola 1' (address 0x5ebbd2b1ee70)
   [INFO] [1797592886.435785620] [robot.my_talker]: Publishing 'Hola 2' (address 0x5ebbd2cadfc0)
   [INFO] [1797592886.435911250] [robot.listener]: I heard 'Hola 2' (address 0x5ebbd2cadfc0)
   [INFO] [1797592887.435788107] [robot.my_talker]: Publishing 'Hola 3' (address 0x5ebbd2b1ee70)
   [INFO] [1797592887.435913847] [robot.listener]: I heard 'Hola 3' (address 0x5ebbd2b1ee70)

Without it (as in :doc:`getting_started`), the message goes through the RMW and
the listener gets a copy at another address:

.. code-block:: text

   [INFO] [1797592851.403669974] [talker]: Publishing 'Hello 1' (address 0x61b16245da50)
   [INFO] [1797592851.403933321] [listener]: I heard 'Hello 1' (address 0x61b162461fb0)
   [INFO] [1797592852.403670820] [talker]: Publishing 'Hello 2' (address 0x61b16245da50)
   [INFO] [1797592852.403808159] [listener]: I heard 'Hello 2' (address 0x61b162461fb0)

Write your own container
------------------------

``rclcpp_components::ComponentManager`` is a node that offers the load, unload
and list services. To write a container, create one, give it an executor and
spin. ``comp_tutorial`` builds this ``my_container`` with a two-thread
executor and its own node name:

.. code-block:: cpp

   #include <memory>

   #include "rclcpp/rclcpp.hpp"
   #include "rclcpp_components/component_manager.hpp"

   int main(int argc, char * argv[])
   {
     rclcpp::init(argc, argv);

     // Create the executor after the manager, so it is destroyed first.
     auto manager = std::make_shared<rclcpp_components::ComponentManager>(
       std::weak_ptr<rclcpp::Executor>(), "my_container");
     auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(
       rclcpp::ExecutorOptions(), 2);

     manager->set_executor(executor);
     executor->add_node(manager);
     executor->spin();

     rclcpp::shutdown();
     return 0;
   }

.. code-block:: cmake

   add_executable(my_container src/my_container.cpp)
   target_link_libraries(my_container PRIVATE rclcpp::rclcpp rclcpp_components::component_manager)

The services are hidden (their names start with ``_``):

.. code-block:: console

   $ ros2 run comp_tutorial my_container

.. code-block:: console

   $ ros2 service list --include-hidden-services -t | grep my_container
   /my_container/_container/list_nodes [composition_interfaces/srv/ListNodes]
   /my_container/_container/load_node [composition_interfaces/srv/LoadNode]
   /my_container/_container/unload_node [composition_interfaces/srv/UnloadNode]
   /my_container/get_type_description [type_description_interfaces/srv/GetTypeDescription]
   $ ros2 component load /my_container comp_tutorial comp_tutorial::Talker
   Loaded component 1 into '/my_container' container node as '/talker'

To change how components are created or scheduled, subclass
``ComponentManager`` and override ``create_node_options()``,
``add_node_to_executor()`` or ``remove_node_from_executor()``.
``rclcpp_components::ComponentManagerIsolated<Executor>`` is such a subclass:
it is what ``component_container --isolated`` uses.

Launch files
------------

``launch_ros`` starts a container and loads components into it with
``ComposableNodeContainer``. Container options go in ``arguments``:

.. code-block:: python

   from launch import LaunchDescription
   from launch_ros.actions import ComposableNodeContainer
   from launch_ros.descriptions import ComposableNode


   def generate_launch_description():
       container = ComposableNodeContainer(
           name='talker_listener_container',
           namespace='',
           package='rclcpp_components',
           executable='component_container',
           arguments=['--executor-type', 'multi-threaded'],
           composable_node_descriptions=[
               ComposableNode(
                   package='comp_tutorial',
                   plugin='comp_tutorial::Talker',
                   parameters=[{'message': 'Hola'}],
                   extra_arguments=[{'use_intra_process_comms': True}]),
               ComposableNode(
                   package='comp_tutorial',
                   plugin='comp_tutorial::Listener',
                   extra_arguments=[{'use_intra_process_comms': True}]),
           ],
           output='screen')
       return LaunchDescription([container])

.. code-block:: console

   $ ros2 launch comp_tutorial talker_listener.launch.py
   [INFO] [component_container-1]: process started with pid [1743218]
   [INFO] [launch_ros.actions.load_composable_nodes]: Loaded node '/talker' in container '/talker_listener_container'
   [INFO] [launch_ros.actions.load_composable_nodes]: Loaded node '/listener' in container '/talker_listener_container'
   [component_container-1] [INFO] [1797593088.425527645] [talker]: Publishing 'Hola 0' (address 0x5e4ae08043a0)
   [component_container-1] [INFO] [1797593088.425892817] [listener]: I heard 'Hola 0' (address 0x5e4ae08043a0)
   [component_container-1] [INFO] [1797593089.425476629] [talker]: Publishing 'Hola 1' (address 0x7415240011c0)
   [component_container-1] [INFO] [1797593089.425606209] [listener]: I heard 'Hola 1' (address 0x7415240011c0)
   [INFO] [component_container-1]: process has finished cleanly [pid 1743218]

See the `launch_ros documentation <https://docs.ros.org/en/rolling/p/launch_ros/>`__
for ``LoadComposableNodes`` and the XML and YAML forms.

Troubleshooting
---------------

When a component can't be loaded, the container logs the reason, and
``ros2 component load`` prints it and exits with 1.

Class not exported
~~~~~~~~~~~~~~~~~~

``comp_options`` registers a ``comp_options::Forgotten`` class but never calls
``RCLCPP_COMPONENTS_REGISTER_NODE`` for it. The library loads, but the class
isn't in it:

.. code-block:: console

   $ ros2 component load /ComponentManager comp_options comp_options::Forgotten
   Failed to load component: Failed to find class with the requested plugin name 'comp_options::forgotten': library '~/ws/install/comp_options/lib/libgreeter_component.so' doesn't export it. is rclcpp_components_register_node(comp_options::forgotten) missing?

``ros2 component load`` lower-cases the message; the container log has it as
it was sent:

.. code-block:: text

   [ERROR] [1797628839.190304986] [ComponentManager]: Failed to find class with the requested plugin name 'comp_options::Forgotten': library '~/ws/install/comp_options/lib/libgreeter_component.so' doesn't export it. Is RCLCPP_COMPONENTS_REGISTER_NODE(comp_options::Forgotten) missing?

Unknown plugin name
~~~~~~~~~~~~~~~~~~~

A misspelled class name, or the right class in the wrong package, lists the
names the package registers:

.. code-block:: text

   [ERROR] [1797628840.566862261] [ComponentManager]: Failed to find class with the requested plugin name 'comp_options::Greter': package 'comp_options' doesn't register it. Registered plugin names: comp_options::Greeter, comp_options::Forgotten
   [ERROR] [1797628841.913066781] [ComponentManager]: Failed to find class with the requested plugin name 'comp_options::Greeter': package 'comp_tutorial' doesn't register it. Registered plugin names: comp_tutorial::Talker, comp_tutorial::Listener

``ros2 component types`` shows the same names for every package.

Library not installed
~~~~~~~~~~~~~~~~~~~~~

``comp_missing`` registers its component but has no ``install(TARGETS ...)``:

.. code-block:: console

   $ ros2 component load /ComponentManager comp_missing comp_missing::Greeter
   Failed to load component: Failed to load library: could not load library dlopen error: ~/ws/install/comp_missing/lib/libgreeter_component.so: cannot open shared object file: no such file or directory, at <rcutils>/src/shared_library.c:150

Package without components
~~~~~~~~~~~~~~~~~~~~~~~~~~

.. code-block:: console

   $ ros2 component load /ComponentManager no_such_package no_such_package::Node
   Failed to load component: Could not find requested resource in ament index: package 'no_such_package' has no 'rclcpp_components' resource

The package isn't installed, its workspace isn't sourced, or it registers no
components.

Wrong container name
~~~~~~~~~~~~~~~~~~~~

.. code-block:: console

   $ ros2 component load /NoSuchContainer comp_options comp_options::Greeter --timeout 3
   Unable to find container node '/NoSuchContainer'

``ros2 component list`` shows the running containers.

Invalid container options
~~~~~~~~~~~~~~~~~~~~~~~~~

.. code-block:: console

   $ ros2 run rclcpp_components component_container --executor-type MultiThreaded
   [ERROR] [1797592933.382240860] [component_container]: Invalid executor type: MultiThreaded

The executor names are lower case with a dash. Unknown options, such as
``--multi-threaded``, are ignored without a message, and the container starts
with the default single-threaded executor:

.. code-block:: console

   $ ros2 run rclcpp_components component_container --multi-threaded \
       --ros-args --log-level component_container:=debug
   [DEBUG] [1797593210.194336423] [component_container]: Creating non-isolated component container with executor_type: single-threaded
