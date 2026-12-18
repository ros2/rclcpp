Reference
=========

C++ macro
---------

``RCLCPP_COMPONENTS_REGISTER_NODE(NodeClass)``
  Defined in ``rclcpp_components/register_node_macro.hpp``. Exports a
  ``rclcpp_components::NodeFactoryTemplate<NodeClass>`` with ``class_loader``,
  so a container can create ``NodeClass``. Use it once per class, in a single
  source file of the shared library. ``NodeClass`` must have a constructor
  that takes ``const rclcpp::NodeOptions &`` and a
  ``get_node_base_interface()`` method, as ``rclcpp::Node`` and
  ``rclcpp_lifecycle::LifecycleNode`` do; it doesn't have to inherit from
  ``rclcpp::Node``.

CMake macros
------------

Available after ``find_package(rclcpp_components REQUIRED)``.

``rclcpp_components_register_node(<target> PLUGIN <class> EXECUTABLE <name> [EXECUTOR <executor>] [RESOURCE_INDEX <index>] [NO_UNDEFINED_SYMBOLS] [SKIP_LIBRARY_DEPENDENCY])``
  Registers one class of a shared library and generates an executable that
  runs it with ``<executor>`` (default ``SingleThreadedExecutor``).
  See :doc:`tutorials` for each argument.

``rclcpp_components_register_nodes(<target> <class> [<class> ...] [RESOURCE_INDEX <index>])``
  Registers one or more classes of a shared library, without executables.

Both write ``share/ament_index/resource_index/<index>/<package>`` when
``ament_package()`` runs, one ``<class>;<library path>`` line per component.
The default index is ``rclcpp_components``.

CMake targets
-------------

``rclcpp_components::component``
  Link your component libraries with it (``node_factory.hpp``,
  ``register_node_macro.hpp``).
``rclcpp_components::component_manager``
  Link a custom container with it (``ComponentManager`` and
  ``ComponentManagerIsolated``).

Executable
----------

``ros2 run rclcpp_components component_container [--executor-type <type>] [--isolated] [--ros-args ...]``

``--executor-type``
  ``single-threaded`` (default), ``multi-threaded`` or ``events-cbg``.
``--isolated``
  One executor (of ``--executor-type``) and thread per component.
``-h``, ``--help``
  Print the usage and exit.
``thread_num`` (ROS parameter)
  Threads of a ``multi-threaded`` or ``events-cbg`` executor; default: number
  of CPU cores. Ignored with a warning by ``single-threaded``.

The container node is called ``ComponentManager``; rename it with
``--ros-args -r __node:=<name>``.

Container services
------------------

Every ``ComponentManager`` offers three services under its node name. They
are hidden, so ``ros2 service list`` only shows them with
``--include-hidden-services``.

.. list-table::
   :header-rows: 1

   * - Service
     - Type
     - Used by
   * - ``~/_container/load_node``
     - ``composition_interfaces/srv/LoadNode``
     - ``ros2 component load``
   * - ``~/_container/unload_node``
     - ``composition_interfaces/srv/UnloadNode``
     - ``ros2 component unload``
   * - ``~/_container/list_nodes``
     - ``composition_interfaces/srv/ListNodes``
     - ``ros2 component list``

``LoadNode`` takes the package and plugin name, the node name and namespace,
log level, remap rules, parameters and extra arguments. The response has the
new component's unique ID and full node name, or an error message.

Extra arguments
~~~~~~~~~~~~~~~

``ComponentManager`` reads these extra arguments (``ros2 component load -e``,
``extra_arguments`` in launch_ros). Each one must be a bool and sets the
``rclcpp::NodeOptions`` option of the same name for the component. Other
names are ignored.

.. list-table::
   :header-rows: 1

   * - Extra argument
     - ``NodeOptions`` setting
   * - ``use_intra_process_comms``
     - ``use_intra_process_comms()``
   * - ``forward_global_arguments``
     - ``use_global_arguments()`` (logs a warning when true)
   * - ``enable_rosout``
     - ``enable_rosout()``
   * - ``start_parameter_services``
     - ``start_parameter_services()``
   * - ``start_parameter_event_publisher``
     - ``start_parameter_event_publisher()``
   * - ``use_clock_thread``
     - ``use_clock_thread()``
   * - ``enable_logger_service``
     - ``enable_logger_service()``

Error messages
--------------

Returned by ``load_node`` and printed by ``ros2 component load``:

``Could not find requested resource in ament index: package '<package>' has no 'rclcpp_components' resource``
  The package registers no components in the ``rclcpp_components`` index (or
  doesn't exist).
``Failed to find class with the requested plugin name '<plugin>': package '<package>' doesn't register it. Registered plugin names: ...``
  The plugin name isn't registered for that package. The message lists the
  names it registers.
``Failed to find class with the requested plugin name '<plugin>': library '<library>' doesn't export it. Is RCLCPP_COMPONENTS_REGISTER_NODE(<plugin>) missing?``
  The plugin name is registered, but the library doesn't export it with
  ``RCLCPP_COMPONENTS_REGISTER_NODE``.
``Failed to load library: ...``
  ``class_loader`` couldn't open the library, for example because it isn't
  installed.
``Component constructor threw an exception: ...``
  The component's constructor threw.
``Extra component argument '<name>' must be a boolean``
  An extra argument from the table above has another type.
``Invalid resource entry``
  A line of the index file doesn't have the ``<class>;<library>`` form.

C++ API
-------

The headers are documented in the C++ API pages of this package:

``rclcpp_components::ComponentManager``
  The node behind ``component_container``. ``get_component_resources()``,
  ``create_component_factory()`` and ``set_executor()`` are public; the
  ``create_node_options()``, ``add_node_to_executor()`` and
  ``remove_node_from_executor()`` hooks and the service callbacks are
  protected and virtual.
``rclcpp_components::ComponentManagerIsolated<ExecutorT>``
  A ``ComponentManager`` that spins each component with its own
  ``ExecutorT`` on its own thread.
``rclcpp_components::NodeFactory`` and ``NodeFactoryTemplate<NodeT>``
  The factory interface exported by ``RCLCPP_COMPONENTS_REGISTER_NODE``.
``rclcpp_components::NodeInstanceWrapper``
  Holds a created component and its ``NodeBaseInterface``.
