Parameters
==========

A parameter is a named value that belongs to a node, such as a speed limit or a frame name.
Other nodes and ``ros2 param`` can read and change it while the node runs.
`About parameters <https://docs.ros.org/en/rolling/ROS-Framework/About-Parameters.html>`__ explains the concept, and
`Using parameters in a class (C++) <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Using-Parameters-In-A-Class-CPP.html>`__
is a step-by-step tutorial.
This page shows the parts of the C++ API that decide which changes are accepted and how a node reacts to them.

Declaring a parameter
---------------------

A node must declare a parameter before it can use it.
``declare_parameter()`` takes a name, a default value and, optionally, a descriptor.
The value it returns is the default, or the value given with ``--ros-args -p`` or with
``NodeOptions::parameter_overrides()`` (see :doc:`nodes_and_executors`).

The descriptor documents the parameter and limits its values.
This node declares ``max_speed`` as a ``double`` between 0.0 and 3.0, and registers the three kinds of callbacks
that run when someone sets it:

.. code-block:: cpp

   // Declare a parameter with a descriptor and watch the three set-parameter callbacks.
   #include <memory>
   #include <vector>

   #include "rclcpp/rclcpp.hpp"

   class Robot : public rclcpp::Node
   {
   public:
     Robot()
     : Node("robot")
     {
       rcl_interfaces::msg::ParameterDescriptor descriptor;
       descriptor.description = "Maximum speed in m/s";
       rcl_interfaces::msg::FloatingPointRange range;
       range.from_value = 0.0;
       range.to_value = 3.0;
       descriptor.floating_point_range.push_back(range);
       declare_parameter("max_speed", 1.0, descriptor);

       // 1. Before validation: can modify the list of parameters being set.
       pre_handle_ = add_pre_set_parameters_callback(
         [this](std::vector<rclcpp::Parameter> & parameters) {
           for (auto & p : parameters) {
             if (p.get_name() == "max_speed" && p.get_type() == rclcpp::PARAMETER_INTEGER) {
               RCLCPP_INFO(get_logger(), "pre-set: converting %ld to a double", p.as_int());
               p = rclcpp::Parameter("max_speed", static_cast<double>(p.as_int()));
             }
           }
         });

       // 2. Validation: can reject the change.
       on_handle_ = add_on_set_parameters_callback(
         [this](const std::vector<rclcpp::Parameter> & parameters) {
           rcl_interfaces::msg::SetParametersResult result;
           result.successful = true;
           for (const auto & p : parameters) {
             if (p.get_name() == "max_speed" && p.as_double() == 2.0) {
               result.successful = false;
               result.reason = "2.0 is reserved";
             }
           }
           RCLCPP_INFO(get_logger(), "on-set: %s", result.successful ? "accepted" : "rejected");
           return result;
         });

       // 3. After the change: react to the new values.
       post_handle_ = add_post_set_parameters_callback(
         [this](const std::vector<rclcpp::Parameter> & parameters) {
           for (const auto & p : parameters) {
             RCLCPP_INFO(get_logger(), "post-set: %s is now %s",
             p.get_name().c_str(), p.value_to_string().c_str());
           }
         });
     }

   private:
     PreSetParametersCallbackHandle::SharedPtr pre_handle_;
     OnSetParametersCallbackHandle::SharedPtr on_handle_;
     PostSetParametersCallbackHandle::SharedPtr post_handle_;
   };

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     rclcpp::spin(std::make_shared<Robot>());
     rclcpp::shutdown();
     return 0;
   }

Keep the handles that the ``add_*_callback()`` functions return: when a handle is destroyed, its callback is removed.

What happens when a parameter is set
------------------------------------

.. image:: images/parameter_callbacks.png
   :alt: set_parameters calls pre-set callbacks, checks the descriptor, calls on-set callbacks, stores the values, calls post-set callbacks and then publishes a parameter event

1. **Pre-set callbacks** get the list of parameters about to be set and can change it,
   for example to convert a value or to set related parameters together.
2. The **descriptor** is checked: type, range and ``read_only``.
3. **On-set callbacks** validate the new values and can reject the whole change with a reason.
4. The values are stored.
5. **Post-set callbacks** react to the change, for example to reconfigure a driver.
6. A ``/parameter_events`` message is published.

Start the node, and a watcher (next section), in two terminals:

.. code-block:: bash

   ros2 run rclcpp_guide parameters

.. code-block:: bash

   ros2 run rclcpp_guide parameter_watcher

Then set ``max_speed`` from a third terminal with a few different values:

.. code-block:: bash

   ros2 param set /robot max_speed 2.5
   ros2 param set /robot max_speed 2
   ros2 param set /robot max_speed 2.0
   ros2 param set /robot max_speed 5.0
   ros2 param describe /robot max_speed

.. code-block:: text

   $ ros2 param set /robot max_speed 2.5
   Set parameter successful
   $ ros2 param set /robot max_speed 2
   Setting parameter failed: 2.0 is reserved
   $ ros2 param set /robot max_speed 2.0
   Setting parameter failed: 2.0 is reserved
   $ ros2 param set /robot max_speed 5.0
   Setting parameter failed: Parameter {max_speed} doesn't comply with floating point range.
   $ ros2 param describe /robot max_speed
   Parameter name: max_speed
     Type: double
     Description: Maximum speed in m/s
     Constraints:
       Min value: 0.0
       Max value: 3.0

The node logs which callbacks ran:

.. code-block:: text

   [INFO] [robot]: on-set: accepted
   [INFO] [robot]: post-set: max_speed is now 2.500000
   [INFO] [robot]: pre-set: converting 2 to a double
   [INFO] [robot]: on-set: rejected
   [INFO] [robot]: on-set: rejected

* ``2.5`` passes every step.
* ``2`` is an integer: the pre-set callback converts it to ``2.0``, so the type check passes,
  and then the on-set callback rejects it.
* ``5.0`` fails the range check, so the on-set callback never runs.

A value of another type that no pre-set callback converts fails the type check:

.. code-block:: bash

   ros2 param set /robot max_speed fast

.. code-block:: text

   $ ros2 param set /robot max_speed fast
   Setting parameter failed: Wrong parameter type, parameter {max_speed} is of type {double}, setting it to {string} is not allowed.

Watching another node's parameters
----------------------------------

``rclcpp::ParameterEventHandler`` subscribes to ``/parameter_events`` and calls your callback when a parameter of
any node changes:

.. code-block:: cpp

   // Watch a parameter of another node with rclcpp::ParameterEventHandler.
   #include <memory>

   #include "rclcpp/rclcpp.hpp"

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     auto node = std::make_shared<rclcpp::Node>("watcher");
     auto handler = std::make_shared<rclcpp::ParameterEventHandler>(node);
     auto handle = handler->add_parameter_callback(
       "max_speed",
       [&node](const rclcpp::Parameter & p) {
         RCLCPP_INFO(node->get_logger(), "/robot max_speed changed to %s",
         p.value_to_string().c_str());
       },
       "/robot");
     rclcpp::spin(node);
     rclcpp::shutdown();
     return 0;
   }

During the commands above, it only saw the change that was accepted:

.. code-block:: text

   [INFO] [watcher]: /robot max_speed changed to 2.500000

`Monitoring for parameter changes (C++) <https://docs.ros.org/en/rolling/ROS-Framework/parameters/Working-with-parameters/Monitoring-For-Parameter-Changes-CPP.html>`__
covers more of ``ParameterEventHandler``, such as callbacks for every event.
