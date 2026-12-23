Topics and QoS
==============

:doc:`getting_started` shows a typed publisher and subscription.
This page covers the quality of service (QoS) of a topic and the other ways ``rclcpp`` can send and receive messages.

QoS profiles
------------

Every publisher and subscription has a QoS profile.
``rclcpp::QoS(10)`` keeps the last 10 messages and uses the defaults for everything else:
reliable delivery and volatile durability.
Change single policies with its methods:

.. code-block:: cpp

   auto qos = rclcpp::QoS(10).best_effort().transient_local();

``rclcpp`` also has predefined profiles for common uses:

``rclcpp::SensorDataQoS()``
  Best effort, depth 5: for high-rate sensor data, where a late message is worse than a lost one.

``rclcpp::ServicesQoS()``
  Reliable, depth 10: the default for services and clients.

``rclcpp::ClockQoS()``
  Best effort, depth 1: used for ``/clock``.

``rclcpp::ParametersQoS()``, ``rclcpp::ParameterEventsQoS()``, ``rclcpp::RosoutQoS()``
  The profiles of the parameter services, ``/parameter_events`` and ``/rosout``.

``rclcpp::SystemDefaultsQoS()``, ``rclcpp::BestAvailableQoS()``
  The middleware's defaults, and a profile that matches whatever the other side offers.

`Quality of Service settings <https://docs.ros.org/en/rolling/ROS-Framework/interfaces/topics/About-Quality-of-Service-Settings.html>`__
explains every policy and which combinations are compatible.

Incompatible QoS
----------------

A publisher and a subscription only connect if their QoS profiles are compatible.
For example, a reliable subscription doesn't receive anything from a best-effort publisher.
Nothing fails when you create them, so register an event callback to find out.
This node creates both on the same topic:

.. code-block:: cpp

   // A best-effort publisher and a reliable subscription on the same topic:
   // both sides get an incompatible QoS event and no message is delivered.
   #include <chrono>
   #include <memory>

   #include "rclcpp/rclcpp.hpp"
   #include "std_msgs/msg/string.hpp"

   using namespace std::chrono_literals;

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     auto node = std::make_shared<rclcpp::Node>("qos_events");
     auto logger = node->get_logger();

     rclcpp::PublisherOptions pub_options;
     pub_options.event_callbacks.incompatible_qos_callback =
       [logger](rclcpp::QOSOfferedIncompatibleQoSInfo & info) {
         RCLCPP_WARN(logger, "publisher: incompatible %s (total %d)",
         rclcpp::qos_policy_name_from_kind(info.last_policy_kind).c_str(), info.total_count);
       };
     auto pub = node->create_publisher<std_msgs::msg::String>(
       "status", rclcpp::QoS(10).best_effort(), pub_options);

     rclcpp::SubscriptionOptions sub_options;
     sub_options.event_callbacks.incompatible_qos_callback =
       [logger](rclcpp::QOSRequestedIncompatibleQoSInfo & info) {
         RCLCPP_WARN(logger, "subscription: incompatible %s (total %d)",
         rclcpp::qos_policy_name_from_kind(info.last_policy_kind).c_str(), info.total_count);
       };
     auto sub = node->create_subscription<std_msgs::msg::String>(
       "status", rclcpp::QoS(10).reliable(),
       [logger](const std_msgs::msg::String & msg) {
         RCLCPP_INFO(logger, "received: %s", msg.data.c_str());
       },
       sub_options);

     auto timer = node->create_wall_timer(500ms, [pub]() {
           std_msgs::msg::String msg;
           msg.data = "ok";
           pub->publish(msg);
         });

     rclcpp::executors::SingleThreadedExecutor executor;
     executor.add_node(node);
     // Stop after 2s.
     auto stop = node->create_wall_timer(2s, []() {rclcpp::shutdown();});
     executor.spin();
     rclcpp::shutdown();
     return 0;
   }

.. code-block:: bash

   ros2 run rclcpp_guide qos_events

.. code-block:: text

   [WARN] [qos_events]: subscription: incompatible RELIABILITY_QOS_POLICY (total 1)
   [WARN] [qos_events]: publisher: incompatible RELIABILITY_QOS_POLICY (total 1)

Both sides get the event, and no message is received.
``event_callbacks`` in ``PublisherOptions`` and ``SubscriptionOptions`` also has callbacks for missed deadlines,
lost liveliness and lost messages.

Messages of any type
--------------------

A generic subscription receives the serialized bytes of a message whose type is only known at run time,
for example to record or forward it.
This program subscribes to the topic and type given as arguments, and deserializes ``std_msgs/msg/String`` because it
knows that one:

.. code-block:: cpp

   // Subscribe to any topic without knowing its type at compile time.
   // Usage: generic_echo <topic> <type>
   #include <memory>
   #include <string>

   #include "rclcpp/rclcpp.hpp"
   #include "rclcpp/serialization.hpp"
   #include "std_msgs/msg/string.hpp"

   int main(int argc, char ** argv)
   {
     auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
     const std::string topic = args.size() > 1 ? args[1] : "chatter";
     const std::string type = args.size() > 2 ? args[2] : "std_msgs/msg/String";
     auto node = std::make_shared<rclcpp::Node>("generic_echo");

     auto sub = node->create_generic_subscription(
       topic, type, rclcpp::QoS(10),
       [&node, type](std::shared_ptr<const rclcpp::SerializedMessage> msg) {
         RCLCPP_INFO(node->get_logger(), "%zu bytes of %s", msg->size(), type.c_str());
         if (type == "std_msgs/msg/String") {
           // We know this type, so we can deserialize it.
           std_msgs::msg::String text;
           rclcpp::Serialization<std_msgs::msg::String>().deserialize_message(msg.get(), &text);
           RCLCPP_INFO(node->get_logger(), "  data: '%s'", text.data.c_str());
         }
       });
     rclcpp::spin(node);
     rclcpp::shutdown();
     return 0;
   }

With the talker from :doc:`getting_started` running in another terminal:

.. code-block:: bash

   ros2 run rclcpp_guide generic_echo chatter std_msgs/msg/String

.. code-block:: text

   [INFO] [generic_echo]: 16 bytes of std_msgs/msg/String
   [INFO] [generic_echo]:   data: 'Hello 3'
   [INFO] [generic_echo]: 16 bytes of std_msgs/msg/String
   [INFO] [generic_echo]:   data: 'Hello 4'

A generic publisher sends serialized messages.
This program serializes each ``std_msgs/msg/String`` itself with ``rclcpp::Serialization``:

.. code-block:: cpp

   // Serialize a message yourself and publish the bytes.
   #include <chrono>
   #include <memory>

   #include "rclcpp/rclcpp.hpp"
   #include "rclcpp/serialization.hpp"
   #include "std_msgs/msg/string.hpp"

   using namespace std::chrono_literals;

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     auto node = std::make_shared<rclcpp::Node>("serialized_publisher");
     auto pub = node->create_generic_publisher("chatter", "std_msgs/msg/String", rclcpp::QoS(10));
     rclcpp::Serialization<std_msgs::msg::String> serializer;
     int count = 0;
     auto timer = node->create_wall_timer(1s, [&]() {
           std_msgs::msg::String msg;
           msg.data = "serialized " + std::to_string(count++);
           rclcpp::SerializedMessage serialized;
           serializer.serialize_message(&msg, &serialized);
           RCLCPP_INFO(node->get_logger(), "publishing %zu bytes", serialized.size());
           pub->publish(serialized);
         });
     rclcpp::spin(node);
     rclcpp::shutdown();
     return 0;
   }

.. code-block:: bash

   ros2 run rclcpp_guide serialized_publisher

.. code-block:: text

   [INFO] [serialized_publisher]: publishing 21 bytes
   [INFO] [serialized_publisher]: publishing 21 bytes
   [INFO] [serialized_publisher]: publishing 21 bytes

The listener from :doc:`getting_started` receives normal messages:

.. code-block:: text

   [INFO] [listener]: I heard: 'serialized 0'
   [INFO] [listener]: I heard: 'serialized 1'
   [INFO] [listener]: I heard: 'serialized 2'

Your own types
--------------

A type adapter lets you publish and receive your own C++ type on a topic of a ROS message type.
You write the two conversions, and ``rclcpp`` calls them when it needs the ROS message.
This program uses ``std::string`` for ``std_msgs/msg/String``:

.. code-block:: cpp

   // Publish and receive a std::string as a std_msgs/msg/String with a type adapter.
   #include <chrono>
   #include <memory>
   #include <string>

   #include "rclcpp/rclcpp.hpp"
   #include "rclcpp/type_adapter.hpp"
   #include "std_msgs/msg/string.hpp"

   template<>
   struct rclcpp::TypeAdapter<std::string, std_msgs::msg::String>
   {
     using is_specialized = std::true_type;
     using custom_type = std::string;
     using ros_message_type = std_msgs::msg::String;

     static void convert_to_ros_message(const custom_type & source, ros_message_type & destination)
     {
       destination.data = source;
     }

     static void convert_to_custom(const ros_message_type & source, custom_type & destination)
     {
       destination = source.data;
     }
   };

   using AdaptedString = rclcpp::TypeAdapter<std::string, std_msgs::msg::String>;
   using namespace std::chrono_literals;

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     auto node = std::make_shared<rclcpp::Node>("type_adapter");
     auto pub = node->create_publisher<AdaptedString>("adapted", 10);
     auto sub = node->create_subscription<AdaptedString>(
       "adapted", 10, [&node](const std::string & text) {
         RCLCPP_INFO(node->get_logger(), "received std::string '%s'", text.c_str());
       });
     int count = 0;
     auto timer = node->create_wall_timer(500ms, [&]() {
           pub->publish(std::string("text ") + std::to_string(count++));
         });
     rclcpp::executors::SingleThreadedExecutor executor;
     executor.add_node(node);
     // Stop after 1600ms.
     auto stop = node->create_wall_timer(1600ms, []() {rclcpp::shutdown();});
     executor.spin();
     rclcpp::shutdown();
     return 0;
   }

.. code-block:: bash

   ros2 run rclcpp_guide type_adapter

.. code-block:: text

   [INFO] [type_adapter]: received std::string 'text 0'
   [INFO] [type_adapter]: received std::string 'text 1'
   [INFO] [type_adapter]: received std::string 'text 2'

Other processes see a normal ``std_msgs/msg/String`` topic.

Intra-process communication
---------------------------

When a publisher and a subscription are in the same process and their nodes have ``use_intra_process_comms(true)``,
``rclcpp`` passes messages as pointers instead of serializing them.
Publish a ``std::unique_ptr`` and take one in the callback, and the message isn't even copied:

.. code-block:: cpp

   // With intra-process communication, a unique_ptr message reaches a subscription
   // in the same process without being copied: the address is the same.
   #include <chrono>
   #include <memory>

   #include "rclcpp/rclcpp.hpp"
   #include "std_msgs/msg/int32.hpp"

   using namespace std::chrono_literals;

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     auto options = rclcpp::NodeOptions().use_intra_process_comms(true);
     auto producer = std::make_shared<rclcpp::Node>("producer", options);
     auto consumer = std::make_shared<rclcpp::Node>("consumer", options);

     auto pub = producer->create_publisher<std_msgs::msg::Int32>("numbers", 10);
     auto sub = consumer->create_subscription<std_msgs::msg::Int32>(
       "numbers", 10, [&consumer](std_msgs::msg::Int32::UniquePtr msg) {
         RCLCPP_INFO(consumer->get_logger(), "received %d at %p",
         msg->data, static_cast<void *>(msg.get()));
       });

     int count = 0;
     auto timer = producer->create_wall_timer(500ms, [&]() {
           auto msg = std::make_unique<std_msgs::msg::Int32>();
           msg->data = count++;
           RCLCPP_INFO(producer->get_logger(), "publishing %d at %p",
           msg->data, static_cast<void *>(msg.get()));
           pub->publish(std::move(msg));
         });

     rclcpp::executors::SingleThreadedExecutor executor;
     executor.add_node(producer);
     executor.add_node(consumer);
     // Stop after 1600ms.
     auto stop = producer->create_wall_timer(1600ms, []() {rclcpp::shutdown();});
     executor.spin();
     rclcpp::shutdown();
     return 0;
   }

.. code-block:: bash

   ros2 run rclcpp_guide intra_process

.. code-block:: text

   [INFO] [producer]: publishing 0 at 0x64ecbe7fe050
   [INFO] [consumer]: received 0 at 0x64ecbe7fe050
   [INFO] [producer]: publishing 1 at 0x64ecbe6b00e0
   [INFO] [consumer]: received 1 at 0x64ecbe6b00e0
   [INFO] [producer]: publishing 2 at 0x64ecbe7fe050
   [INFO] [consumer]: received 2 at 0x64ecbe7fe050

The consumer gets the same object the producer published.
Intra-process communication needs a keep-last history with a depth greater than zero;
creating the publisher or subscription with another history throws ``std::invalid_argument``.
`Intra-process communication <https://docs.ros.org/en/rolling/ROS-Framework/nodes/Working-with-nodes/intra-process/Intra-Process-Communication.html>`__
shows more of it, and the
`rclcpp_components <https://docs.ros.org/en/rolling/p/rclcpp_components/>`__ docs show how to load several nodes
into one process.

Waiting without an executor
---------------------------

An executor calls your callbacks.
If you want to decide yourself when to take a message, use a ``rclcpp::WaitSet``:
it waits until one of its entities is ready, or a timeout expires.

.. code-block:: cpp

   // Wait for a message without an executor, using rclcpp::WaitSet.
   #include <chrono>
   #include <memory>

   #include "rclcpp/rclcpp.hpp"
   #include "std_msgs/msg/string.hpp"

   using namespace std::chrono_literals;

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     auto node = std::make_shared<rclcpp::Node>("wait_set");
     // The callback is never called: the messages are taken by hand below.
     auto sub = node->create_subscription<std_msgs::msg::String>(
       "chatter", 10, [](const std_msgs::msg::String &) {});

     rclcpp::WaitSet wait_set;
     wait_set.add_subscription(sub);

     for (int i = 0; i < 3; ++i) {
       auto result = wait_set.wait(2s);
       if (result.kind() == rclcpp::WaitResultKind::Ready) {
         std_msgs::msg::String msg;
         rclcpp::MessageInfo info;
         if (sub->take(msg, info)) {
           RCLCPP_INFO(node->get_logger(), "took '%s'", msg.data.c_str());
         }
       } else if (result.kind() == rclcpp::WaitResultKind::Timeout) {
         RCLCPP_INFO(node->get_logger(), "nothing in 2 s");
       }
     }
     rclcpp::shutdown();
     return 0;
   }

Without a publisher, every wait times out:

.. code-block:: bash

   ros2 run rclcpp_guide wait_set

.. code-block:: text

   [INFO] [wait_set]: nothing in 2 s
   [INFO] [wait_set]: nothing in 2 s
   [INFO] [wait_set]: nothing in 2 s

With the talker from :doc:`getting_started` running in another terminal, it takes one message per wait:

.. code-block:: text

   [INFO] [wait_set]: took 'Hello 3'
   [INFO] [wait_set]: took 'Hello 4'
   [INFO] [wait_set]: took 'Hello 5'
