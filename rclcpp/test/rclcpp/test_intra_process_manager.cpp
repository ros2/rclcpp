// Copyright 2015 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gmock/gmock.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#define RCLCPP_BUILDING_LIBRARY 1
#include "rclcpp/allocator/allocator_common.hpp"
#include "rclcpp/context.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/qos.hpp"
#include "rmw/types.h"
#include "rmw/qos_profiles.h"
#include "rosidl_runtime_c/message_type_support_struct.h"

// NOLINTNEXTLINE(build/include_order)
#include <rcl_interfaces/msg/log.hpp>

namespace rclcpp
{
namespace experimental
{
namespace buffers
{
namespace mock
{

class IntraProcessBufferBase
{
public:
  RCLCPP_SMART_PTR_ALIASES_ONLY(IntraProcessBufferBase)

  virtual ~IntraProcessBufferBase() {}
};

}  // namespace mock
}  // namespace buffers
}  // namespace experimental
}  // namespace rclcpp

namespace rclcpp
{
namespace experimental
{
namespace buffers
{
namespace mock
{
template<
  typename MessageT,
  typename Alloc = std::allocator<MessageT>,
  typename MessageDeleter = std::default_delete<MessageT>>
class IntraProcessBuffer : public IntraProcessBufferBase
{
public:
  using ConstMessageSharedPtr = std::shared_ptr<const MessageT>;
  using MessageUniquePtr = std::unique_ptr<MessageT>;

  RCLCPP_SMART_PTR_DEFINITIONS(IntraProcessBuffer)

  IntraProcessBuffer()
  {}

  void add(ConstMessageSharedPtr msg)
  {
    message_ptr = reinterpret_cast<std::uintptr_t>(msg.get());
    shared_msg = msg;
    ++num_msgs;
  }

  void add(MessageUniquePtr msg)
  {
    message_ptr = reinterpret_cast<std::uintptr_t>(msg.get());
    unique_msg = std::move(msg);
    ++num_msgs;
  }

  void pop(std::uintptr_t & msg_ptr)
  {
    msg_ptr = message_ptr;
    message_ptr = 0;
    --num_msgs;
  }

  size_t size() const
  {
    return num_msgs;
  }

  std::vector<ConstMessageSharedPtr> get_all_data_shared()
  {
    if (shared_msg) {
      return {shared_msg};
    } else if (unique_msg) {
      return {std::make_shared<const MessageT>(*unique_msg)};
    }
    return {};
  }

  std::vector<MessageUniquePtr> get_all_data_unique()
  {
    std::vector<MessageUniquePtr> result;
    if (shared_msg) {
      result.push_back(std::make_unique<MessageT>(*shared_msg));
    } else if (unique_msg) {
      result.push_back(std::make_unique<MessageT>(*unique_msg));
    }
    return result;
  }

private:
  // need to store the messages somewhere otherwise the memory address will be reused
  ConstMessageSharedPtr shared_msg;
  MessageUniquePtr unique_msg;

  std::uintptr_t message_ptr;
  // count add and pop
  size_t num_msgs = 0u;
};

}  // namespace mock
}  // namespace buffers
}  // namespace experimental
}  // namespace rclcpp
namespace rclcpp
{
// forward declaration
namespace experimental
{
class IntraProcessManager;
}  // namespace experimental

namespace mock
{

using IntraProcessManagerSharedPtr =
  std::shared_ptr<rclcpp::experimental::IntraProcessManager>;

using IntraProcessManagerWeakPtr =
  std::weak_ptr<rclcpp::experimental::IntraProcessManager>;

class PublisherBase
{
public:
  RCLCPP_SMART_PTR_DEFINITIONS(PublisherBase)

  explicit PublisherBase(const std::string & topic, const rclcpp::QoS & qos)
  : topic_name(topic),
    qos_profile(qos)
  {
    // Initialize a mock GID with unique data based on this pointer
    gid_.implementation_identifier = "mock_rmw";
    auto ptr_value = reinterpret_cast<std::uintptr_t>(this);
    for (size_t i = 0; i < RMW_GID_STORAGE_SIZE; ++i) {
      // The GID is wider than a pointer, so zero the bytes past the end of it. Shifting a
      // std::uintptr_t by its width or more is undefined behavior.
      gid_.data[i] = (i < sizeof(ptr_value)) ?
        static_cast<uint8_t>((ptr_value >> (i * 8)) & 0xFF) : 0;
    }
  }

  virtual ~PublisherBase()
  {}

  const char * get_topic_name() const
  {
    return topic_name.c_str();
  }

  void set_intra_process_manager(
    uint64_t intra_process_publisher_id,
    IntraProcessManagerSharedPtr ipm)
  {
    intra_process_publisher_id_ = intra_process_publisher_id;
    weak_ipm_ = ipm;
  }

  rclcpp::QoS
  get_actual_qos() const
  {
    return qos_profile;
  }

  bool
  is_durability_transient_local() const
  {
    return qos_profile.durability() == rclcpp::DurabilityPolicy::TransientLocal;
  }

  const rosidl_message_type_support_t &
  get_message_type_support_handle() const
  {
    return type_support_;
  }

  const rmw_gid_t &
  get_gid() const
  {
    return gid_;
  }

  bool
  operator==([[maybe_unused]] const rmw_gid_t & gid) const
  {
    return false;
  }

  bool
  operator==([[maybe_unused]] const rmw_gid_t * gid) const
  {
    return false;
  }

  uint64_t intra_process_publisher_id_;
  IntraProcessManagerWeakPtr weak_ipm_;

private:
  std::string topic_name;
  rclcpp::QoS qos_profile;
  rmw_gid_t gid_;
  rosidl_message_type_support_t type_support_{};
};

struct PublisherBaseForMatchingTest
{
  using SharedPtr = PublisherBase::SharedPtr;

  struct WeakPtr : public PublisherBase::WeakPtr
  {
    using Base = PublisherBase::WeakPtr;
    using Base::Base;
    using Base::operator=;

    inline static thread_local std::function<void()> after_lock;

    SharedPtr lock() const
    {
      auto publisher = Base::lock();
      if (publisher && after_lock) {
        auto callback = std::exchange(after_lock, nullptr);
        callback();
      }
      return publisher;
    }
  };
};

template<typename T, typename Alloc = std::allocator<void>>
class Publisher : public PublisherBase
{
public:
  using MessageAllocTraits = allocator::AllocRebind<T, Alloc>;
  using MessageAlloc = typename MessageAllocTraits::allocator_type;
  using MessageDeleter = allocator::Deleter<MessageAlloc, T>;
  using MessageUniquePtr = std::unique_ptr<T, MessageDeleter>;
  using MessageSharedPtr = std::shared_ptr<T>;

  RCLCPP_SMART_PTR_DEFINITIONS(Publisher<T, Alloc>)

  explicit Publisher(const std::string & topic, const rclcpp::QoS & qos)
  : PublisherBase(topic, qos)
  {
    auto allocator = std::make_shared<Alloc>();
    message_allocator_ = std::make_shared<MessageAlloc>(*allocator.get());
    if (qos.durability() == rclcpp::DurabilityPolicy::TransientLocal) {
      buffer = std::make_shared<rclcpp::experimental::buffers::mock::IntraProcessBuffer<T>>();
    }
  }

  // The following functions use the IntraProcessManager
  // so they are declared after including it to avoid "invalid use of incomplete type"
  void publish(MessageUniquePtr msg);

  std::shared_ptr<MessageAlloc> message_allocator_;
  typename rclcpp::experimental::buffers::mock::IntraProcessBuffer<T>::SharedPtr buffer{nullptr};
};

}  // namespace mock
}  // namespace rclcpp

namespace rclcpp
{
namespace experimental
{
namespace mock
{

class SubscriptionIntraProcessBase
{
public:
  RCLCPP_SMART_PTR_ALIASES_ONLY(SubscriptionIntraProcessBase)

  explicit SubscriptionIntraProcessBase(
    [[maybe_unused]] rclcpp::Context::SharedPtr context,
    const std::string & topic,
    const rclcpp::QoS & qos)
  : topic_name(topic), qos_profile(qos)
  {
    // This function is intentionally left empty.
  }

  virtual ~SubscriptionIntraProcessBase() {}

  virtual bool
  use_take_shared_method() const = 0;

  QoS
  get_actual_qos()
  {
    return qos_profile;
  }

  const char *
  get_topic_name()
  {
    return topic_name.c_str();
  }

  bool
  is_durability_transient_local() const
  {
    return qos_profile.durability() == rclcpp::DurabilityPolicy::TransientLocal;
  }

  virtual
  size_t
  available_capacity() const = 0;

  std::string topic_name;
  rclcpp::QoS qos_profile;
};

template<
  typename MessageT,
  typename Alloc = std::allocator<void>,
  typename Deleter = std::default_delete<MessageT>,
  typename ROSMessageType = MessageT
>
class SubscriptionIntraProcessBuffer : public SubscriptionIntraProcessBase
{
public:
  RCLCPP_SMART_PTR_DEFINITIONS(SubscriptionIntraProcessBuffer)

  explicit SubscriptionIntraProcessBuffer(const std::string & topic, const rclcpp::QoS & qos)
  : SubscriptionIntraProcessBase(nullptr, topic, qos), take_shared_method(false)
  {
    buffer = std::make_unique<rclcpp::experimental::buffers::mock::IntraProcessBuffer<MessageT>>();
  }

  void
  provide_intra_process_message(std::shared_ptr<const MessageT> msg)
  {
    buffer->add(msg);
  }

  void
  provide_intra_process_message(std::unique_ptr<MessageT> msg)
  {
    buffer->add(std::move(msg));
  }

  void
  provide_intra_process_data(std::shared_ptr<const MessageT> msg)
  {
    buffer->add(msg);
  }

  void
  provide_intra_process_data(std::unique_ptr<MessageT> msg)
  {
    buffer->add(std::move(msg));
  }

  std::uintptr_t
  pop()
  {
    std::uintptr_t ptr;
    buffer->pop(ptr);
    return ptr;
  }

  bool
  use_take_shared_method() const override
  {
    return take_shared_method;
  }

  size_t
  available_capacity() const override
  {
    return qos_profile.depth() - buffer->size();
  }

  bool take_shared_method;

  typename rclcpp::experimental::buffers::mock::IntraProcessBuffer<MessageT>::UniquePtr buffer;
};

template<
  typename MessageT,
  typename Alloc = std::allocator<MessageT>,
  typename Deleter = std::default_delete<MessageT>>
class SubscriptionIntraProcess : public SubscriptionIntraProcessBuffer<
    MessageT,
    Alloc,
    Deleter
>
{
public:
  RCLCPP_SMART_PTR_DEFINITIONS(SubscriptionIntraProcess)

  explicit SubscriptionIntraProcess(const std::string & topic, const rclcpp::QoS & qos)
  : SubscriptionIntraProcessBuffer<MessageT, Alloc, Deleter>(topic, qos)
  {
  }
};

}  // namespace mock
}  // namespace experimental
}  // namespace rclcpp

// Prevent the header files of the mocked classes to be included
#define RCLCPP__PUBLISHER_HPP_
#define RCLCPP__PUBLISHER_BASE_HPP_
#define RCLCPP__EXPERIMENTAL__BUFFERS__INTRA_PROCESS_BUFFER_HPP_
#define RCLCPP__EXPERIMENTAL__SUBSCRIPTION_INTRA_PROCESS_HPP_
#define RCLCPP__EXPERIMENTAL__SUBSCRIPTION_INTRA_PROCESS_BUFFER_HPP_
#define RCLCPP__EXPERIMENTAL__SUBSCRIPTION_INTRA_PROCESS_BASE_HPP_
// Force ipm to use our mock publisher class.
#define Publisher mock::Publisher
#define PublisherBase mock::PublisherBaseForMatchingTest
#define IntraProcessBufferBase mock::IntraProcessBufferBase
#define IntraProcessBuffer mock::IntraProcessBuffer
#define SubscriptionIntraProcessBase mock::SubscriptionIntraProcessBase
#define SubscriptionIntraProcessBuffer mock::SubscriptionIntraProcessBuffer
#define SubscriptionIntraProcess mock::SubscriptionIntraProcess
#include "../src/rclcpp/intra_process_manager.cpp"  // NOLINT
#undef Publisher
#undef PublisherBase
#undef IntraProcessBuffer
#undef SubscriptionIntraProcessBase
#undef SubscriptionIntraProcess

using ::testing::_;
using ::testing::UnorderedElementsAre;

namespace rclcpp
{
namespace mock
{

template<typename T, typename Alloc>
void Publisher<T, Alloc>::publish(MessageUniquePtr msg)
{
  auto ipm = weak_ipm_.lock();
  if (!ipm) {
    throw std::runtime_error(
            "intra process publish called after destruction of intra process manager");
  }
  if (!msg) {
    throw std::runtime_error("cannot publish msg which is a null pointer");
  }

  if (buffer) {
    auto shared_msg = ipm->template do_intra_process_publish_and_return_shared<T, T, Alloc>(
      intra_process_publisher_id_,
      std::move(msg),
      *message_allocator_);
    buffer->add(shared_msg);
  } else {
    ipm->template do_intra_process_publish<T, T, Alloc>(
      intra_process_publisher_id_,
      std::move(msg),
      *message_allocator_);
  }
}

}  // namespace mock
}  // namespace rclcpp

/*
 * This tests how the class connects and disconnects publishers and subscriptions:
 * - Creates 2 publishers on different topics and a subscription to one of them.
 *   Add everything to the intra-process manager.
 * - All the entities are expected to have different ids.
 * - Check the subscriptions count for each publisher.
 * - One of the publishers is expected to have 1 subscription, while the other 0.
 * - Check the subscription count for a non existing publisher id, should return 0.
 * - Add a new publisher and a new subscription both with reliable QoS.
 * - The subscriptions count of the previous publisher is expected to remain unchanged,
 *   while the new publisher is expected to have 2 subscriptions (it's compatible with both QoS).
 * - Remove the just added subscriptions.
 * - The count for the last publisher is expected to decrease to 1.
 */
TEST(TestIntraProcessManager, add_pub_sub) {
  using IntraProcessManagerT = rclcpp::experimental::IntraProcessManager;
  using MessageT = rcl_interfaces::msg::Log;
  using PublisherT = rclcpp::mock::Publisher<MessageT>;
  using SubscriptionIntraProcessT = rclcpp::experimental::mock::SubscriptionIntraProcess<MessageT>;

  auto ipm = std::make_shared<IntraProcessManagerT>();

  auto p1 = std::make_shared<PublisherT>("topic", rclcpp::QoS(10).best_effort());

  auto p2 = std::make_shared<PublisherT>("different_topic_name", rclcpp::QoS(10).best_effort());

  auto s1 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10).best_effort());

  auto p1_id = ipm->add_publisher(p1);
  auto p2_id = ipm->add_publisher(p2);
  auto s1_id = ipm->template add_subscription<MessageT>(s1);

  bool unique_ids = p1_id != p2_id && p2_id != s1_id;
  ASSERT_TRUE(unique_ids);

  // p1 has 1 subcription, s1
  size_t p1_subs = ipm->get_subscription_count(p1_id);
  // p2 has 0 subscriptions
  size_t p2_subs = ipm->get_subscription_count(p2_id);
  // Non-existent publisher_id has 0 subscriptions
  size_t non_existing_pub_subs = ipm->get_subscription_count(42);
  ASSERT_EQ(1u, p1_subs);
  ASSERT_EQ(0u, p2_subs);
  ASSERT_EQ(0u, non_existing_pub_subs);

  auto p3 = std::make_shared<PublisherT>("topic", rclcpp::QoS(10).reliable());

  auto s2 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10).reliable());

  // s2 may be able to communicate with p1 depending on the RMW
  auto s2_id = ipm->template add_subscription<MessageT>(s2);
  // p3 can definitely communicate with s2, may be able to communicate with s1 depending on the RMW
  auto p3_id = ipm->add_publisher(p3);

  // p1 definitely matches subscription s1, since the topic name and QoS match exactly.
  // If the RMW can match best-effort publishers to reliable subscriptions (like Zenoh can),
  // then p1 will also match s2.
  p1_subs = ipm->get_subscription_count(p1_id);
  // No subscriptions with a topic name of "different_topic_name" were added.
  p2_subs = ipm->get_subscription_count(p2_id);
  // On all current RMWs (DDS and Zenoh), a reliable publisher like p3 can communicate with both
  // reliable and best-effort subscriptions (s1 and s2).
  size_t p3_subs = ipm->get_subscription_count(p3_id);

  rclcpp::QoSCheckCompatibleResult qos_compatible =
    rclcpp::qos_check_compatible(p1->get_actual_qos(), s2->get_actual_qos());
  if (qos_compatible.compatibility == rclcpp::QoSCompatibility::Error) {
    ASSERT_EQ(1u, p1_subs);
  } else {
    ASSERT_EQ(2u, p1_subs);
  }
  ASSERT_EQ(0u, p2_subs);
  ASSERT_EQ(2u, p3_subs);

  ipm->remove_subscription(s2_id);
  p1_subs = ipm->get_subscription_count(p1_id);
  p2_subs = ipm->get_subscription_count(p2_id);
  p3_subs = ipm->get_subscription_count(p3_id);
  ASSERT_EQ(1u, p1_subs);
  ASSERT_EQ(0u, p2_subs);
  ASSERT_EQ(1u, p3_subs);
}

TEST(TestIntraProcessManager, releases_matched_publisher_outside_the_lock) {
  using IntraProcessManagerT = rclcpp::experimental::IntraProcessManager;
  using PublisherT = rclcpp::mock::Publisher<rcl_interfaces::msg::Log>;
  using PublisherWeakPtr = rclcpp::mock::PublisherBaseForMatchingTest::WeakPtr;

  IntraProcessManagerT ipm;
  uint64_t publisher_id = 0;
  std::future<void> removal;
  bool removed_before_destruction_finished = false;

  auto publisher = std::shared_ptr<PublisherT>(
    new PublisherT("topic", rclcpp::QoS(10)),
    [&](PublisherT * released_publisher) {
      // Request the write lock from another thread to keep the regression bounded.
      removal = std::async(std::launch::async, [&] {ipm.remove_publisher(publisher_id);});
      const auto status = removal.wait_for(std::chrono::seconds(5));
      removed_before_destruction_finished = status == std::future_status::ready;
      delete released_publisher;
    });
  publisher_id = ipm.add_publisher(publisher);
  const auto gid = publisher->get_gid();

  // If matching acquires a reference, drop the external owner immediately afterwards, so
  // that matching has to destroy the publisher.
  PublisherWeakPtr::after_lock = [&] {publisher.reset();};
  EXPECT_TRUE(ipm.matches_any_publishers(&gid));
  PublisherWeakPtr::after_lock = nullptr;
  // Matching must not acquire a reference, therefore the external owner was not dropped.
  EXPECT_NE(nullptr, publisher);
  publisher.reset();
  removal.get();

  EXPECT_TRUE(removed_before_destruction_finished);
  EXPECT_FALSE(ipm.matches_any_publishers(&gid));
}

TEST(TestIntraProcessManager, add_subscription_releases_publisher_outside_the_lock) {
  using IntraProcessManagerT = rclcpp::experimental::IntraProcessManager;
  using MessageT = rcl_interfaces::msg::Log;
  using PublisherT = rclcpp::mock::Publisher<MessageT>;
  using SubscriptionIntraProcessT = rclcpp::experimental::mock::SubscriptionIntraProcess<MessageT>;
  using PublisherWeakPtr = rclcpp::mock::PublisherBaseForMatchingTest::WeakPtr;

  IntraProcessManagerT ipm;
  uint64_t publisher_id = 0;
  std::future<void> removal;
  bool removed_before_destruction_finished = false;

  auto publisher = std::shared_ptr<PublisherT>(
    new PublisherT("topic", rclcpp::QoS(10)),
    [&](PublisherT * released_publisher) {
      // Request the write lock from another thread to keep the regression bounded.
      removal = std::async(std::launch::async, [&] {ipm.remove_publisher(publisher_id);});
      const auto status = removal.wait_for(std::chrono::seconds(5));
      removed_before_destruction_finished = status == std::future_status::ready;
      delete released_publisher;
    });
  publisher_id = ipm.add_publisher(publisher);

  // Drop the external owner right after matching acquires its reference, so that
  // add_subscription() becomes the last owner of the publisher.
  PublisherWeakPtr::after_lock = [&] {publisher.reset();};
  auto subscription = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  ipm.template add_subscription<MessageT>(subscription);
  PublisherWeakPtr::after_lock = nullptr;
  EXPECT_EQ(nullptr, publisher);
  removal.get();

  EXPECT_TRUE(removed_before_destruction_finished);
  EXPECT_EQ(0u, ipm.get_subscription_count(publisher_id));
}

/*
 * This tests the minimal usage of the class where there is a single subscription per publisher:
 * - Publishes a unique_ptr message with a subscription requesting ownership.
 * - The received message is expected to be the same.
 * - Remove the first subscription from ipm and add a new one.
 * - Publishes a unique_ptr message with a subscription not requesting ownership.
 * - The received message is expected to be the same, the first subscription do not receive it.
 * - Publishes a unique_ptr message with a subscription not requesting ownership.
 * - The received message is expected to be the same.
 */
TEST(TestIntraProcessManager, single_subscription) {
  using IntraProcessManagerT = rclcpp::experimental::IntraProcessManager;
  using MessageT = rcl_interfaces::msg::Log;
  using PublisherT = rclcpp::mock::Publisher<MessageT>;
  using SubscriptionIntraProcessT = rclcpp::experimental::mock::SubscriptionIntraProcess<MessageT>;

  auto ipm = std::make_shared<IntraProcessManagerT>();

  auto p1 = std::make_shared<PublisherT>("topic", rclcpp::QoS(10));
  auto p1_id = ipm->add_publisher(p1);
  p1->set_intra_process_manager(p1_id, ipm);

  auto s1 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s1->take_shared_method = false;
  auto s1_id = ipm->template add_subscription<MessageT>(s1);

  auto unique_msg = std::make_unique<MessageT>();
  auto original_message_pointer = reinterpret_cast<std::uintptr_t>(unique_msg.get());
  p1->publish(std::move(unique_msg));
  auto received_message_pointer_1 = s1->pop();
  ASSERT_EQ(original_message_pointer, received_message_pointer_1);

  ipm->remove_subscription(s1_id);
  auto s2 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s2->take_shared_method = true;
  auto s2_id = ipm->template add_subscription<MessageT>(s2);
  (void)s2_id;

  unique_msg = std::make_unique<MessageT>();
  original_message_pointer = reinterpret_cast<std::uintptr_t>(unique_msg.get());
  p1->publish(std::move(unique_msg));
  received_message_pointer_1 = s1->pop();
  auto received_message_pointer_2 = s2->pop();
  ASSERT_EQ(original_message_pointer, received_message_pointer_2);
  ASSERT_EQ(0u, received_message_pointer_1);

  unique_msg = std::make_unique<MessageT>();
  original_message_pointer = reinterpret_cast<std::uintptr_t>(unique_msg.get());
  p1->publish(std::move(unique_msg));
  received_message_pointer_2 = s2->pop();
  ASSERT_EQ(original_message_pointer, received_message_pointer_2);
}

/*
 * This tests the usage of the class where there are multiple subscriptions of the same type:
 * - Publishes a unique_ptr message with 2 subscriptions requesting ownership.
 * - One is expected to receive the published message, while the other will receive a copy.
 * - Publishes a unique_ptr message with 2 subscriptions not requesting ownership.
 * - Both received messages are expected to be the same as the published one.
 * - Publishes a unique_ptr message with 2 subscriptions requesting ownership.
 * - Both received messages are expected to be a copy of the published one.
 * - Publishes a unique_ptr message with 2 subscriptions not requesting ownership.
 * - Both received messages are expected to be the same as the published one.
 */
TEST(TestIntraProcessManager, multiple_subscriptions_same_type) {
  using IntraProcessManagerT = rclcpp::experimental::IntraProcessManager;
  using MessageT = rcl_interfaces::msg::Log;
  using PublisherT = rclcpp::mock::Publisher<MessageT>;
  using SubscriptionIntraProcessT = rclcpp::experimental::mock::SubscriptionIntraProcess<MessageT>;

  auto ipm = std::make_shared<IntraProcessManagerT>();

  auto p1 = std::make_shared<PublisherT>("topic", rclcpp::QoS(10));
  auto p1_id = ipm->add_publisher(p1);
  p1->set_intra_process_manager(p1_id, ipm);

  auto s1 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s1->take_shared_method = false;
  auto s1_id = ipm->template add_subscription<MessageT>(s1);

  auto s2 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s2->take_shared_method = false;
  auto s2_id = ipm->template add_subscription<MessageT>(s2);

  auto unique_msg = std::make_unique<MessageT>();
  auto original_message_pointer = reinterpret_cast<std::uintptr_t>(unique_msg.get());
  p1->publish(std::move(unique_msg));
  bool received_original_1 = s1->pop() == original_message_pointer;
  bool received_original_2 = s2->pop() == original_message_pointer;
  std::vector<bool> received_original_vec =
  {received_original_1, received_original_2};
  ASSERT_THAT(received_original_vec, UnorderedElementsAre(true, false));

  ipm->remove_subscription(s1_id);
  ipm->remove_subscription(s2_id);

  auto s3 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s3->take_shared_method = true;
  auto s3_id = ipm->template add_subscription<MessageT>(s3);

  auto s4 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s4->take_shared_method = true;
  auto s4_id = ipm->template add_subscription<MessageT>(s4);

  unique_msg = std::make_unique<MessageT>();
  original_message_pointer = reinterpret_cast<std::uintptr_t>(unique_msg.get());
  p1->publish(std::move(unique_msg));
  auto received_message_pointer_3 = s3->pop();
  auto received_message_pointer_4 = s4->pop();
  ASSERT_EQ(original_message_pointer, received_message_pointer_3);
  ASSERT_EQ(original_message_pointer, received_message_pointer_4);

  ipm->remove_subscription(s3_id);
  ipm->remove_subscription(s4_id);

  auto s5 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s5->take_shared_method = false;
  auto s5_id = ipm->template add_subscription<MessageT>(s5);

  auto s6 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s6->take_shared_method = false;
  auto s6_id = ipm->template add_subscription<MessageT>(s6);

  unique_msg = std::make_unique<MessageT>();
  original_message_pointer = reinterpret_cast<std::uintptr_t>(unique_msg.get());
  p1->publish(std::move(unique_msg));
  auto received_message_pointer_5 = s5->pop();
  auto received_message_pointer_6 = s6->pop();
  ASSERT_NE(original_message_pointer, received_message_pointer_5);
  // Someone gets the original unique_ptr, the last one to take.
  ASSERT_EQ(original_message_pointer, received_message_pointer_6);

  ipm->remove_subscription(s5_id);
  ipm->remove_subscription(s6_id);

  auto s7 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s7->take_shared_method = true;
  auto s7_id = ipm->template add_subscription<MessageT>(s7);
  (void)s7_id;

  auto s8 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s8->take_shared_method = true;
  auto s8_id = ipm->template add_subscription<MessageT>(s8);
  (void)s8_id;

  unique_msg = std::make_unique<MessageT>();
  original_message_pointer = reinterpret_cast<std::uintptr_t>(unique_msg.get());
  p1->publish(std::move(unique_msg));
  auto received_message_pointer_7 = s7->pop();
  auto received_message_pointer_8 = s8->pop();
  ASSERT_EQ(original_message_pointer, received_message_pointer_7);
  ASSERT_EQ(original_message_pointer, received_message_pointer_8);
}

/*
 * This tests the usage of the class where there are multiple subscriptions of different types:
 * - Publishes a unique_ptr message with 1 subscription requesting ownership and 1 not.
 * - The one requesting ownership is expected to receive the published message,
 *   while the other is expected to receive a copy.
 * - Publishes a unique_ptr message with 2 subscriptions requesting ownership and 1 not.
 * - One of the subscriptions requesting ownership is expected to receive the published message,
 *   while both other subscriptions are expected to receive different copies.
 * - Publishes a unique_ptr message with 2 subscriptions requesting ownership and 2 not.
 * - The 2 subscriptions not requesting ownership are expected to both receive the same copy
 *   of the message, one of the subscription requesting ownership is expected to receive a
 *   different copy, while the last is expected to receive the published message.
 * - Publishes a unique_ptr message with 1 subscription requesting ownership and 1 not.
 * - The subscription requesting ownership is expected to receive the published message, while
 *   the other is expected to receive a copy of the message
 */
TEST(TestIntraProcessManager, multiple_subscriptions_different_type) {
  using IntraProcessManagerT = rclcpp::experimental::IntraProcessManager;
  using MessageT = rcl_interfaces::msg::Log;
  using PublisherT = rclcpp::mock::Publisher<MessageT>;
  using SubscriptionIntraProcessT = rclcpp::experimental::mock::SubscriptionIntraProcess<MessageT>;

  auto ipm = std::make_shared<IntraProcessManagerT>();

  auto p1 = std::make_shared<PublisherT>("topic", rclcpp::QoS(10));
  auto p1_id = ipm->add_publisher(p1);
  p1->set_intra_process_manager(p1_id, ipm);

  auto s1 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s1->take_shared_method = true;
  auto s1_id = ipm->template add_subscription<MessageT>(s1);

  auto s2 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s2->take_shared_method = false;
  auto s2_id = ipm->template add_subscription<MessageT>(s2);

  auto unique_msg = std::make_unique<MessageT>();
  auto original_message_pointer = reinterpret_cast<std::uintptr_t>(unique_msg.get());
  p1->publish(std::move(unique_msg));
  auto received_message_pointer_1 = s1->pop();
  auto received_message_pointer_2 = s2->pop();
  ASSERT_NE(original_message_pointer, received_message_pointer_1);
  ASSERT_EQ(original_message_pointer, received_message_pointer_2);

  ipm->remove_subscription(s1_id);
  ipm->remove_subscription(s2_id);

  auto s3 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s3->take_shared_method = false;
  auto s3_id = ipm->template add_subscription<MessageT>(s3);

  auto s4 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s4->take_shared_method = false;
  auto s4_id = ipm->template add_subscription<MessageT>(s4);

  auto s5 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s5->take_shared_method = true;
  auto s5_id = ipm->template add_subscription<MessageT>(s5);

  unique_msg = std::make_unique<MessageT>();
  original_message_pointer = reinterpret_cast<std::uintptr_t>(unique_msg.get());
  p1->publish(std::move(unique_msg));
  auto received_message_pointer_3 = s3->pop();
  auto received_message_pointer_4 = s4->pop();
  auto received_message_pointer_5 = s5->pop();
  bool received_original_3 = received_message_pointer_3 == original_message_pointer;
  bool received_original_4 = received_message_pointer_4 == original_message_pointer;
  bool received_original_5 = received_message_pointer_5 == original_message_pointer;
  std::vector<bool> received_original_vec =
  {received_original_3, received_original_4, received_original_5};
  ASSERT_THAT(received_original_vec, UnorderedElementsAre(true, false, false));
  ASSERT_NE(received_message_pointer_3, received_message_pointer_4);
  ASSERT_NE(received_message_pointer_5, received_message_pointer_3);
  ASSERT_NE(received_message_pointer_5, received_message_pointer_4);

  ipm->remove_subscription(s3_id);
  ipm->remove_subscription(s4_id);
  ipm->remove_subscription(s5_id);

  auto s6 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s6->take_shared_method = true;
  auto s6_id = ipm->template add_subscription<MessageT>(s6);

  auto s7 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s7->take_shared_method = true;
  auto s7_id = ipm->template add_subscription<MessageT>(s7);

  auto s8 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s8->take_shared_method = false;
  auto s8_id = ipm->template add_subscription<MessageT>(s8);

  auto s9 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s9->take_shared_method = false;
  auto s9_id = ipm->template add_subscription<MessageT>(s9);

  unique_msg = std::make_unique<MessageT>();
  original_message_pointer = reinterpret_cast<std::uintptr_t>(unique_msg.get());
  p1->publish(std::move(unique_msg));
  auto received_message_pointer_6 = s6->pop();
  auto received_message_pointer_7 = s7->pop();
  auto received_message_pointer_8 = s8->pop();
  auto received_message_pointer_9 = s9->pop();
  bool received_original_8 = received_message_pointer_8 == original_message_pointer;
  bool received_original_9 = received_message_pointer_9 == original_message_pointer;
  received_original_vec = {received_original_8, received_original_9};
  ASSERT_EQ(received_message_pointer_6, received_message_pointer_7);
  ASSERT_NE(original_message_pointer, received_message_pointer_6);
  ASSERT_NE(original_message_pointer, received_message_pointer_7);
  ASSERT_THAT(received_original_vec, UnorderedElementsAre(true, false));
  ASSERT_NE(received_message_pointer_8, received_message_pointer_6);
  ASSERT_NE(received_message_pointer_9, received_message_pointer_6);

  ipm->remove_subscription(s6_id);
  ipm->remove_subscription(s7_id);
  ipm->remove_subscription(s8_id);
  ipm->remove_subscription(s9_id);

  auto s10 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s10->take_shared_method = false;
  auto s10_id = ipm->template add_subscription<MessageT>(s10);
  (void)s10_id;

  auto s11 = std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(10));
  s11->take_shared_method = true;
  auto s11_id = ipm->template add_subscription<MessageT>(s11);
  (void)s11_id;

  unique_msg = std::make_unique<MessageT>();
  original_message_pointer = reinterpret_cast<std::uintptr_t>(unique_msg.get());
  p1->publish(std::move(unique_msg));
  auto received_message_pointer_10 = s10->pop();
  auto received_message_pointer_11 = s11->pop();
  EXPECT_EQ(original_message_pointer, received_message_pointer_10);
  EXPECT_NE(original_message_pointer, received_message_pointer_11);
}

/*
 * This tests the method "lowest_available_capacity":
 * - Creates 1 publisher.
 * - The available buffer capacity should be at least history size.
 * - Add 2 subscribers.
 * - Add everything to the intra-process manager.
 * - All the entities are expected to have different ids.
 * - Check the subscriptions count for the publisher.
 * - The available buffer capacity should be the history size.
 * - Publish one message (without receiving it).
 * - The available buffer capacity should decrease by 1.
 * - Publish another message (without receiving it).
 * - The available buffer capacity should decrease by 1.
 * - One subscriber receives one message.
 * - The available buffer capacity should stay the same,
 *   as the other subscriber still has not freed its buffer.
 * - The other subscriber receives one message.
 * - The available buffer capacity should increase by 1.
 * - One subscription goes out of scope.
 * - The available buffer capacity should not change.
 */
TEST(TestIntraProcessManager, lowest_available_capacity) {
  using IntraProcessManagerT = rclcpp::experimental::IntraProcessManager;
  using MessageT = rcl_interfaces::msg::Log;
  using PublisherT = rclcpp::mock::Publisher<MessageT>;
  using SubscriptionIntraProcessT = rclcpp::experimental::mock::SubscriptionIntraProcess<MessageT>;

  constexpr auto history_depth = 10u;

  auto ipm = std::make_shared<IntraProcessManagerT>();

  auto p1 = std::make_shared<PublisherT>("topic", rclcpp::QoS(history_depth).best_effort());

  auto s1 =
    std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(history_depth).best_effort());
  auto s2 =
    std::make_shared<SubscriptionIntraProcessT>("topic", rclcpp::QoS(history_depth).best_effort());

  auto p1_id = ipm->add_publisher(p1);
  p1->set_intra_process_manager(p1_id, ipm);

  auto c1 = ipm->lowest_available_capacity(p1_id);

  ASSERT_LE(0u, c1);

  auto s1_id = ipm->template add_subscription<MessageT>(s1);
  auto s2_id = ipm->template add_subscription<MessageT>(s2);

  bool unique_ids = s1_id != s2_id && p1_id != s1_id;
  ASSERT_TRUE(unique_ids);

  size_t p1_subs = ipm->get_subscription_count(p1_id);
  size_t non_existing_pub_subs = ipm->get_subscription_count(42);
  ASSERT_EQ(2u, p1_subs);
  ASSERT_EQ(0u, non_existing_pub_subs);

  c1 = ipm->lowest_available_capacity(p1_id);
  auto non_existing_pub_c = ipm->lowest_available_capacity(42);

  ASSERT_EQ(history_depth, c1);
  ASSERT_EQ(0u, non_existing_pub_c);

  auto unique_msg = std::make_unique<MessageT>();
  p1->publish(std::move(unique_msg));

  c1 = ipm->lowest_available_capacity(p1_id);
  ASSERT_EQ(history_depth - 1u, c1);

  unique_msg = std::make_unique<MessageT>();
  p1->publish(std::move(unique_msg));

  c1 = ipm->lowest_available_capacity(p1_id);
  ASSERT_EQ(history_depth - 2u, c1);

  s1->pop();

  c1 = ipm->lowest_available_capacity(p1_id);
  ASSERT_EQ(history_depth - 2u, c1);

  s2->pop();

  c1 = ipm->lowest_available_capacity(p1_id);
  ASSERT_EQ(history_depth - 1u, c1);

  ipm->get_subscription_intra_process(s1_id).reset();

  c1 = ipm->lowest_available_capacity(p1_id);
  ASSERT_EQ(history_depth - 1u, c1);
}

/*
 * This tests the check inside add_publisher for transient_local
 * durability publishers
 * - add_publisher should throw runtime_error when no valid buffer ptr
 * is passed with a transient_local publisher
 */
TEST(TestIntraProcessManager, transient_local_invalid_buffer) {
  using IntraProcessManagerT = rclcpp::experimental::IntraProcessManager;
  using MessageT = rcl_interfaces::msg::Log;
  using PublisherT = rclcpp::mock::Publisher<MessageT>;
  constexpr auto history_depth = 10u;

  auto ipm = std::make_shared<IntraProcessManagerT>();

  auto p1 = std::make_shared<PublisherT>("topic", rclcpp::QoS(history_depth).transient_local());

  ASSERT_THROW(
  {
    ipm->add_publisher(p1, nullptr);
  }, std::runtime_error);
}

/*
 * This tests publishing function for transient_local durability publihers
 * - A message is published before three transient_local subscriptions are added to
 * ipm. Two of the subscriptions use take_shared method. Delivery of the message is verified
 * along with the contents and pointer addresses from the subscriptions.
 */
TEST(TestIntraProcessManager, transient_local) {
  using IntraProcessManagerT = rclcpp::experimental::IntraProcessManager;
  using MessageT = rcl_interfaces::msg::Log;
  using PublisherT = rclcpp::mock::Publisher<MessageT>;
  using SubscriptionIntraProcessT = rclcpp::experimental::mock::SubscriptionIntraProcess<MessageT>;

  constexpr auto history_depth = 10u;

  auto ipm = std::make_shared<IntraProcessManagerT>();

  auto p1 = std::make_shared<PublisherT>("topic", rclcpp::QoS(history_depth).transient_local());

  auto s1 = std::make_shared<SubscriptionIntraProcessT>(
    "topic", rclcpp::QoS(history_depth).transient_local());
  auto s2 = std::make_shared<SubscriptionIntraProcessT>(
    "topic", rclcpp::QoS(history_depth).transient_local());
  auto s3 = std::make_shared<SubscriptionIntraProcessT>(
    "topic", rclcpp::QoS(history_depth).transient_local());

  s1->take_shared_method = false;
  s2->take_shared_method = true;
  s3->take_shared_method = true;

  auto p1_id = ipm->add_publisher(p1, p1->buffer);

  p1->set_intra_process_manager(p1_id, ipm);

  auto unique_msg = std::make_unique<MessageT>();
  unique_msg->msg = "Test";
  p1->publish(std::move(unique_msg));

  ipm->template add_subscription<MessageT>(s1);
  ipm->template add_subscription<MessageT>(s2);
  ipm->template add_subscription<MessageT>(s3);

  auto received_message_pointer_1 = s1->pop();
  auto received_message_pointer_2 = s2->pop();
  auto received_message_pointer_3 = s3->pop();
  ASSERT_NE(0u, received_message_pointer_1);
  ASSERT_NE(0u, received_message_pointer_2);
  ASSERT_NE(0u, received_message_pointer_3);
  ASSERT_EQ(received_message_pointer_3, received_message_pointer_2);
  ASSERT_EQ(
    reinterpret_cast<MessageT *>(received_message_pointer_1)->msg,
    reinterpret_cast<MessageT *>(received_message_pointer_2)->msg);
  ASSERT_EQ(
    reinterpret_cast<MessageT *>(received_message_pointer_1)->msg,
    reinterpret_cast<MessageT *>(received_message_pointer_3)->msg);
  ASSERT_EQ("Test", reinterpret_cast<MessageT *>(received_message_pointer_1)->msg);
}
