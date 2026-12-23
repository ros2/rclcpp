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

#include "rclcpp/experimental/intra_process_manager.hpp"

#include <atomic>
#include <cstring>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

namespace rclcpp
{
namespace
{

/// Type hash of a type support, with version ROSIDL_TYPE_HASH_VERSION_UNSET if there is none.
rosidl_type_hash_t
get_type_hash(const struct rosidl_message_type_support_t & type_support)
{
  if (type_support.get_type_hash_func) {
    const rosidl_type_hash_t * hash = type_support.get_type_hash_func(&type_support);
    if (hash) {
      return *hash;
    }
  }
  return rosidl_get_zero_initialized_type_hash();
}

}  // namespace
namespace experimental
{

static std::atomic<uint64_t> _next_unique_id {1};

IntraProcessManager::IntraProcessManager()
{}

IntraProcessManager::~IntraProcessManager()
{}

uint64_t
IntraProcessManager::add_publisher(
  const rclcpp::PublisherBase::SharedPtr & publisher,
  const rclcpp::experimental::buffers::IntraProcessBufferBase::SharedPtr & buffer)
{
  return add_publisher(publisher, buffer, nullptr);
}

uint64_t
IntraProcessManager::add_publisher(
  const rclcpp::PublisherBase::SharedPtr & publisher,
  const rclcpp::experimental::buffers::IntraProcessBufferBase::SharedPtr & buffer,
  SerializedBufferSnapshotFn buffer_snapshot)
{
  std::unique_lock<std::shared_timed_mutex> lock(mutex_);

  uint64_t pub_id = IntraProcessManager::get_next_unique_id();

  publishers_[pub_id] = publisher;
  if (publisher->is_durability_transient_local()) {
    if (buffer) {
      publisher_buffers_[pub_id] = buffer;
      if (buffer_snapshot) {
        publisher_buffer_snapshots_[pub_id] = std::move(buffer_snapshot);
      }
    } else {
      throw std::runtime_error(
              "transient_local publisher needs to pass"
              "a valid publisher buffer ptr when calling add_publisher()");
    }
  }

  // Add GID to publisher info mapping for fast lookups (stores both ID and weak_ptr)
  gid_to_publisher_info_[publisher->get_gid()] = {pub_id, publisher};

  // Initialize the subscriptions storage for this publisher.
  pub_to_subs_[pub_id] = SplittedSubscriptions();

  // create an entry for the publisher id and populate with already existing subscriptions
  for (auto & pair : subscriptions_) {
    auto subscription = pair.second.lock();
    if (!subscription) {
      continue;
    }
    if (can_communicate(publisher, subscription)) {
      uint64_t sub_id = pair.first;
      insert_sub_id_for_pub(sub_id, pub_id, subscription->use_take_shared_method());
    }
  }

  for (auto & pair : generic_subscriptions_) {
    auto subscription = pair.second.lock();
    if (!subscription) {
      continue;
    }
    if (can_communicate_generic(publisher, pair.first, subscription)) {
      insert_generic_sub_id_for_pub(pair.first, pub_id, subscription->use_take_shared_method());
    }
  }

  return pub_id;
}

uint64_t
IntraProcessManager::add_generic_subscription(
  const rclcpp::experimental::SubscriptionIntraProcessBase::SharedPtr & subscription,
  const struct rosidl_message_type_support_t & type_support)
{
  if (!std::dynamic_pointer_cast<GenericSubscriptionIntraProcessBuffer>(subscription)) {
    throw std::invalid_argument(
            "add_generic_subscription() requires a GenericSubscriptionIntraProcessBuffer");
  }

  // Keep the publishers alive until after releasing the lock, see add_subscription().
  std::vector<rclcpp::PublisherBase::SharedPtr> publishers;
  std::unique_lock<std::shared_timed_mutex> lock(mutex_);

  uint64_t sub_id = IntraProcessManager::get_next_unique_id();

  generic_subscriptions_[sub_id] = subscription;
  generic_subscription_type_hashes_[sub_id] = get_type_hash(type_support);

  // adds the subscription id to all the matchable publishers
  for (auto & pair : publishers_) {
    auto publisher = pair.second.lock();
    if (!publisher) {
      continue;
    }
    publishers.push_back(publisher);
    if (!can_communicate_generic(publisher, sub_id, subscription)) {
      continue;
    }
    uint64_t pub_id = pair.first;
    insert_generic_sub_id_for_pub(sub_id, pub_id, subscription->use_take_shared_method());
    if (publisher->is_durability_transient_local() &&
      subscription->is_durability_transient_local())
    {
      auto snapshot_it = publisher_buffer_snapshots_.find(pub_id);
      if (snapshot_it == publisher_buffer_snapshots_.end()) {
        // The publisher was built against a version of rclcpp without generic subscription
        // support: its history can't be serialized, late-joining generic subscriptions miss it.
        continue;
      }
      SplittedSubscriptions only_this_sub;
      if (subscription->use_take_shared_method()) {
        only_this_sub.take_shared_subscriptions.push_back(sub_id);
      } else {
        only_this_sub.take_ownership_subscriptions.push_back(sub_id);
      }
      for (auto & serialized_message : snapshot_it->second()) {
        add_serialized_msg_to_generic_buffers(std::move(serialized_message), only_this_sub);
      }
    }
  }

  return sub_id;
}

void
IntraProcessManager::remove_subscription(uint64_t intra_process_subscription_id)
{
  std::unique_lock<std::shared_timed_mutex> lock(mutex_);

  subscriptions_.erase(intra_process_subscription_id);
  generic_subscriptions_.erase(intra_process_subscription_id);
  generic_subscription_type_hashes_.erase(intra_process_subscription_id);

  auto remove_sub_id = [intra_process_subscription_id](std::vector<uint64_t> & sub_ids)
    {
      sub_ids.erase(
        std::remove(sub_ids.begin(), sub_ids.end(), intra_process_subscription_id),
        sub_ids.end());
    };
  for (auto & pair : pub_to_generic_subs_) {
    remove_sub_id(pair.second.take_shared_subscriptions);
    remove_sub_id(pair.second.take_ownership_subscriptions);
  }

  for (auto & pair : pub_to_subs_) {
    pair.second.take_shared_subscriptions.erase(
      std::remove(
        pair.second.take_shared_subscriptions.begin(),
        pair.second.take_shared_subscriptions.end(),
        intra_process_subscription_id),
      pair.second.take_shared_subscriptions.end());

    pair.second.take_ownership_subscriptions.erase(
      std::remove(
        pair.second.take_ownership_subscriptions.begin(),
        pair.second.take_ownership_subscriptions.end(),
        intra_process_subscription_id),
      pair.second.take_ownership_subscriptions.end());
  }
}

void
IntraProcessManager::remove_publisher(uint64_t intra_process_publisher_id)
{
  std::unique_lock<std::shared_timed_mutex> lock(mutex_);

  // Remove GID to publisher info mapping.
  // First try via the publisher's own GID (fast path).
  auto pub_it = publishers_.find(intra_process_publisher_id);
  if (pub_it != publishers_.end()) {
    auto publisher = pub_it->second.lock();
    if (publisher) {
      gid_to_publisher_info_.erase(publisher->get_gid());
    } else {
      // Publisher weak_ptr already expired, fall back to linear scan by pub_id.
      for (auto git = gid_to_publisher_info_.begin(); git != gid_to_publisher_info_.end(); ++git) {
        if (git->second.pub_id == intra_process_publisher_id) {
          gid_to_publisher_info_.erase(git);
          break;
        }
      }
    }
  }

  publishers_.erase(intra_process_publisher_id);
  publisher_buffers_.erase(intra_process_publisher_id);
  publisher_buffer_snapshots_.erase(intra_process_publisher_id);
  pub_to_subs_.erase(intra_process_publisher_id);
  pub_to_generic_subs_.erase(intra_process_publisher_id);
}

bool
IntraProcessManager::matches_any_publishers(const rmw_gid_t * id) const
{
  std::shared_lock<std::shared_timed_mutex> lock(mutex_);
  // Single O(1) hash map lookup - struct contains both ID and weak_ptr
  const auto it = gid_to_publisher_info_.find(*id);
  if (it == gid_to_publisher_info_.end()) {
    return false;
  }

  // Don't lock the weak_ptr here. If this became the last owner, the destructor of the
  // publisher would call remove_publisher(), which locks the mutex exclusively.
  return !it->second.publisher.expired();
}

size_t
IntraProcessManager::get_subscription_count(uint64_t intra_process_publisher_id) const
{
  std::shared_lock<std::shared_timed_mutex> lock(mutex_);

  auto publisher_it = pub_to_subs_.find(intra_process_publisher_id);
  if (publisher_it == pub_to_subs_.end()) {
    // Publisher is either invalid or no longer exists.
    RCLCPP_WARN(
      rclcpp::get_logger("rclcpp"),
      "Calling get_subscription_count for invalid or no longer existing publisher id");
    return 0;
  }

  auto count =
    publisher_it->second.take_shared_subscriptions.size() +
    publisher_it->second.take_ownership_subscriptions.size();

  auto generic_it = pub_to_generic_subs_.find(intra_process_publisher_id);
  if (generic_it != pub_to_generic_subs_.end()) {
    count +=
      generic_it->second.take_shared_subscriptions.size() +
      generic_it->second.take_ownership_subscriptions.size();
  }

  return count;
}

SubscriptionIntraProcessBase::SharedPtr
IntraProcessManager::get_subscription_intra_process(uint64_t intra_process_subscription_id)
{
  std::shared_lock<std::shared_timed_mutex> lock(mutex_);

  for (auto * subscriptions : {&subscriptions_, &generic_subscriptions_}) {
    auto subscription_it = subscriptions->find(intra_process_subscription_id);
    if (subscription_it == subscriptions->end()) {
      continue;
    }
    auto subscription = subscription_it->second.lock();
    if (subscription) {
      return subscription;
    } else {
      subscriptions->erase(subscription_it);
      return nullptr;
    }
  }
  return nullptr;
}

uint64_t
IntraProcessManager::get_next_unique_id()
{
  auto next_id = _next_unique_id.fetch_add(1, std::memory_order_relaxed);
  // Check for rollover (we started at 1).
  if (0 == next_id) {
    // This puts a technical limit on the number of times you can add a publisher or subscriber.
    // But even if you could add (and remove) them at 1 kHz (very optimistic rate)
    // it would still be a very long time before you could exhaust the pool of id's:
    //   2^64 / 1000 times per sec / 60 sec / 60 min / 24 hours / 365 days = 584,942,417 years
    // So around 585 million years. Even at 1 GHz, it would take 585 years.
    // I think it's safe to avoid trying to handle overflow.
    // If we roll over then it's most likely a bug.
    // *INDENT-OFF* (prevent uncrustify from making unnecessary indents here)
    throw std::overflow_error(
      "exhausted the unique id's for publishers and subscribers in this process "
      "(congratulations your computer is either extremely fast or extremely old)");
    // *INDENT-ON*
  }
  return next_id;
}

void
IntraProcessManager::insert_sub_id_for_pub(
  uint64_t sub_id,
  uint64_t pub_id,
  bool use_take_shared_method)
{
  if (use_take_shared_method) {
    pub_to_subs_[pub_id].take_shared_subscriptions.push_back(sub_id);
  } else {
    pub_to_subs_[pub_id].take_ownership_subscriptions.push_back(sub_id);
  }
}

void
IntraProcessManager::insert_generic_sub_id_for_pub(
  uint64_t sub_id,
  uint64_t pub_id,
  bool use_take_shared_method)
{
  if (use_take_shared_method) {
    pub_to_generic_subs_[pub_id].take_shared_subscriptions.push_back(sub_id);
  } else {
    pub_to_generic_subs_[pub_id].take_ownership_subscriptions.push_back(sub_id);
  }
}

void
IntraProcessManager::add_serialized_msg_to_generic_buffers(
  std::unique_ptr<rclcpp::SerializedMessage> message,
  const SplittedSubscriptions & sub_ids) const
{
  auto get_subscription = [this](uint64_t sub_id)
    {
      auto subscription_it = generic_subscriptions_.find(sub_id);
      if (subscription_it == generic_subscriptions_.end()) {
        throw std::runtime_error("subscription has unexpectedly gone out of scope");
      }
      // add_generic_subscription() checked the type: static cast is safe.
      // Expired subscriptions are skipped (nullptr), remove_subscription() cleans them up.
      return std::static_pointer_cast<GenericSubscriptionIntraProcessBuffer>(
        subscription_it->second.lock());
    };

  const auto & shared_ids = sub_ids.take_shared_subscriptions;
  const auto & owned_ids = sub_ids.take_ownership_subscriptions;

  if (!shared_ids.empty()) {
    std::shared_ptr<const rclcpp::SerializedMessage> shared_msg;
    if (owned_ids.empty()) {
      // None of the buffers require ownership, so we promote the pointer
      shared_msg = std::move(message);
    } else {
      shared_msg = std::make_shared<const rclcpp::SerializedMessage>(*message);
    }
    for (auto sub_id : shared_ids) {
      auto subscription = get_subscription(sub_id);
      if (subscription) {
        subscription->provide_intra_process_data(shared_msg);
      }
    }
  }

  for (auto it = owned_ids.begin(); it != owned_ids.end(); ++it) {
    auto subscription = get_subscription(*it);
    if (!subscription) {
      continue;
    }
    if (std::next(it) == owned_ids.end()) {
      // If this is the last subscription, give up ownership
      subscription->provide_intra_process_data(std::move(message));
    } else {
      // Copy the message since we have additional subscriptions to serve
      subscription->provide_intra_process_data(
        std::make_unique<rclcpp::SerializedMessage>(*message));
    }
  }
}

bool
IntraProcessManager::can_communicate_generic(
  const rclcpp::PublisherBase::SharedPtr & pub,
  uint64_t generic_sub_id,
  const rclcpp::experimental::SubscriptionIntraProcessBase::SharedPtr & sub) const
{
  if (!can_communicate(pub, sub)) {
    return false;
  }

  // Typed subscriptions with a different message type are rejected when the message is cast;
  // generic ones would get the serialized message of another type, so compare the type hashes.
  // If either type support has no type hash, the type can't be checked.
  auto sub_hash_it = generic_subscription_type_hashes_.find(generic_sub_id);
  if (sub_hash_it == generic_subscription_type_hashes_.end()) {
    return true;
  }
  const rosidl_type_hash_t & sub_hash = sub_hash_it->second;
  const rosidl_type_hash_t pub_hash = get_type_hash(pub->get_message_type_support_handle());
  if (sub_hash.version == ROSIDL_TYPE_HASH_VERSION_UNSET ||
    pub_hash.version == ROSIDL_TYPE_HASH_VERSION_UNSET)
  {
    return true;
  }
  return sub_hash.version == pub_hash.version &&
         std::memcmp(sub_hash.value, pub_hash.value, sizeof(sub_hash.value)) == 0;
}

bool
IntraProcessManager::can_communicate(
  const rclcpp::PublisherBase::SharedPtr & pub,
  const rclcpp::experimental::SubscriptionIntraProcessBase::SharedPtr & sub) const
{
  // publisher and subscription must be on the same topic
  if (strcmp(pub->get_topic_name(), sub->get_topic_name()) != 0) {
    return false;
  }

  auto check_result = rclcpp::qos_check_compatible(pub->get_actual_qos(), sub->get_actual_qos());
  if (check_result.compatibility == rclcpp::QoSCompatibility::Error) {
    return false;
  }

  return true;
}

size_t
IntraProcessManager::lowest_available_capacity(const uint64_t intra_process_publisher_id) const
{
  size_t capacity = std::numeric_limits<size_t>::max();

  std::shared_lock<std::shared_timed_mutex> lock(mutex_);

  auto publisher_it = pub_to_subs_.find(intra_process_publisher_id);
  if (publisher_it == pub_to_subs_.end()) {
    // Publisher is either invalid or no longer exists.
    RCLCPP_WARN(
      rclcpp::get_logger("rclcpp"),
      "Calling lowest_available_capacity for invalid or no longer existing publisher id");
    return 0u;
  }

  auto generic_it = pub_to_generic_subs_.find(intra_process_publisher_id);
  const bool no_generic_subscriptions = generic_it == pub_to_generic_subs_.end() ||
    (generic_it->second.take_shared_subscriptions.empty() &&
    generic_it->second.take_ownership_subscriptions.empty());

  if (publisher_it->second.take_shared_subscriptions.empty() &&
    publisher_it->second.take_ownership_subscriptions.empty() &&
    no_generic_subscriptions)
  {
    // no subscriptions available
    return 0u;
  }

  auto available_capacity = [&capacity](
    const SubscriptionMap & subscriptions, const uint64_t intra_process_subscription_id)
    {
      auto subscription_it = subscriptions.find(intra_process_subscription_id);
      if (subscription_it != subscriptions.end()) {
        auto subscription = subscription_it->second.lock();
        if (subscription) {
          capacity = std::min(capacity, subscription->available_capacity());
        }
      } else {
        // Subscription is either invalid or no longer exists.
        RCLCPP_WARN(
          rclcpp::get_logger("rclcpp"),
          "Calling available_capacity for invalid or no longer existing subscription id");
      }
    };

  for (const auto sub_id : publisher_it->second.take_shared_subscriptions) {
    available_capacity(subscriptions_, sub_id);
  }

  for (const auto sub_id : publisher_it->second.take_ownership_subscriptions) {
    available_capacity(subscriptions_, sub_id);
  }

  if (!no_generic_subscriptions) {
    for (const auto sub_id : generic_it->second.take_shared_subscriptions) {
      available_capacity(generic_subscriptions_, sub_id);
    }

    for (const auto sub_id : generic_it->second.take_ownership_subscriptions) {
      available_capacity(generic_subscriptions_, sub_id);
    }
  }

  return capacity;
}
}  // namespace experimental
}  // namespace rclcpp
