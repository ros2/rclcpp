// Copyright 2026 Open Source Robotics Foundation, Inc.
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

#ifndef RCLCPP__DETAIL__MAKE_SHARED_IN_LIBRARY_HPP_
#define RCLCPP__DETAIL__MAKE_SHARED_IN_LIBRARY_HPP_

#include <memory>
#include <new>
#include <type_traits>
#include <utility>

#include "rclcpp/visibility_control.hpp"

namespace rclcpp
{
namespace detail
{

/// Take ownership of an object, creating the control block in the rclcpp library.
/**
 * \param[in] object memory from `::operator new(size, alignment)` with an object constructed in it.
 * \param[in] destroy calls the destructor of the object, when the last shared_ptr is released.
 * \param[in] alignment alignment of the memory.
 * \return shared_ptr owning the object and its memory. As with std::make_shared, the memory is
 *   freed when the last weak_ptr is released.
 */
RCLCPP_PUBLIC
std::shared_ptr<void>
adopt_in_library(void * object, void (* destroy)(void *), std::align_val_t alignment);

// Detect enable_shared_from_this, including an accessible inherited specialization.
template<typename T>
void detect_enable_shared_from_this(const std::enable_shared_from_this<T> *);

template<typename T, typename = void>
struct HasEnableSharedFromThis
  : std::is_base_of<std::enable_shared_from_this<T>, T> {};

template<typename T>
struct HasEnableSharedFromThis<T, std::void_t<decltype(
    rclcpp::detail::detect_enable_shared_from_this(std::declval<const T *>()))>>
  : std::true_type {};

/// Like std::make_shared, but with the code of the control block in the rclcpp library.
/**
 * A weak_ptr can outlive the library which created the object, e.g. an unloaded plugin, and
 * releasing it runs code of the control block.
 *
 * T must not rely on std::enable_shared_from_this, which is not set up.
 */
template<typename T, typename ... Args>
std::shared_ptr<T>
make_shared_in_library(Args && ... args)
{
  static_assert(
    !HasEnableSharedFromThis<T>::value,
    "make_shared_in_library does not support std::enable_shared_from_this");

  constexpr std::align_val_t alignment{alignof(T)};
  void * memory = ::operator new(sizeof(T), alignment);
  T * object = nullptr;
  try {
    object = ::new (memory) T(std::forward<Args>(args)...);
  } catch (...) {
    ::operator delete(memory, alignment);
    throw;
  }
  const std::shared_ptr<void> owner = adopt_in_library(
    memory, [](void * pointer) {static_cast<T *>(pointer)->~T();}, alignment);
  // Shares the control block of the owner.
  return std::shared_ptr<T>(owner, object);
}

}  // namespace detail
}  // namespace rclcpp

#endif  // RCLCPP__DETAIL__MAKE_SHARED_IN_LIBRARY_HPP_
