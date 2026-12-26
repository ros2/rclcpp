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

#include "rclcpp/detail/make_shared_in_library.hpp"

#include <cstddef>
#include <memory>
#include <new>

namespace
{

// These types are local to this file. The control blocks using them are therefore always the ones
// compiled into rclcpp, the dynamic linker can't replace them with those of another library.

struct DestroyObject
{
  void (* destroy)(void *);

  void operator()(void * object) const {destroy(object);}
};

// Allocator of the control block, which also frees the memory of the object with it.
template<typename T>
struct ControlBlockAllocator
{
  using value_type = T;

  ControlBlockAllocator(void * object_memory_, std::align_val_t object_alignment_)
  : object_memory(object_memory_), object_alignment(object_alignment_) {}

  template<typename U>
  ControlBlockAllocator(const ControlBlockAllocator<U> & other)  // NOLINT(runtime/explicit)
  : object_memory(other.object_memory), object_alignment(other.object_alignment) {}

  T * allocate(std::size_t n) {return std::allocator<T>().allocate(n);}

  void deallocate(T * control_block, std::size_t n)
  {
    std::allocator<T>().deallocate(control_block, n);
    ::operator delete(object_memory, object_alignment);
  }

  template<typename U>
  bool operator==(const ControlBlockAllocator<U> & other) const
  {
    return object_memory == other.object_memory;
  }

  template<typename U>
  bool operator!=(const ControlBlockAllocator<U> & other) const {return !(*this == other);}

  void * object_memory;
  std::align_val_t object_alignment;
};

}  // namespace

namespace rclcpp
{
namespace detail
{

std::shared_ptr<void>
adopt_in_library(void * object, void (* destroy)(void *), std::align_val_t alignment)
{
  try {
    return std::shared_ptr<void>(
      object, DestroyObject{destroy}, ControlBlockAllocator<char>(object, alignment));
  } catch (...) {
    // The constructor of shared_ptr has already destroyed the object.
    ::operator delete(object, alignment);
    throw;
  }
}

}  // namespace detail
}  // namespace rclcpp
