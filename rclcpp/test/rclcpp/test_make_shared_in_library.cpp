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

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <stdexcept>

#include "rclcpp/detail/make_shared_in_library.hpp"

namespace
{

struct CountedObject
{
  explicit CountedObject(int & destructions)
  : destructions_(destructions) {}

  ~CountedObject()
  {
    ++destructions_;
  }

  int & destructions_;
};

struct ThrowingObject
{
  explicit ThrowingObject(int & destructions)
  : member(destructions)
  {
    throw std::runtime_error("construction failed");
  }

  CountedObject member;
};

struct alignas(64) OverAlignedObject
{
  int value{42};
};

struct SharedFromThisBase
  : std::enable_shared_from_this<SharedFromThisBase> {};

struct SharedFromThisDerived : SharedFromThisBase {};

static_assert(!rclcpp::detail::HasEnableSharedFromThis<CountedObject>::value);
static_assert(rclcpp::detail::HasEnableSharedFromThis<SharedFromThisBase>::value);
static_assert(rclcpp::detail::HasEnableSharedFromThis<SharedFromThisDerived>::value);

}  // namespace

TEST(TestMakeSharedInLibrary, destroys_object_once)
{
  int destructions = 0;

  auto object =
    rclcpp::detail::make_shared_in_library<CountedObject>(destructions);

  std::weak_ptr<CountedObject> weak = object;
  auto copy = object;

  object.reset();

  EXPECT_EQ(0, destructions);
  EXPECT_FALSE(weak.expired());

  copy.reset();

  EXPECT_EQ(1, destructions);
  EXPECT_TRUE(weak.expired());

  weak.reset();

  EXPECT_EQ(1, destructions);
}

TEST(TestMakeSharedInLibrary, preserves_address_while_weak_ptr_exists)
{
  int destructions = 0;

  auto object =
    rclcpp::detail::make_shared_in_library<CountedObject>(destructions);

  const auto address =
    reinterpret_cast<std::uintptr_t>(object.get());

  std::weak_ptr<CountedObject> weak = object;
  object.reset();

  ASSERT_TRUE(weak.expired());

  for (int i = 0; i < 32; ++i) {
    auto replacement =
      rclcpp::detail::make_shared_in_library<CountedObject>(destructions);

    EXPECT_NE(
      address,
      reinterpret_cast<std::uintptr_t>(replacement.get()));
  }

  weak.reset();
  EXPECT_EQ(33, destructions);
}

TEST(TestMakeSharedInLibrary, handles_throwing_constructor)
{
  int destructions = 0;

  EXPECT_THROW(
    rclcpp::detail::make_shared_in_library<ThrowingObject>(destructions),
    std::runtime_error);

  EXPECT_EQ(1, destructions);
}

TEST(TestMakeSharedInLibrary, preserves_alignment)
{
  auto object =
    rclcpp::detail::make_shared_in_library<OverAlignedObject>();

  EXPECT_EQ(
    0u,
    reinterpret_cast<std::uintptr_t>(object.get()) %
    alignof(OverAlignedObject));

  EXPECT_EQ(42, object->value);
}
