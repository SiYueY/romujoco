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

// Adapted from ROS 2 Humble rclcpp/include/rclcpp/visibility_control.hpp.
// Core and Viewer are separate shared libraries; each has its own import/export role.

#ifndef ROMUJOCO__VISIBILITY_HPP_
#define ROMUJOCO__VISIBILITY_HPP_

// This logic was borrowed (then namespaced) from the examples on the gcc wiki:
//     https://gcc.gnu.org/wiki/Visibility

#if defined _WIN32 || defined __CYGWIN__
#ifdef __GNUC__
#define ROMUJOCO_EXPORT __attribute__((dllexport))
#define ROMUJOCO_IMPORT __attribute__((dllimport))
#else
#define ROMUJOCO_EXPORT __declspec(dllexport)
#define ROMUJOCO_IMPORT __declspec(dllimport)
#endif
#ifdef ROMUJOCO_BUILDING_LIBRARY
#define ROMUJOCO_PUBLIC ROMUJOCO_EXPORT
#else
#define ROMUJOCO_PUBLIC ROMUJOCO_IMPORT
#endif
#ifdef ROMUJOCO_VIEWER_BUILDING_LIBRARY
#define ROMUJOCO_VIEWER_PUBLIC ROMUJOCO_EXPORT
#else
#define ROMUJOCO_VIEWER_PUBLIC ROMUJOCO_IMPORT
#endif
#define ROMUJOCO_PUBLIC_TYPE ROMUJOCO_PUBLIC
#define ROMUJOCO_LOCAL
#else
#define ROMUJOCO_EXPORT __attribute__((visibility("default")))
#define ROMUJOCO_IMPORT
#if __GNUC__ >= 4
#define ROMUJOCO_PUBLIC __attribute__((visibility("default")))
#define ROMUJOCO_LOCAL __attribute__((visibility("hidden")))
#else
#define ROMUJOCO_PUBLIC
#define ROMUJOCO_LOCAL
#endif
#define ROMUJOCO_VIEWER_PUBLIC ROMUJOCO_PUBLIC
#define ROMUJOCO_PUBLIC_TYPE
#endif

#endif  // ROMUJOCO__VISIBILITY_HPP_
