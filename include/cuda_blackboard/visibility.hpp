// Copyright 2026 Tier IV, Inc.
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

#ifndef CUDA_BLACKBOARD__VISIBILITY_HPP_
#define CUDA_BLACKBOARD__VISIBILITY_HPP_

// Symbol visibility macros for shared library export
// This allows building downstream projects without CUDA development headers

#if defined(_WIN32) || defined(__CYGWIN__)
  #ifdef CUDA_BLACKBOARD_BUILDING_LIBRARY
    #ifdef __GNUC__
      #define CUDA_BLACKBOARD_PUBLIC __attribute__((dllexport))
    #else
      #define CUDA_BLACKBOARD_PUBLIC __declspec(dllexport)
    #endif
  #else
    #ifdef __GNUC__
      #define CUDA_BLACKBOARD_PUBLIC __attribute__((dllimport))
    #else
      #define CUDA_BLACKBOARD_PUBLIC __declspec(dllimport)
    #endif
  #endif
  #define CUDA_BLACKBOARD_LOCAL
#else
  #define CUDA_BLACKBOARD_PUBLIC __attribute__((visibility("default")))
  #define CUDA_BLACKBOARD_LOCAL __attribute__((visibility("hidden")))
#endif

#endif  // CUDA_BLACKBOARD__VISIBILITY_HPP_
