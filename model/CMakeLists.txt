# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

cmake_minimum_required(VERSION 3.16)
project(nicodc_model LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(nicodc_model STATIC
  src/pipeline.cpp
)

target_include_directories(nicodc_model PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/generated
)

if(MSVC)
  target_compile_options(nicodc_model PRIVATE /W4)
else()
  target_compile_options(nicodc_model PRIVATE -Wall -Wextra -Wpedantic)
endif()

enable_testing()

add_executable(test_nicodc_model
  tests/test_nicodc_model.cpp
)
target_link_libraries(test_nicodc_model PRIVATE nicodc_model)

if(MSVC)
  target_compile_options(test_nicodc_model PRIVATE /W4)
else()
  target_compile_options(test_nicodc_model PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_test(NAME test_nicodc_model COMMAND test_nicodc_model)
