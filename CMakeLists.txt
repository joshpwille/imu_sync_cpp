cmake_minimum_required(VERSION 3.16)

# ---- Project ----
project(imu_sync_cpp LANGUAGES CXX)

# C++ standard & defaults
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Default build type if none given: Release-like with symbols
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING
      "Choose the type of build: Debug Release RelWithDebInfo MinSizeRel"
      FORCE)
endif()

# ---- Options (tweak as needed) ----
option(ENABLE_LTO "Enable link-time optimization if supported" ON)
option(I2C_BUS_1 "Use /dev/i2c-1 (Pi default)" ON)

# Let code see the I2C device path (used by i2c_linux.cpp)
if(I2C_BUS_1)
  add_compile_definitions(I2C_DEV_PATH="/dev/i2c-1")
endif()

# ---- Dependencies ----
find_package(Threads REQUIRED)

# ---- Include path ----
# Public so headers in include/ are visible to all targets
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)

# ---- Libraries / Objects ----
# Core sensor + I2C sources (headers live in include/)
add_library(imu_objs OBJECT
  src/i2c_linux.cpp
  src/ism330dhcx.cpp
  src/mmc5983ma.cpp
  src/mpu6050.cpp
)

target_compile_options(imu_objs PRIVATE -Wall -Wextra -Wpedantic)

# ---- Executable ----
add_executable(imu_logger
  src/main.cpp
  $<TARGET_OBJECTS:imu_objs>
)

target_link_libraries(imu_logger PRIVATE Threads::Threads)

# Some older glibc combos need -lrt for clock_gettime; add defensively.
include(CheckSymbolExists)
check_symbol_exists(clock_gettime "time.h" HAVE_CLOCK_GETTIME)
if(NOT HAVE_CLOCK_GETTIME)
  target_link_libraries(imu_logger PRIVATE rt)
endif()

# Optional: enable LTO if the toolchain supports it
if(ENABLE_LTO)
  include(CheckIPOSupported)
  check_ipo_supported(RESULT lto_ok OUTPUT lto_msg)
  if(lto_ok)
    set_property(TARGET imu_logger PROPERTY INTERPROCEDURAL_OPTIMIZATION TRUE)
  endif()
endif()

# ---- Install (optional) ----
# install(TARGETS imu_logger RUNTIME DESTINATION bin)

