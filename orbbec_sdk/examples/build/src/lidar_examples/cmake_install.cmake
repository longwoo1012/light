# Install script for directory: /root/orbbec_sdk/examples/src/lidar_examples

# Set the install prefix
if(NOT DEFINED CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX "/usr/local")
endif()
string(REGEX REPLACE "/$" "" CMAKE_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")

# Set the install configuration name.
if(NOT DEFINED CMAKE_INSTALL_CONFIG_NAME)
  if(BUILD_TYPE)
    string(REGEX REPLACE "^[^A-Za-z0-9_]+" ""
           CMAKE_INSTALL_CONFIG_NAME "${BUILD_TYPE}")
  else()
    set(CMAKE_INSTALL_CONFIG_NAME "Release")
  endif()
  message(STATUS "Install configuration: \"${CMAKE_INSTALL_CONFIG_NAME}\"")
endif()

# Set the component getting installed.
if(NOT CMAKE_INSTALL_COMPONENT)
  if(COMPONENT)
    message(STATUS "Install component: \"${COMPONENT}\"")
    set(CMAKE_INSTALL_COMPONENT "${COMPONENT}")
  else()
    set(CMAKE_INSTALL_COMPONENT)
  endif()
endif()

# Install shared libraries without execute permission?
if(NOT DEFINED CMAKE_INSTALL_SO_NO_EXE)
  set(CMAKE_INSTALL_SO_NO_EXE "1")
endif()

# Is this installation the result of a crosscompile?
if(NOT DEFINED CMAKE_CROSSCOMPILING)
  set(CMAKE_CROSSCOMPILING "FALSE")
endif()

# Set default install directory permissions.
if(NOT DEFINED CMAKE_OBJDUMP)
  set(CMAKE_OBJDUMP "/usr/bin/objdump")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for each subdirectory.
  include("/root/orbbec_sdk/examples/build/src/lidar_examples/0.c_lidar_quick_start/cmake_install.cmake")
  include("/root/orbbec_sdk/examples/build/src/lidar_examples/0.lidar_quick_start/cmake_install.cmake")
  include("/root/orbbec_sdk/examples/build/src/lidar_examples/1.c_lidar_stream/cmake_install.cmake")
  include("/root/orbbec_sdk/examples/build/src/lidar_examples/1.lidar_stream/cmake_install.cmake")
  include("/root/orbbec_sdk/examples/build/src/lidar_examples/2.lidar_device_control/cmake_install.cmake")
  include("/root/orbbec_sdk/examples/build/src/lidar_examples/3.lidar_record/cmake_install.cmake")
  include("/root/orbbec_sdk/examples/build/src/lidar_examples/4.lidar_playback/cmake_install.cmake")

endif()

