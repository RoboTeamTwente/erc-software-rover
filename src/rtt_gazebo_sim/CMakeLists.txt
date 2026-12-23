cmake_minimum_required(VERSION 3.8)
project(rtt_gazebo_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config urdf worlds models DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/covariance_stamper.py scripts/ackermann.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(ackermann test/test_ackermann.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts)
endif()

ament_package()
