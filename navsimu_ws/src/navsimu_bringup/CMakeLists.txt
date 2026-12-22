cmake_minimum_required(VERSION 3.8)
project(navsimu_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/check_contract.py
  scripts/attach_overlay.py
  scripts/nav2_startup_gate.py
  scripts/ensure_controllers.py
  scripts/solid_visuals.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_safety_config test/test_safety_config.py TIMEOUT 30)
  ament_add_pytest_test(test_overlay test/test_overlay.py TIMEOUT 30)
endif()

ament_package()
