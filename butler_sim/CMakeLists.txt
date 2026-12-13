# Copyright 2026 Sreekeerthi M
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.8)
project(butler_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch maps scenarios urdf worlds
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/generate_cafe.py scripts/scenario_runner.py
  scripts/sim_route_check.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_cafe_assets test/test_cafe_assets.py
    TIMEOUT 60)
  ament_add_pytest_test(test_scenarios_data test/test_scenarios_data.py
    TIMEOUT 60)
  ament_add_pytest_test(test_lint test/test_lint.py
    TIMEOUT 120)
  # Skips itself unless BUTLER_SIM_E2E=1 (needs GPU rendering and ~3 min).
  ament_add_pytest_test(test_sim_e2e test/test_sim_e2e.py
    TIMEOUT 900)
  # Same opt-in switch: all scenarios of scenarios.yaml in Gazebo (~25 min).
  ament_add_pytest_test(test_sim_scenarios test/test_sim_scenarios.py
    TIMEOUT 3600)
endif()

ament_package()
