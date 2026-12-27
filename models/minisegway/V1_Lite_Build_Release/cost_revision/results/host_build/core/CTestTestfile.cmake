# CMake generated Testfile for 
# Source directory: /home/kylian/projects/CompanionBot/ros2_ws/src/companionbot_control/native
# Build directory: /home/kylian/projects/CompanionBot/models/minisegway/V1_Lite_Build_Release/cost_revision/results/host_build/core
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(control_core "/home/kylian/projects/CompanionBot/models/minisegway/V1_Lite_Build_Release/cost_revision/results/host_build/core/control_core_test")
set_tests_properties(control_core PROPERTIES  _BACKTRACE_TRIPLES "/home/kylian/projects/CompanionBot/ros2_ws/src/companionbot_control/native/CMakeLists.txt;15;add_test;/home/kylian/projects/CompanionBot/ros2_ws/src/companionbot_control/native/CMakeLists.txt;0;")
add_test(mcu_safety_normal_barrier "/home/kylian/projects/CompanionBot/models/minisegway/V1_Lite_Build_Release/cost_revision/results/host_build/core/mcu_safety_test" "normal_barrier")
set_tests_properties(mcu_safety_normal_barrier PROPERTIES  _BACKTRACE_TRIPLES "/home/kylian/projects/CompanionBot/ros2_ws/src/companionbot_control/native/CMakeLists.txt;20;add_test;/home/kylian/projects/CompanionBot/ros2_ws/src/companionbot_control/native/CMakeLists.txt;0;")
add_test(mcu_safety_armed_cancel "/home/kylian/projects/CompanionBot/models/minisegway/V1_Lite_Build_Release/cost_revision/results/host_build/core/mcu_safety_test" "armed_cancel")
set_tests_properties(mcu_safety_armed_cancel PROPERTIES  _BACKTRACE_TRIPLES "/home/kylian/projects/CompanionBot/ros2_ws/src/companionbot_control/native/CMakeLists.txt;20;add_test;/home/kylian/projects/CompanionBot/ros2_ws/src/companionbot_control/native/CMakeLists.txt;0;")
add_test(mcu_safety_braking_revoke "/home/kylian/projects/CompanionBot/models/minisegway/V1_Lite_Build_Release/cost_revision/results/host_build/core/mcu_safety_test" "braking_revoke")
set_tests_properties(mcu_safety_braking_revoke PROPERTIES  _BACKTRACE_TRIPLES "/home/kylian/projects/CompanionBot/ros2_ws/src/companionbot_control/native/CMakeLists.txt;20;add_test;/home/kylian/projects/CompanionBot/ros2_ws/src/companionbot_control/native/CMakeLists.txt;0;")
add_test(mcu_safety_duplicate_stop "/home/kylian/projects/CompanionBot/models/minisegway/V1_Lite_Build_Release/cost_revision/results/host_build/core/mcu_safety_test" "duplicate_stop")
set_tests_properties(mcu_safety_duplicate_stop PROPERTIES  _BACKTRACE_TRIPLES "/home/kylian/projects/CompanionBot/ros2_ws/src/companionbot_control/native/CMakeLists.txt;20;add_test;/home/kylian/projects/CompanionBot/ros2_ws/src/companionbot_control/native/CMakeLists.txt;0;")
add_test(mcu_safety_lower_authority "/home/kylian/projects/CompanionBot/models/minisegway/V1_Lite_Build_Release/cost_revision/results/host_build/core/mcu_safety_test" "lower_authority")
set_tests_properties(mcu_safety_lower_authority PROPERTIES  _BACKTRACE_TRIPLES "/home/kylian/projects/CompanionBot/ros2_ws/src/companionbot_control/native/CMakeLists.txt;20;add_test;/home/kylian/projects/CompanionBot/ros2_ws/src/companionbot_control/native/CMakeLists.txt;0;")
add_test(mcu_safety_new_authorization "/home/kylian/projects/CompanionBot/models/minisegway/V1_Lite_Build_Release/cost_revision/results/host_build/core/mcu_safety_test" "new_authorization")
set_tests_properties(mcu_safety_new_authorization PROPERTIES  _BACKTRACE_TRIPLES "/home/kylian/projects/CompanionBot/ros2_ws/src/companionbot_control/native/CMakeLists.txt;20;add_test;/home/kylian/projects/CompanionBot/ros2_ws/src/companionbot_control/native/CMakeLists.txt;0;")
add_test(mcu_safety_heartbeat_revoke "/home/kylian/projects/CompanionBot/models/minisegway/V1_Lite_Build_Release/cost_revision/results/host_build/core/mcu_safety_test" "heartbeat_revoke")
set_tests_properties(mcu_safety_heartbeat_revoke PROPERTIES  _BACKTRACE_TRIPLES "/home/kylian/projects/CompanionBot/ros2_ws/src/companionbot_control/native/CMakeLists.txt;20;add_test;/home/kylian/projects/CompanionBot/ros2_ws/src/companionbot_control/native/CMakeLists.txt;0;")
