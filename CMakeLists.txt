cmake_minimum_required(VERSION 2.8)
project(bxi_pci_drv_motor_console)

add_compile_options(-Wall -fdiagnostics-color=auto -fPIC -Wno-unused-function)
add_definitions(-D_GNU_SOURCE)

include_directories(./src ./src/lib ./lib)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
  set(BXI_PCI_CTL_LIB_DEFAULT "${CMAKE_SOURCE_DIR}/lib/libbxi_pci_drv_arm.a")
else()
  set(BXI_PCI_CTL_LIB_DEFAULT "${CMAKE_SOURCE_DIR}/lib/libbxi_pci_drv.a")
endif()
set(BXI_PCI_CTL_LIB "${BXI_PCI_CTL_LIB_DEFAULT}" CACHE FILEPATH "PCI/CAN driver archive")
message(STATUS "PCI/CAN driver: ${BXI_PCI_CTL_LIB}")

add_executable(motor_console
  ./src/main.c
  ./src/lib/console_rt.c
  ./src/lib/bxi_motor_comm.c
  ./src/lib/feedback_csv.c
  ./src/lib/joint_feedback_csv.c
  ./src/lib/joint_trajectory.c
  ./src/lib/joint_cycle.c
  ./src/lib/joint_fourier.c
  ./src/lib/joint_fourier_csv.c
)
target_compile_definitions(motor_console PRIVATE
  FEEDBACK_CSV_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/feedback"
)
add_executable(mechanical_identify
  ./src/mechanical_identify.c
  ./src/lib/feedback_csv_reader.c
  ./src/lib/mechanical_ekf.c
)
target_link_libraries(mechanical_identify PRIVATE m)

add_executable(mechanical_identify_rls
  ./src/mechanical_identify_rls.c
  ./src/lib/feedback_csv_reader.c
  ./src/lib/mechanical_rls.c
)
target_link_libraries(mechanical_identify_rls PRIVATE m)

target_link_libraries(motor_console
  PRIVATE
  pthread
  m
  "${BXI_PCI_CTL_LIB}"
)

set_property(TARGET motor_console APPEND PROPERTY
  OBJECT_DEPENDS "${BXI_PCI_CTL_LIB}"
)

include(CTest)
if(BUILD_TESTING)
  add_executable(test_feedback_reader tests/test_feedback_reader.c src/lib/feedback_csv_reader.c)
  target_link_libraries(test_feedback_reader PRIVATE m)
  add_test(NAME feedback_reader COMMAND test_feedback_reader)
  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_Interpreter_FOUND)
    add_test(NAME feedback_acceleration COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/test_feedback_acceleration.py)
    add_test(NAME console_rt_cli COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_SOURCE_DIR}/tests/test_rt_cli.py $<TARGET_FILE:motor_console>)
  endif()
  add_executable(test_joint_trajectory tests/test_joint_trajectory.c src/lib/joint_trajectory.c)
  target_link_libraries(test_joint_trajectory PRIVATE m)
  add_test(NAME joint_trajectory COMMAND test_joint_trajectory)

  add_executable(test_joint_cycle tests/test_joint_cycle.c src/lib/joint_cycle.c src/lib/joint_trajectory.c)
  target_link_libraries(test_joint_cycle PRIVATE m)
  add_test(NAME joint_cycle COMMAND test_joint_cycle)

  # Stubs replace PCI/CAN completely: this target never links the driver.
  add_executable(test_joint_fourier tests/test_joint_fourier.c src/lib/joint_fourier.c src/lib/joint_fourier_csv.c)
  target_link_libraries(test_joint_fourier PRIVATE m)
  add_test(NAME joint_fourier COMMAND test_joint_fourier)

  add_executable(test_joint_group tests/test_joint_group.c src/lib/joint_trajectory.c src/lib/joint_cycle.c
    src/lib/joint_fourier.c src/lib/joint_fourier_csv.c
    src/lib/bxi_motor_comm.c src/lib/feedback_csv.c src/lib/joint_feedback_csv.c src/lib/console_rt.c)
  target_link_libraries(test_joint_group PRIVATE pthread m)
  add_test(NAME joint_group COMMAND test_joint_group)
  set_tests_properties(joint_group PROPERTIES WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
  add_executable(test_console_rt tests/test_console_rt.c src/lib/console_rt.c)
  target_link_libraries(test_console_rt PRIVATE pthread)
  add_test(NAME console_rt COMMAND test_console_rt)
endif()
