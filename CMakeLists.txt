cmake_minimum_required(VERSION 2.8)
project(bxi_pci_drv_motor_console)

add_compile_options(-Wall -fdiagnostics-color=auto -fPIC -Wno-unused-function)

include_directories(./src ./src/lib ./lib)

set(BXI_PCI_CTL_LIB "${CMAKE_SOURCE_DIR}/lib/libbxi_pci_drv.a")

add_executable(motor_console
  ./src/main.c
  ./src/lib/bxi_motor_comm.c
  ./src/lib/feedback_csv.c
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
