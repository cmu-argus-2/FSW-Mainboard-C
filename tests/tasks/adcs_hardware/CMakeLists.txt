# SPDX-License-Identifier: Apache-2.0
# The ADCS task's hardware callbacks (src/tasks/adcs_hardware.c, coil_hardware.c) with
# the real BMX160, OPT4003 and DRV8235 drivers against the fakes from tests/drivers.
cmake_minimum_required(VERSION 3.20.0)
get_filename_component(ARGUS_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
list(APPEND DTS_ROOT "${ARGUS_ROOT}" "${ARGUS_ROOT}/boards/cmu/argus")
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(adcs_hardware_test)
target_sources(app PRIVATE
    src/main.c
    ${ARGUS_ROOT}/src/tasks/adcs_hardware.c
    ${ARGUS_ROOT}/src/tasks/adcs_runner.c
    ${ARGUS_ROOT}/src/tasks/adcs.c
    ${ARGUS_ROOT}/src/apps/adcs/adcs.c
    ${ARGUS_ROOT}/src/tasks/coil_hardware.c
    ${ARGUS_ROOT}/src/drivers/bmx160.c
    ${ARGUS_ROOT}/src/drivers/drv8235.c
    ${ARGUS_ROOT}/src/drivers/opt4003.c
    ${ARGUS_ROOT}/tests/drivers/bmx160/src/bmx160_emul.c
    ${ARGUS_ROOT}/tests/drivers/drv8235/src/drv8235_emul.c
    ${ARGUS_ROOT}/tests/drivers/opt4003/src/opt4003_emul.c
)
target_include_directories(app PRIVATE
    ${ARGUS_ROOT}/include
    ${ARGUS_ROOT}/tests/drivers/bmx160/src
    ${ARGUS_ROOT}/tests/drivers/drv8235/src
    ${ARGUS_ROOT}/tests/drivers/opt4003/src
)
