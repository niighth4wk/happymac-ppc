cmake_minimum_required(VERSION 3.21)
project(HappyMac LANGUAGES CXX)

# hello there! this is the CMake for the PPC release.

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")

add_compile_options(-Wall -Wextra)
add_compile_definitions(HAPPYMAC_PUBLIC)

# --- core -------------------------------------------------------------------
add_library(happymac-core STATIC
    # core
    src/core/file_io.cpp
    src/core/rom_image.cpp
    src/core/version.cpp
    # machines
    src/machines/create_machine.cpp
    src/machines/hosts_powermac.cpp
    # cpu/ppc
    src/cpu/ppc/ppc601.cpp
    src/cpu/ppc/ppc601_branch.cpp
    src/cpu/ppc/ppc601_disasm.cpp
    src/cpu/ppc/ppc601_float.cpp
    src/cpu/ppc/ppc601_idle.cpp
    src/cpu/ppc/ppc601_fpu.cpp
    src/cpu/ppc/ppc601_integer.cpp
    src/cpu/ppc/ppc601_loadstore.cpp
    src/cpu/ppc/ppc601_mmu.cpp
    src/cpu/ppc/ppc601_cache.cpp
    src/cpu/ppc/ppc601_timing.cpp
    # cpu/m6805: cuda
    src/cpu/m6805/m68hc05.cpp
    # devices/system
    src/devices/system/real_time_clock.cpp
    src/devices/system/via.cpp
    # devices/adb
    src/devices/adb/adb.cpp
    src/devices/adb/adb_wire.cpp
    # cuda: the egret model, running cuda's own firmware
    src/devices/adb/egret.cpp
    src/devices/adb/keyboard.cpp
    src/devices/adb/mouse.cpp
    # devices/floppy
    src/devices/floppy/floppy_drive.cpp
    src/devices/floppy/swim3.cpp
    src/devices/floppy/twiggy_drive.cpp
    # devices/network: the ethertalk nb card's controller
    src/devices/network/dp8390.cpp
    # devices/scsi
    src/devices/scsi/ncr53c96.cpp
    src/devices/scsi/scsi_cdrom.cpp
    src/devices/scsi/prodrive_mechanism.cpp
    src/devices/scsi/scsi_disk.cpp
    # devices/serial
    src/devices/serial/nub_host.cpp
    src/devices/serial/scc.cpp
    # media
    src/media/cd_disc.cpp
    src/media/disk_image.cpp
    src/media/floppy_media.cpp
    src/media/gcr_disk.cpp
    src/media/gcr_disk_moof.cpp
    src/media/mfm_disk.cpp
    src/media/moof_file.cpp
    src/media/twiggy_disk.cpp
    # hfs: asks a disk whether a volume is mounted before it is detached
    src/hfs/hfs_disk.cpp
    # text
    src/text/mac_text.cpp
    src/text/mac_text_tables.cpp)
target_include_directories(happymac-core PUBLIC include)

# --- the program ------------------------------------------------------------
find_package(Qt6 6.2 COMPONENTS Widgets REQUIRED)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
add_executable(happymac frontend/main.cpp frontend/resources.qrc)
target_link_libraries(happymac PRIVATE happymac-core Qt6::Widgets)
target_include_directories(happymac PRIVATE ${CMAKE_SOURCE_DIR}/frontend)
if(WIN32)
    # the loudspeaker and microphone go through the system's wave interface
    target_link_libraries(happymac PRIVATE winmm)
    # a window program; --console attaches a terminal on demand
    target_link_options(happymac PRIVATE -Wl,--subsystem,windows)
endif()

# the moment of compiling, written by a build step so it is never stale
set(HAPPYMAC_BUILD_INFO "${CMAKE_CURRENT_BINARY_DIR}/happymac_build_info.h")
add_custom_target(happymac-build-info
    COMMAND ${CMAKE_COMMAND} -DOUTPUT=${HAPPYMAC_BUILD_INFO}
            -P ${CMAKE_SOURCE_DIR}/cmake/build_timestamp.cmake
    BYPRODUCTS ${HAPPYMAC_BUILD_INFO}
    COMMENT "Stamping build time"
    VERBATIM)
add_dependencies(happymac happymac-build-info)
target_include_directories(happymac PRIVATE ${CMAKE_CURRENT_BINARY_DIR})

# --- a portable folder ------------------------------------------------------
# "cmake --build BUILD --target portable" makes BUILD/HappyMac: the program,
# the libraries it loads, and the notices. Nothing is installed anywhere.
get_filename_component(HAPPYMAC_TOOLCHAIN_BIN "${CMAKE_CXX_COMPILER}" DIRECTORY)
get_target_property(HAPPYMAC_QT_CORE_LOCATION Qt6::Core IMPORTED_LOCATION_RELEASE)
if(NOT HAPPYMAC_QT_CORE_LOCATION)
    get_target_property(HAPPYMAC_QT_CORE_LOCATION Qt6::Core IMPORTED_LOCATION)
endif()
get_filename_component(HAPPYMAC_QT_LIB_DIR "${HAPPYMAC_QT_CORE_LOCATION}" DIRECTORY)
add_custom_target(portable
    COMMAND ${CMAKE_COMMAND}
            -DSOURCE_DIR=${CMAKE_SOURCE_DIR}
            -DPROGRAM=$<TARGET_FILE:happymac>
            -DOUT=${CMAKE_BINARY_DIR}/HappyMac
            -DQT_LIB_DIR=${HAPPYMAC_QT_LIB_DIR}
            -DTOOLCHAIN_BIN_DIR=${HAPPYMAC_TOOLCHAIN_BIN}
            -P ${CMAKE_SOURCE_DIR}/cmake/portable.cmake
    DEPENDS happymac
    COMMENT "Making the portable folder"
    VERBATIM)
