# portable.cmake - a folder that runs where it is copied
# Expects: SOURCE_DIR, PROGRAM, OUT, QT_LIB_DIR, TOOLCHAIN_BIN_DIR.
# The program keeps its settings in this folder, so it must stay writable.

file(MAKE_DIRECTORY "${OUT}")
file(COPY "${PROGRAM}" DESTINATION "${OUT}")
get_filename_component(program_name "${PROGRAM}" NAME)
message(STATUS "  ${program_name}")

# --- the notices --------------------------------------------------------------
file(COPY "${SOURCE_DIR}/README.md" "${SOURCE_DIR}/LICENSE" "${SOURCE_DIR}/THIRD-PARTY-NOTICES.txt"
     DESTINATION "${OUT}")
file(COPY "${SOURCE_DIR}/licenses" DESTINATION "${OUT}")

if(WIN32)
    # --- the toolchain's runtime: the two toolchains name it differently -----
    foreach(dll libgcc_s_seh-1.dll libstdc++-6.dll libwinpthread-1.dll)
        if(EXISTS "${TOOLCHAIN_BIN_DIR}/${dll}")
            file(COPY "${TOOLCHAIN_BIN_DIR}/${dll}" DESTINATION "${OUT}")
            message(STATUS "  ${dll}")
        endif()
    endforeach()
    # --- qt: the libraries and plugins the program loads ----------------------
    find_program(WINDEPLOYQT windeployqt HINTS "${QT_LIB_DIR}")
    if(NOT WINDEPLOYQT)
        message(FATAL_ERROR "windeployqt is not in ${QT_LIB_DIR}")
    endif()
    execute_process(
        COMMAND "${WINDEPLOYQT}" --no-translations --no-system-d3d-compiler
                --no-opengl-sw "${OUT}/${program_name}"
        RESULT_VARIABLE result
        OUTPUT_VARIABLE output
        ERROR_VARIABLE output)
    if(NOT result EQUAL 0)
        message(FATAL_ERROR "windeployqt failed:\n${output}")
    endif()
    message(STATUS "  Qt libraries and plugins")
else()
    # the qt libraries are the system's, or sit beside the program
    message(STATUS "  Qt libraries: not copied; the system's are used")
endif()
message(STATUS "portable folder: ${OUT}")
