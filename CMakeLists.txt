# ESP-IDF project root for the BC2 USB BLE advertiser firmware.
cmake_minimum_required(VERSION 3.16)

# The firmware version has a single source of truth: BC2_FW_MAJOR/MINOR/PATCH in bc2_protocol.h.
# It is parsed here and handed to ESP-IDF as PROJECT_VER, so the application descriptor of the image
# (esp_app_desc_t.version) carries the plain "x.y.z" text, independent of git and tags.
set(BC2_VERSION_HEADER "${CMAKE_CURRENT_LIST_DIR}/components/bc2_protocol/include/bc2_protocol.h")

# Re-run the configure step whenever the header changes, so a new version reaches the image.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${BC2_VERSION_HEADER}")

# Reads one "#define <name> <number>" from the header into <out_var>; fails the configure if it is missing.
function(bc2_read_version_constant name out_var)
    file(STRINGS "${BC2_VERSION_HEADER}" line REGEX "^#define[ \t]+${name}[ \t]+[0-9]+")
    if(NOT line MATCHES "^#define[ \t]+${name}[ \t]+([0-9]+)")
        message(FATAL_ERROR "Cannot find '#define ${name} <number>' in ${BC2_VERSION_HEADER}; "
                            "the firmware version is parsed from BC2_FW_MAJOR/MINOR/PATCH there.")
    endif()
    set(${out_var} "${CMAKE_MATCH_1}" PARENT_SCOPE)
endfunction()

bc2_read_version_constant(BC2_FW_MAJOR BC2_FW_MAJOR_VALUE)
bc2_read_version_constant(BC2_FW_MINOR BC2_FW_MINOR_VALUE)
bc2_read_version_constant(BC2_FW_PATCH BC2_FW_PATCH_VALUE)
# Must be set before project(): ESP-IDF uses PROJECT_VER instead of "git describe" when it is defined.
set(PROJECT_VER "${BC2_FW_MAJOR_VALUE}.${BC2_FW_MINOR_VALUE}.${BC2_FW_PATCH_VALUE}")

# Own components live in ./components and are picked up automatically.
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(bc2-usb-advertiser)
