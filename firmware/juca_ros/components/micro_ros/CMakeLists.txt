# Precompiled micro-ROS client library (libmicroros.a) and its headers.
#
# The library was built for ESP32-S3 / ESP-IDF v5.3.1 with the UDP (IPv4) transport of
# Micro XRCE-DDS. Its build-time limits (number of publishers, MTU, ...) are frozen in
# include/rmw_microxrcedds_c/config.h and include/uxr/client/config.h: compile definitions
# set by the application do NOT change them. See README.md in this folder.
idf_component_register(
    INCLUDE_DIRS
        "include"
    REQUIRES
        esp_netif
        lwip
        esp_timer
)

# add_prebuilt_library() declares the archive as an imported target that depends on the
# components listed in REQUIRES, so the linker places it BEFORE lwip and can resolve the
# lwip_getaddrinfo()/lwip_freeaddrinfo() calls made by the UDP transport.
add_prebuilt_library(microros_prebuilt "${CMAKE_CURRENT_LIST_DIR}/libmicroros.a"
    REQUIRES
        esp_netif
        lwip
        esp_timer
)

target_link_libraries(${COMPONENT_LIB} INTERFACE microros_prebuilt)

# The headers are installed one package per folder (include/nav_msgs/nav_msgs/msg/...), so each
# package folder is an include directory of its own, in addition to "include" itself
# (which resolves <uxr/client/...>).
file(GLOB microros_include_folders LIST_DIRECTORIES true CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/include/*")
foreach(folder ${microros_include_folders})
    if(IS_DIRECTORY ${folder})
        target_include_directories(${COMPONENT_LIB} INTERFACE ${folder})
    endif()
endforeach()
