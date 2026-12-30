idf_component_register(
    SRCS "WifiLink.cpp"
    INCLUDE_DIRS
        "include"
        "../../../msg"
)

# Generated MAVLink headers intentionally contain packed wire structs. Keep
# their vendor warnings from becoming errors in dependent components that use
# -Werror, without weakening warnings for Shahbaz sources.
target_include_directories(${COMPONENT_LIB} SYSTEM PUBLIC
    "${CMAKE_CURRENT_LIST_DIR}/../../../third_party/mavlink")
