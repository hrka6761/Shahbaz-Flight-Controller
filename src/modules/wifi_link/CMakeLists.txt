idf_component_register(
    SRCS "WifiLink.cpp"
    INCLUDE_DIRS "include" "../../../msg" "../../../platform/include"
    REQUIRES mbedtls
)
target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_17)
target_compile_options(${COMPONENT_LIB} PRIVATE
    -Wall -Wextra -Werror -Wshadow -fno-exceptions -fno-rtti)
