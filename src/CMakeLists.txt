# AetherOS component. Language runtimes: MicroPython (lang/mpy, MIT) and PicoC (lang/picoc, BSD-3).
file(GLOB AE_MPY_SRCS "lang/mpy/py/*.c")
file(GLOB AE_PICOC_SRCS "lang/picoc/*.c" "lang/picoc/cstdlib/*.c")
# Size-measurement builds only: set AE_NO_PYTHON=1 and/or AE_NO_C=1 in the environment to leave a
# runtime out (that language is then refused with a message). Normal builds include both.
set(AE_PY_SRCS "lang/aether_python.c" "lang/usermod/modaether.c" "lang/mpy/shared/runtime/gchelper_generic.c" ${AE_MPY_SRCS})
set(AE_C_SRCS "lang/aether_c.c" ${AE_PICOC_SRCS})
set(AE_LANG_DEFS "")
if(DEFINED ENV{AE_NO_PYTHON} AND "$ENV{AE_NO_PYTHON}" STREQUAL "1")
    set(AE_PY_SRCS "")
    list(APPEND AE_LANG_DEFS AE_NO_PYTHON)
endif()
if(DEFINED ENV{AE_NO_C} AND "$ENV{AE_NO_C}" STREQUAL "1")
    set(AE_C_SRCS "")
    list(APPEND AE_LANG_DEFS AE_NO_C)
endif()
idf_component_register(SRCS "main.c" "aether_kernel.c" "lang/aether_lang_common.c"
                            ${AE_PY_SRCS} ${AE_C_SRCS}
                       INCLUDE_DIRS "." "lang/mpy" "lang/mpy_cfg"
                       REQUIRES esp_wifi esp_http_server nvs_flash esp_netif freertos driver esp_timer spiffs esp_http_client mbedtls spi_flash efuse esp_hw_support)
target_compile_options(${COMPONENT_LIB} PRIVATE -w)
target_compile_definitions(${COMPONENT_LIB} PRIVATE AETHER_HOST NDEBUG AE_C_STACK_BYTES=16384 ${AE_LANG_DEFS})
