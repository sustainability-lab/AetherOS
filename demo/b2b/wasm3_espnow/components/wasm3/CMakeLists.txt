# wasm3 v0.5.0 interpreter core as an ESP-IDF component (WASI/libc host APIs not needed: the
# benchmark modules import only the env.* functions provided by main.c).
idf_component_register(SRCS "m3_bind.c" "m3_code.c" "m3_compile.c" "m3_core.c" "m3_emit.c" "m3_env.c"
                            "m3_exec.c" "m3_function.c" "m3_info.c" "m3_module.c" "m3_parse.c"
                       INCLUDE_DIRS "."
                       LDFRAGMENTS linker.lf)
# Flags from wasm3's own ESP32 example (platforms/embedded/esp32-idf/main/CMakeLists.txt)
target_compile_options(${COMPONENT_LIB} PRIVATE -DM3_IN_IRAM -DESP32 -O3 -freorder-blocks -std=gnu99
                       -Wno-error -Wno-int-to-pointer-cast -Wno-sign-compare -Wno-unused-function -Wno-unused-variable)
