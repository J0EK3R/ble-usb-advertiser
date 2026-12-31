# Host unit tests for the pure-C components (no ESP-IDF needed).
#   cmake -S test/host -B build-host && cmake --build build-host && ctest --test-dir build-host
cmake_minimum_required(VERSION 3.16)
project(bc2_host_tests C)
enable_testing()

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(COMP ${CMAKE_CURRENT_SOURCE_DIR}/../../components)

# The two pure-C components are built with strict warnings as errors.
add_library(bc2_protocol STATIC
    ${COMP}/bc2_protocol/bc2_crc16.c
    ${COMP}/bc2_protocol/bc2_framer.c
    ${COMP}/bc2_protocol/bc2_codec.c
    ${COMP}/bc2_protocol/bc2_gatt_codec.c)
target_include_directories(bc2_protocol PUBLIC ${COMP}/bc2_protocol/include)
target_compile_options(bc2_protocol PRIVATE -Wall -Wextra -Werror -Wconversion)

add_library(bc2_txq STATIC ${COMP}/bc2_txq/bc2_txq.c)
target_include_directories(bc2_txq PUBLIC ${COMP}/bc2_txq/include)
target_compile_options(bc2_txq PRIVATE -Wall -Wextra -Werror -Wconversion)

add_library(bc2_scanfilter STATIC ${COMP}/bc2_scanfilter/bc2_scanfilter.c)
target_include_directories(bc2_scanfilter PUBLIC ${COMP}/bc2_scanfilter/include)
target_compile_options(bc2_scanfilter PRIVATE -Wall -Wextra -Werror -Wconversion)

add_library(bc2_core STATIC ${COMP}/bc2_core/bc2_core.c ${COMP}/bc2_core/bc2_gatt.c ${COMP}/bc2_core/bc2_shaper.c)
target_include_directories(bc2_core PUBLIC ${COMP}/bc2_core/include)
target_link_libraries(bc2_core PUBLIC bc2_protocol)
target_compile_options(bc2_core PRIVATE -Wall -Wextra -Werror -Wconversion)

add_executable(bc2_tests
    test_main.c test_crc.c test_framer.c test_codec.c test_gatt_codec.c test_txq.c test_scanfilter.c test_gatt_core.c test_core.c test_tuning.c test_shaper.c fake_ble.c)
target_link_libraries(bc2_tests PRIVATE bc2_core bc2_txq bc2_scanfilter)
target_compile_options(bc2_tests PRIVATE -Wall -Wextra -Werror)

add_test(NAME bc2_tests COMMAND bc2_tests)

# ---- stress tests of the shaper on the REAL BLE adapter against a simulated NimBLE (task 243) ----
# bc2_ble.c is compiled for the host; nimble_stub/ provides the ESP-IDF headers it includes and the model of the
# NimBLE host + controller. One process per case because the adapter keeps its state in statics.
add_executable(bc2_stress_tests
    test_shaper_stress.c
    nimble_stub/nimble_stub.c
    ${COMP}/bc2_ble/bc2_ble.c)
target_include_directories(bc2_stress_tests PRIVATE
    nimble_stub
    ${COMP}/bc2_ble/include)
target_compile_definitions(bc2_stress_tests PRIVATE BC2_HOST_TEST=1)
target_link_libraries(bc2_stress_tests PRIVATE bc2_core)
target_compile_options(bc2_stress_tests PRIVATE -Wall -Wextra -Werror)
foreach(case baseline h1_update_fallback_race h1_stale_event_after_stop h1_termination_during_stop h4_ghost_instance_heals
             breaker_poisoned_lane diag_names_the_failure transient_memory_error_recovers
             transient_memory_error_persists transient_update_recovers degraded_controller_is_reset repeated_controller_resets_keep_the_sets
             rare_shortage_does_not_reset
             other_error_not_transient
             ctrl_reset_slow_sync_50ms ctrl_reset_slow_sync_400ms ctrl_reset_sync_never_comes
             ctrl_reset_stop_after_window_resets_chip ctrl_reset_sync_arrives_during_refusal ctrl_reset_stop_in_window ctrl_reset_stop_all_in_window
             ctrl_reset_direct_sets_restart ctrl_reset_direct_sets_restart_slow ctrl_reset_direct_stop_in_window
             ctrl_reset_rate_limit ctrl_reset_rate_distance
             core_stop_all_in_window core_hello_in_window core_keepalive_lost_in_window core_button_in_window
             core_bench_key_direct_sets_survive
             random)
    add_test(NAME stress_${case} COMMAND bc2_stress_tests ${case})
endforeach()
