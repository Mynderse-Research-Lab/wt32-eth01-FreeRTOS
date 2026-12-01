# Main application component for the WT32-ETH01 gantry controller.
#
# Sources live in the repo's top-level ../src/ and headers in ../include/ at the
# repo root. They are pulled in by absolute path.

set(APP_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")

set(APP_SRCS
    "${APP_ROOT}/src/main/main.cpp"
    "${APP_ROOT}/src/main/main_init_io.cpp"
    "${APP_ROOT}/src/main/main_init_motion.cpp"
    "${APP_ROOT}/src/main/main_init_net.cpp"
    "${APP_ROOT}/src/main/main_tasks.cpp"
    "${APP_ROOT}/src/pick_scheduler/pick_scheduler.cpp"
    "${APP_ROOT}/src/pick_scheduler/intercept/pick_belt.cpp"
    "${APP_ROOT}/src/pick_scheduler/diag/pick_bench.cpp"
    "${APP_ROOT}/src/pick_scheduler/diag/pick_console.cpp"
    "${APP_ROOT}/src/pick_scheduler/pick_eval.cpp"
    "${APP_ROOT}/src/pick_scheduler/strike/pick_motion.cpp"
    "${APP_ROOT}/src/pick_scheduler/pick_run.cpp"
    "${APP_ROOT}/src/pick_scheduler/strike/pick_strike.cpp"
    "${APP_ROOT}/src/pick_scheduler/diag/pick_trace.cpp"
    "${APP_ROOT}/src/console/gantry_test_console.cpp"
    "${APP_ROOT}/src/console/motion/gantry_console_bringup.cpp"
    "${APP_ROOT}/src/console/system/gantry_console_cfg.cpp"
    "${APP_ROOT}/src/console/drives/gantry_console_cip.cpp"
    "${APP_ROOT}/src/console/motion/gantry_console_cmd_motion.cpp"
    "${APP_ROOT}/src/console/motion/gantry_console_cmd_pick.cpp"
    "${APP_ROOT}/src/console/motion/gantry_console_cmd_profile.cpp"
    "${APP_ROOT}/src/console/gantry_console_commands.cpp"
    "${APP_ROOT}/src/console/drives/gantry_console_drive_diag.cpp"
    "${APP_ROOT}/src/console/drives/gantry_console_drv.cpp"
    "${APP_ROOT}/src/console/motion/gantry_console_homing.cpp"
    "${APP_ROOT}/src/console/system/gantry_console_io.cpp"
    "${APP_ROOT}/src/console/gantry_console_session.cpp"
    "${APP_ROOT}/src/console/system/gantry_console_status.cpp"
    "${APP_ROOT}/src/console/motion/gantry_console_testcycle.cpp"
    "${APP_ROOT}/src/console/motion/gantry_console_thetapath.cpp"
    "${APP_ROOT}/src/console/net/gantry_net_console.cpp"
    "${APP_ROOT}/src/console/net/gantry_net_console_auth.cpp"
)

# basic_tests.cpp backs the on-target "selftest" console command. The same
# assertions run host-side in CI (test/host/), so it is only compiled in when
# CONFIG_GANTRY_SELFTEST is enabled (default y; set n for production builds).
if(CONFIG_GANTRY_SELFTEST)
    list(APPEND APP_SRCS "${APP_ROOT}/src/console/system/basic_tests.cpp")
endif()

idf_component_register(
    SRCS
        ${APP_SRCS}
    INCLUDE_DIRS
        "${APP_ROOT}/include"
        "${APP_ROOT}/src/main"
        "${APP_ROOT}/src/pick_scheduler"
        "${APP_ROOT}/src/pick_scheduler/intercept"
        "${APP_ROOT}/src/pick_scheduler/strike"
        "${APP_ROOT}/src/pick_scheduler/grasp"
        "${APP_ROOT}/src/pick_scheduler/diag"
        "${APP_ROOT}/src/console"
        "${APP_ROOT}/src/console/net"
        "${APP_ROOT}/src/console/motion"
        "${APP_ROOT}/src/console/drives"
        "${APP_ROOT}/src/console/system"
    REQUIRES
        Gantry
        GpioExpander
        CellNetL2
        EthernetLink
        EtherNetIP
        MCP23S17
        Spi3Arbiter
        Class1Gate
        SpiDisplay
        AppConfig
        BootLogRing
        ThetaTrace
        GantryOta
        nvs_flash
        esp_driver_spi
        esp_driver_gpio
        esp_driver_ledc
        esp_driver_uart
        esp_timer
        log
        freertos
        lwip
        esp_netif
        app_update
        esp_partition
)

# ESP-IDF v6 treats #warning as -Werror=cpp. When enabled via menuconfig (or
# idf.py -DCONFIG_GANTRY_SUPPRESS_GEOMETRY_WARNING=y in CI), silence the
# intentional dev-rig geometry reminder in main.cpp only.
if(CONFIG_GANTRY_SUPPRESS_GEOMETRY_WARNING)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE GANTRY_SUPPRESS_GEOMETRY_WARNING)
endif()

# ESP-IDF v6 enables -Werror by default; keep geometry placeholder reminders as
# warnings instead of hard errors so CI can compile while still surfacing them.
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error=cpp)
