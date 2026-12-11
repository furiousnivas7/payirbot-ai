cmake_minimum_required(VERSION 3.16)

project(payirbot_controller
    VERSION 0.1.0
    DESCRIPTION "PayirBot Raspberry Pi 4 hardware controller"
    LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

# ── Options ──────────────────────────────────────────────────────────────
# Motor power stays disabled until the electrical setup (battery, TB6612
# current limits, wiring) has been verified. While OFF, GPIOManager refuses
# to drive TB6612 STBY HIGH, so the motor outputs cannot be enabled.
option(PAYIRBOT_ALLOW_MOTOR_POWER "Allow TB6612 STBY to be driven HIGH" OFF)
option(PAYIRBOT_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" ON)
option(PAYIRBOT_BUILD_TESTS "Build unit tests" ON)

# Phase 2: STBY must stay LOW permanently. Refuse to configure a build that
# could drive it HIGH (re-allowing this is a later, explicitly approved step).
if(PAYIRBOT_ALLOW_MOTOR_POWER)
    message(FATAL_ERROR "PAYIRBOT_ALLOW_MOTOR_POWER=ON is not permitted: motor power stays "
                        "locked until the electrical setup is verified and approved.")
endif()

# ── Warnings ─────────────────────────────────────────────────────────────
add_library(payirbot_warnings INTERFACE)
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
    target_compile_options(payirbot_warnings INTERFACE
        -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion
        -Wnon-virtual-dtor -Wold-style-cast -Woverloaded-virtual
        $<$<BOOL:${PAYIRBOT_WARNINGS_AS_ERRORS}>:-Werror>)
endif()

# ── Core library (hardware-independent logic + mock backend) ─────────────
add_library(payirbot_core STATIC
    src/PinMap.cpp
    src/GpioBackend.cpp
    src/GPIOManager.cpp
    src/MockGpioBackend.cpp
    src/MockPwmChannel.cpp
    src/TB6612MotorDriver.cpp
    src/LineSensorArray.cpp
    src/LineFollower.cpp
    src/MockClock.cpp
    src/MockUltrasonicEcho.cpp
    src/UltrasonicSensor.cpp
    src/ObstacleDetector.cpp
    src/ObstacleSafetyMonitor.cpp
    src/Json.cpp
    src/SteadyClock.cpp
    src/AsyncLineLog.cpp
    src/RobotController.cpp
    src/RobotCommandProtocol.cpp
    src/UnixSocketServer.cpp
    src/ControllerRuntime.cpp
    src/ControllerLifecycle.cpp
    src/SignalHandling.cpp
    src/SystemdNotify.cpp)
target_include_directories(payirbot_core PUBLIC include)
target_compile_definitions(payirbot_core PUBLIC
    PAYIRBOT_MOTOR_POWER_ALLOWED=$<BOOL:${PAYIRBOT_ALLOW_MOTOR_POWER}>)
target_link_libraries(payirbot_core PUBLIC payirbot_warnings)
find_package(Threads REQUIRED)
target_link_libraries(payirbot_core PUBLIC Threads::Threads)

# ── Executable ───────────────────────────────────────────────────────────
add_executable(payirbot_controller src/main.cpp)
target_link_libraries(payirbot_controller PRIVATE payirbot_core)

# ── Tests ────────────────────────────────────────────────────────────────
if(PAYIRBOT_BUILD_TESTS)
    enable_testing()

    add_executable(payirbot_tests
        tests/test_main.cpp
        tests/test_pin_map.cpp
        tests/test_mock_backend.cpp
        tests/test_gpio_manager.cpp
        tests/test_lifecycle.cpp
        tests/test_mock_pwm.cpp
        tests/test_motor_driver.cpp
        tests/test_line_sensor_array.cpp
        tests/test_line_follower.cpp
        tests/test_mock_timing.cpp
        tests/test_ultrasonic_sensor.cpp
        tests/test_obstacle_detector.cpp
        tests/test_obstacle_safety_monitor.cpp
        tests/test_json.cpp
        tests/test_robot_controller.cpp
        tests/test_command_protocol.cpp
        tests/test_socket_server.cpp
        tests/test_concurrency_safety.cpp
        tests/test_stall_and_logging.cpp
        tests/test_systemd_notify.cpp)
    target_include_directories(payirbot_tests PRIVATE tests)
    target_link_libraries(payirbot_tests PRIVATE payirbot_core)
    add_test(NAME unit_tests COMMAND payirbot_tests)

    # The real executable, mock backend, stops immediately: must report READY
    # and a safe shutdown with STBY LOW.
    add_test(NAME controller_smoke
        COMMAND payirbot_controller --backend mock --run-seconds 0)
    set_tests_properties(controller_smoke PROPERTIES
        PASS_REGULAR_EXPRESSION "READY.*Shutdown complete: all outputs LOW, STBY LOW")

    # Without --backend the controller must refuse to start (no real backend yet).
    add_test(NAME controller_refuses_without_backend COMMAND payirbot_controller)
    set_tests_properties(controller_refuses_without_backend PROPERTIES WILL_FAIL TRUE)

    # Phase 9: a malformed systemd environment refuses start-up (exit 2)
    # instead of running with a watchdog it cannot honour.
    add_test(NAME controller_refuses_bad_systemd_env
        COMMAND payirbot_controller --backend mock --run-seconds 0)
    set_tests_properties(controller_refuses_bad_systemd_env PROPERTIES
        ENVIRONMENT "NOTIFY_SOCKET=/tmp/payirbot-notify;WATCHDOG_USEC=abc"
        WILL_FAIL TRUE)
endif()
