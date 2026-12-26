cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(automotive_can_gateway_node1)

target_include_directories(app PRIVATE
    main
    components/can_gateway
    components/dbc_decoder
    components/safety_monitor
    components/diag_shell
)

target_sources(app PRIVATE
    main/main.c
    components/can_gateway/can_gateway.c
    components/dbc_decoder/dbc_decoder.c
    components/safety_monitor/safety_monitor.c
    components/diag_shell/diag_shell.c
)