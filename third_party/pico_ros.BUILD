load("@rules_cc//cc:cc_library.bzl", "cc_library")

exports_files(["thirdparty/zenoh-pico/include/zenoh-pico/config.h.in"], visibility = ["//visibility:public"])

Z = "thirdparty/zenoh-pico/"

U = "thirdparty/Micro-CDR/"

cc_library(
    name = "headers",
    hdrs = glob(["src/*.h", "thirdparty/config/**/*.h", Z + "include/**/*.h", U + "include/**/*.h"]),
    includes = ["src", "thirdparty/config", Z + "include", U + "include"],
    visibility = ["//visibility:public"],
    deps = ["@@//:zenoh_config"],
)

# all of zenoh-pico except its operating-system layers and its serial framing, which port/port.c replaces
cc_library(
    name = "pico_ros",
    srcs = ["src/picoros.c", Z + "src/system/common/platform.c"] + glob(
        [Z + "src/**/*.c", Z + "src/**/*.h", U + "src/**/*.c", U + "src/**/*.h"],
        exclude = [Z + "src/system/**", "**/serial_protocol.c"],
    ),
    copts = ["-w", "-std=gnu11"],
    visibility = ["//visibility:public"],
    deps = [":headers"],
)
