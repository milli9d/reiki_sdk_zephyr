# Copyright (c) 2026 Milind Singh
# SPDX-License-Identifier: MIT

cmake_minimum_required(VERSION 3.20.0)

set(REIKI_ROOT_DIR ${CMAKE_CURRENT_LIST_DIR}/../../../)

list(APPEND EXTRA_ZEPHYR_MODULES
    ${REIKI_ROOT_DIR}/sdk/
)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(spotify_thing)

target_sources(app PRIVATE
    src/main.c
    src/creds.c
    src/wifi.c
    src/https.c
    src/mjson.c
    src/art.c
    src/invert.c
    src/buttons.c
    src/cover_store.c
    src/tracks.c
    src/spotify.c
    src/splash.c
    src/ui.c
)

# Root CAs for accounts.spotify.com, api.spotify.com and i.scdn.co
set(gen_dir ${ZEPHYR_BINARY_DIR}/include/generated)
generate_inc_file_for_target(app certs/spotify_roots.pem ${gen_dir}/spotify_roots.pem.inc)
