/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

/**
 * @file wifi.h
 * @brief Station-mode Wi-Fi with DHCP.
 */

#pragma once

#include <stdbool.h>

/**
 * @brief Register for Wi-Fi and IPv4 events and start DHCP.
 *
 * @return 0 on success, -ENODEV without a Wi-Fi interface
 */
int wifi_init(void);

/**
 * @brief Connect to a network and wait for an IPv4 address.
 *
 * Disconnects first if already connected to another network.
 *
 * @param[in]   ssid        network name
 * @param[in]   psk         password, empty for an open network
 * @param[in]   timeout_ms  how long to wait for an address
 *
 * @return 0 when online, negative errno otherwise
 */
int wifi_connect(const char* ssid, const char* psk, int timeout_ms);

/**
 * @brief Whether the station is associated and has an IPv4 address.
 *
 * @return true when online
 */
bool wifi_is_online(void);
