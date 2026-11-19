/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/dhcpv4.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_mgmt.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(wifi, LOG_LEVEL_INF);

#include "wifi.h"

/* ========================================================================= */
/* Private Data */
/* ========================================================================= */

#define EVT_CONNECTED BIT(0)
#define EVT_FAILED    BIT(1)
#define EVT_GOT_IP    BIT(2)

#define WIFI_EVENTS (NET_EVENT_WIFI_CONNECT_RESULT | NET_EVENT_WIFI_DISCONNECT_RESULT)
#define IPV4_EVENTS (NET_EVENT_IPV4_ADDR_ADD | NET_EVENT_IPV4_ADDR_DEL)

static struct net_if*                 iface;
static struct net_mgmt_event_callback wifi_cb;
static struct net_mgmt_event_callback ipv4_cb;
static K_EVENT_DEFINE(wifi_events);

/* ========================================================================= */
/* Event Handlers */
/* ========================================================================= */

/**
 * @brief Wi-Fi management events: track association.
 *
 * @param[in]   cb          callback holding the event info
 * @param[in]   event       NET_EVENT_WIFI_* event
 * @param[in]   evt_iface   interface the event is for
 */
static void wifi_event_handler(struct net_mgmt_event_callback* cb, uint64_t event,
                               struct net_if* evt_iface)
{
    const struct wifi_status* status = cb->info;

    ARG_UNUSED(evt_iface);

    if (event == NET_EVENT_WIFI_CONNECT_RESULT) {
        if (status != NULL && status->status != 0) {
            LOG_WRN("Connect failed (%d)", status->status);
            k_event_post(&wifi_events, EVT_FAILED);
        } else {
            LOG_INF("Associated");
            k_event_post(&wifi_events, EVT_CONNECTED);
        }
    } else if (event == NET_EVENT_WIFI_DISCONNECT_RESULT) {
        LOG_WRN("Disconnected");
        k_event_clear(&wifi_events, EVT_CONNECTED | EVT_GOT_IP);
    }
}

/**
 * @brief IPv4 events: track the DHCP lease.
 *
 * @param[in]   cb          callback
 * @param[in]   event       NET_EVENT_IPV4_* event
 * @param[in]   evt_iface   interface the event is for
 */
static void ipv4_event_handler(struct net_mgmt_event_callback* cb, uint64_t event,
                               struct net_if* evt_iface)
{
    ARG_UNUSED(cb);
    ARG_UNUSED(evt_iface);

    if (event == NET_EVENT_IPV4_ADDR_ADD) {
        LOG_INF("Got an IPv4 address");
        k_event_post(&wifi_events, EVT_GOT_IP);
    } else if (event == NET_EVENT_IPV4_ADDR_DEL) {
        k_event_clear(&wifi_events, EVT_GOT_IP);
    }
}

/* ========================================================================= */
/* Public API */
/* ========================================================================= */

int wifi_init(void)
{
    iface = net_if_get_wifi_sta();
    if (iface == NULL) {
        iface = net_if_get_default();
    }
    if (iface == NULL) {
        LOG_ERR("No Wi-Fi interface");
        return -ENODEV;
    }

    net_mgmt_init_event_callback(&wifi_cb, wifi_event_handler, WIFI_EVENTS);
    net_mgmt_add_event_callback(&wifi_cb);
    net_mgmt_init_event_callback(&ipv4_cb, ipv4_event_handler, IPV4_EVENTS);
    net_mgmt_add_event_callback(&ipv4_cb);

    /* DHCP waits for the link and renews by itself */
    net_dhcpv4_start(iface);
    return 0;
}

int wifi_connect(const char* ssid, const char* psk, int timeout_ms)
{
    struct wifi_connect_req_params params = {
        .ssid        = (const uint8_t*)ssid,
        .ssid_length = (uint8_t)strlen(ssid),
        .psk         = (const uint8_t*)psk,
        .psk_length  = (uint8_t)strlen(psk),
        .security    = (psk[0] != '\0') ? WIFI_SECURITY_TYPE_PSK : WIFI_SECURITY_TYPE_NONE,
        .channel     = WIFI_CHANNEL_ANY,
        .band        = WIFI_FREQ_BAND_2_4_GHZ,
        .mfp         = WIFI_MFP_OPTIONAL,
        .timeout     = SYS_FOREVER_MS,
    };
    uint32_t got;
    int      ret;

    if (k_event_test(&wifi_events, EVT_CONNECTED)) {
        net_mgmt(NET_REQUEST_WIFI_DISCONNECT, iface, NULL, 0);
        k_msleep(200);
    }
    k_event_clear(&wifi_events, EVT_CONNECTED | EVT_FAILED | EVT_GOT_IP);

    LOG_INF("Connecting to \"%s\"", ssid);
    ret = net_mgmt(NET_REQUEST_WIFI_CONNECT, iface, &params, sizeof(params));
    if (ret < 0) {
        LOG_ERR("Connect request failed (%d)", ret);
        return ret;
    }

    got = k_event_wait(&wifi_events, EVT_CONNECTED | EVT_FAILED, false, K_MSEC(timeout_ms));
    if (!(got & EVT_CONNECTED)) {
        return (got & EVT_FAILED) ? -ECONNREFUSED : -ETIMEDOUT;
    }

    got = k_event_wait(&wifi_events, EVT_GOT_IP, false, K_MSEC(timeout_ms));
    return (got & EVT_GOT_IP) ? 0 : -ETIMEDOUT;
}

bool wifi_is_online(void)
{ return k_event_test(&wifi_events, EVT_CONNECTED | EVT_GOT_IP) == (EVT_CONNECTED | EVT_GOT_IP); }
