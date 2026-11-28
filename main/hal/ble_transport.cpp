#include "hal/ble_transport.hpp"

#include <cstring>
#include "esp_bt.h"
#include "esp_log.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

extern "C" void ble_store_config_init(void);

namespace selfwar::hal {

namespace {
constexpr const char* kTag = "ble_transport";

BleCallbacks g_cbs{};
const char* g_device_name = "ESP32C6_Controller";
uint8_t g_own_addr_type = 0;
uint16_t g_conn_handle = BLE_HS_CONN_HANDLE_NONE;
uint16_t g_tx_val_handle = 0;
bool g_notify_enabled = false;

#if CONFIG_SELFWAR_BLE_PROFILE_NUS
// NUS Service: 6e400001-b5a3-f393-e0a9-e50e24dcca9e
const ble_uuid128_t kSvcUuid = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x01, 0x00, 0x40, 0x6e);
// NUS RX: 6e400002-b5a3-f393-e0a9-e50e24dcca9e
const ble_uuid128_t kRxUuid = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x02, 0x00, 0x40, 0x6e);
// NUS TX: 6e400003-b5a3-f393-e0a9-e50e24dcca9e
const ble_uuid128_t kTxUuid = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x03, 0x00, 0x40, 0x6e);
#else
// FFE0/FFE1 BLE Serial Service
const ble_uuid16_t kSvcUuid = BLE_UUID16_INIT(0xFFE0);
const ble_uuid16_t kDataUuid = BLE_UUID16_INIT(0xFFE1);
#endif

int gatt_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                   struct ble_gatt_access_ctxt* ctxt, void* arg) {
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        uint8_t buf[128];
        uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        if (len > sizeof(buf)) {
            len = sizeof(buf);
        }
        uint16_t copied = 0;
        int rc = ble_hs_mbuf_to_flat(ctxt->om, buf, len, &copied);
        if (rc == 0 && g_cbs.on_rx) {
            g_cbs.on_rx(buf, copied, g_cbs.ctx);
        }
        return 0;
    }
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        return 0;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

#if CONFIG_SELFWAR_BLE_ENABLE_PASSKEY
constexpr uint16_t kRxAuthFlag = BLE_GATT_CHR_F_WRITE_AUTHEN;
#else
constexpr uint16_t kRxAuthFlag = 0;
#endif

#if CONFIG_SELFWAR_BLE_PROFILE_NUS
const struct ble_gatt_chr_def kChrDefs[] = {
    {
        .uuid = &kRxUuid.u,
        .access_cb = gatt_access_cb,
        .arg = nullptr,
        .descriptors = nullptr,
        .flags = static_cast<uint16_t>(BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP | kRxAuthFlag),
        .min_key_size = 0,
        .val_handle = nullptr,
        .cpfd = nullptr,
    },
    {
        .uuid = &kTxUuid.u,
        .access_cb = gatt_access_cb,
        .arg = nullptr,
        .descriptors = nullptr,
        .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
        .min_key_size = 0,
        .val_handle = &g_tx_val_handle,
        .cpfd = nullptr,
    },
    {},
};
#else
const struct ble_gatt_chr_def kChrDefs[] = {
    {
        .uuid = &kDataUuid.u,
        .access_cb = gatt_access_cb,
        .arg = nullptr,
        .descriptors = nullptr,
        .flags = static_cast<uint16_t>(BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE |
                 BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_NOTIFY | kRxAuthFlag),
        .min_key_size = 0,
        .val_handle = &g_tx_val_handle,
        .cpfd = nullptr,
    },
    {},
};
#endif

const struct ble_gatt_svc_def kGattSvcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &kSvcUuid.u,
        .includes = nullptr,
        .characteristics = kChrDefs,
    },
    {},
};

void start_advertising();

int gap_event_cb(struct ble_gap_event* event, void* arg) {
    (void)arg;
    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                g_conn_handle = event->connect.conn_handle;
                g_notify_enabled = false;
                ESP_LOGI(kTag, "BLE connected (handle=%u)", g_conn_handle);
            } else {
                start_advertising();
            }
            return 0;

        case BLE_GAP_EVENT_ENC_CHANGE:
            ESP_LOGI(kTag, "BLE encryption status=%d", event->enc_change.status);
            return 0;

        case BLE_GAP_EVENT_PASSKEY_ACTION: {
#if CONFIG_SELFWAR_BLE_ENABLE_PASSKEY
            if (event->passkey.params.action == BLE_SM_IOACT_DISP) {
                struct ble_sm_io pkey = {};
                pkey.action = event->passkey.params.action;
                pkey.passkey = static_cast<uint32_t>(CONFIG_SELFWAR_BLE_PASSKEY);
                ble_sm_inject_io(event->passkey.conn_handle, &pkey);
                ESP_LOGI(kTag, "Passkey requested -> %06lu",
                         static_cast<unsigned long>(pkey.passkey));
            }
#endif
            return 0;
        }

        case BLE_GAP_EVENT_REPEAT_PAIRING: {
            struct ble_gap_conn_desc desc = {};
            if (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0) {
                ble_store_util_delete_peer(&desc.peer_id_addr);
            }
            return BLE_GAP_REPEAT_PAIRING_RETRY;
        }

        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGI(kTag, "BLE disconnected (reason=%d)", event->disconnect.reason);
            g_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            g_notify_enabled = false;
            if (g_cbs.on_disconnect) {
                g_cbs.on_disconnect(g_cbs.ctx);
            }
            start_advertising();
            return 0;

        case BLE_GAP_EVENT_SUBSCRIBE:
            if (event->subscribe.attr_handle == g_tx_val_handle) {
                g_notify_enabled = (event->subscribe.cur_notify != 0);
            }
            return 0;

        case BLE_GAP_EVENT_ADV_COMPLETE:
            start_advertising();
            return 0;

        default:
            return 0;
    }
}

void start_advertising() {
    struct ble_hs_adv_fields fields = {};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = reinterpret_cast<const uint8_t*>(g_device_name);
    fields.name_len = static_cast<uint8_t>(std::strlen(g_device_name));
    fields.name_is_complete = 1;
    ble_gap_adv_set_fields(&fields);

    struct ble_hs_adv_fields rsp = {};
#if CONFIG_SELFWAR_BLE_PROFILE_NUS
    rsp.uuids128 = &kSvcUuid;
    rsp.num_uuids128 = 1;
    rsp.uuids128_is_complete = 1;
#else
    rsp.uuids16 = &kSvcUuid;
    rsp.num_uuids16 = 1;
    rsp.uuids16_is_complete = 1;
#endif
    ble_gap_adv_rsp_set_fields(&rsp);

    struct ble_gap_adv_params adv_params = {};
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    adv_params.itvl_min = 32;  // 20 ms
    adv_params.itvl_max = 64;  // 40 ms
    int rc = ble_gap_adv_start(g_own_addr_type, nullptr, BLE_HS_FOREVER,
                               &adv_params, gap_event_cb, nullptr);
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGW(kTag, "ble_gap_adv_start rc=%d", rc);
    }
}

void on_sync() {
    ble_hs_util_ensure_addr(0);
    ble_hs_id_infer_auto(0, &g_own_addr_type);
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, ESP_PWR_LVL_P9);
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, ESP_PWR_LVL_P9);
    start_advertising();
#if CONFIG_SELFWAR_BLE_ENABLE_PASSKEY
    ESP_LOGI(kTag, "BLE advertising as '%s' (+9dBm, passkey=%06d)",
             g_device_name, CONFIG_SELFWAR_BLE_PASSKEY);
#else
    ESP_LOGI(kTag, "BLE advertising as '%s' (+9dBm)", g_device_name);
#endif
}

void on_reset(int reason) {
    ESP_LOGW(kTag, "NimBLE reset reason=%d", reason);
}

void nimble_host_task(void* param) {
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

}  // namespace

bool BleTransport::init(const char* device_name, BleCallbacks cbs) {
    g_device_name = device_name ? device_name : "ESP32C6_Controller";
    g_cbs = cbs;

    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "nimble_port_init failed: %s", esp_err_to_name(err));
        return false;
    }

    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
#if CONFIG_SELFWAR_BLE_ENABLE_PASSKEY
    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_DISP_ONLY;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
#endif
    ble_store_config_init();

    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_svc_gap_device_name_set(g_device_name);

    int rc = ble_gatts_count_cfg(kGattSvcs);
    if (rc != 0) {
        ESP_LOGE(kTag, "ble_gatts_count_cfg rc=%d", rc);
        return false;
    }
    rc = ble_gatts_add_svcs(kGattSvcs);
    if (rc != 0) {
        ESP_LOGE(kTag, "ble_gatts_add_svcs rc=%d", rc);
        return false;
    }

    nimble_port_freertos_init(nimble_host_task);
    return true;
}

bool BleTransport::notify(std::string_view text) {
    if (g_conn_handle == BLE_HS_CONN_HANDLE_NONE || !g_notify_enabled || text.empty()) {
        return false;
    }
    struct os_mbuf* om = ble_hs_mbuf_from_flat(text.data(), static_cast<uint16_t>(text.size()));
    if (!om) {
        return false;
    }
    return ble_gatts_notify_custom(g_conn_handle, g_tx_val_handle, om) == 0;
}

bool BleTransport::is_connected() const {
    return g_conn_handle != BLE_HS_CONN_HANDLE_NONE;
}

void BleTransport::ensure_advertising() {
    if (g_conn_handle == BLE_HS_CONN_HANDLE_NONE && !ble_gap_adv_active()) {
        ESP_LOGW(kTag, "BLE advertising stopped unexpectedly, restarting");
        start_advertising();
    }
}

}  // namespace selfwar::hal
