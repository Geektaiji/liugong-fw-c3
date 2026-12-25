#include "ble_svc.h"
#include "ota_ble.h"

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "ble";

static uint8_t s_addr_type;
static uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE;
static int s_mtu = 23;         /* 协商后的 ATT MTU（默认 23=20 字节负载） */
static uint16_t s_tx_handle;
static bool s_subscribed;
static ble_cmd_cb_t s_on_cmd;
static char s_name[20] = "LG-STEP";

/* UUID 按 NimBLE 的小端字节序列写：字符串 6e400010-… 反过来就是下面这些 */
static const ble_uuid128_t svc_uuid = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x10, 0x00, 0x40, 0x6e);
static const ble_uuid128_t rx_uuid = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x11, 0x00, 0x40, 0x6e);
static const ble_uuid128_t tx_uuid = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x12, 0x00, 0x40, 0x6e);

static int gatt_access(uint16_t conn, uint16_t attr,
                       struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn;
    (void)attr;
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        uint8_t buf[245] = {0};
        uint16_t out = 0;
        uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        if (len > sizeof(buf)) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        if (ble_hs_mbuf_to_flat(ctxt->om, buf, len, &out) != 0) return BLE_ATT_ERR_UNLIKELY;
        if (out >= 1) {
            if (buf[0] >= 0xF0) {
                bool accepted = ota_ble_handle(buf, out);
                if (!accepted) ESP_LOGW(TAG, "OTA 帧 0x%02x 被拒绝", buf[0]);
                return accepted ? 0 : BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }
            ESP_LOGI(TAG, "命令 0x%02x len=%u", buf[0], (unsigned)out);
            if (s_on_cmd) s_on_cmd(buf, out);
        }
        return 0;
    }
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        static const uint8_t ver[] = {0x01, 0x01, 0xA5};   // 1.1: signed BLE OTA
        if (os_mbuf_append(ctxt->om, ver, sizeof(ver)) != 0) return BLE_ATT_ERR_INSUFFICIENT_RES;
        return 0;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_chr_def chars[] = {
    {
        .uuid = &rx_uuid.u,
        .access_cb = gatt_access,
        .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
    },
    {
        .uuid = &tx_uuid.u,
        .access_cb = gatt_access,
        .flags = BLE_GATT_CHR_F_NOTIFY,
        .val_handle = &s_tx_handle,
    },
    {0}
};

static const struct ble_gatt_svc_def svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &svc_uuid.u,
        .characteristics = chars,
    },
    {0}
};

static int gap_event(struct ble_gap_event *ev, void *arg);

static void adv_start(void)
{
    struct ble_hs_adv_fields f;
    memset(&f, 0, sizeof(f));
    f.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    /* 128 位 UUID 放广播里，App 才能按服务过滤（名字+UUID 一起放会超 31 字节） */
    f.uuids128 = &svc_uuid;
    f.num_uuids128 = 1;
    f.uuids128_is_complete = 1;
    int rc = ble_gap_adv_set_fields(&f);
    if (rc != 0) ESP_LOGE(TAG, "adv_set_fields rc=%d", rc);

    struct ble_hs_adv_fields rsp;
    memset(&rsp, 0, sizeof(rsp));
    rsp.name = (const uint8_t *)s_name;
    rsp.name_len = strlen(s_name);
    rsp.name_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&rsp);
    if (rc != 0) ESP_LOGE(TAG, "adv_rsp rc=%d", rc);

    struct ble_gap_adv_params p;
    memset(&p, 0, sizeof(p));
    p.conn_mode = BLE_GAP_CONN_MODE_UND;
    p.disc_mode = BLE_GAP_DISC_MODE_GEN;
    p.itvl_min = 0x20;
    p.itvl_max = 0x30;
    p.channel_map = 7;
    rc = ble_gap_adv_start(s_addr_type, NULL, BLE_HS_FOREVER, &p, gap_event, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) ESP_LOGE(TAG, "adv_start rc=%d", rc);
    else ESP_LOGI(TAG, "广播中：%s", s_name);
}

static int gap_event(struct ble_gap_event *ev, void *arg)
{
    (void)arg;
    switch (ev->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (ev->connect.status == 0) {
            s_conn = ev->connect.conn_handle;
            ESP_LOGI(TAG, "手机已连接 conn=%d", s_conn);
            ble_gattc_exchange_mtu(s_conn, NULL, NULL);   /* IDF 5.4 就叫这个 */
        } else {
            adv_start();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGW(TAG, "断开 reason=%d", ev->disconnect.reason);
        ota_ble_abort();
        s_conn = BLE_HS_CONN_HANDLE_NONE;
        s_subscribed = false;
        adv_start();
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        adv_start();
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE:
        if (ev->subscribe.attr_handle == s_tx_handle) {
            s_subscribed = ev->subscribe.cur_notify != 0;
            ESP_LOGI(TAG, "notify 订阅=%d", s_subscribed);
        }
        return 0;

    case BLE_GAP_EVENT_MTU:
        s_mtu = ev->mtu.value;
        ESP_LOGI(TAG, "MTU=%d", ev->mtu.value);
        return 0;

    default:
        return 0;
    }
}

static void on_sync(void)
{
    ble_hs_util_ensure_addr(0);
    ble_hs_id_infer_auto(0, &s_addr_type);
    uint8_t a[6] = {0};
    ble_hs_id_copy_addr(s_addr_type, a, NULL);
    snprintf(s_name, sizeof(s_name), "LG-STEP-%02X%02X", a[4], a[5]);
    ble_svc_gap_device_name_set(s_name);
    ESP_LOGI(TAG, "MAC=%02X:%02X:%02X:%02X:%02X:%02X 名字=%s",
             a[0], a[1], a[2], a[3], a[4], a[5], s_name);
    adv_start();
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "host reset reason=%d", reason);
}

static void host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

bool ble_start(ble_cmd_cb_t on_cmd)
{
    s_on_cmd = on_cmd;
    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init: %s", esp_err_to_name(err));
        return false;
    }
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    if (ble_gatts_count_cfg(svcs) != 0 || ble_gatts_add_svcs(svcs) != 0) {
        ESP_LOGE(TAG, "GATT 注册失败");
        return false;
    }
    nimble_port_freertos_init(host_task);
    ESP_LOGI(TAG, "BLE 启动");
    return true;
}

void ble_notify(const uint8_t *data, size_t len)
{
    if (s_conn == BLE_HS_CONN_HANDLE_NONE || !s_tx_handle || !s_subscribed) return;
    struct os_mbuf *om = ble_hs_mbuf_from_flat(data, (uint16_t)len);
    if (!om) return;
    int rc = ble_gatts_notify_custom(s_conn, s_tx_handle, om);
    if (rc != 0 && rc != BLE_HS_ENOTCONN && rc != BLE_HS_EDISABLED) {
        ESP_LOGW(TAG, "notify rc=%d", rc);
    }
}

bool ble_connected(void) { return s_conn != BLE_HS_CONN_HANDLE_NONE; }
int ble_mtu(void) { return s_mtu; }
const char *ble_dev_name(void) { return s_name; }
