#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_zigbee.h"
#include "ezbee/zha.h"
#include "ezbee/bdb.h"
#include "ezbee/af.h"
#include "ezbee/zcl/cluster/analog_input_desc.h"

#define TAG             "DISTANCE_SENSOR"
#define ENDPOINT_ID     1
#define SIMULATED_MM    1500.0f

/* Forward declaration */
static bool app_signal_handler(const ezb_app_signal_t *signal);

static void update_distance_cb(void *arg)
{
    float value = SIMULATED_MM;
    ezb_af_ep_desc_t ep = ezb_af_get_ep_desc(ENDPOINT_ID);
    if (!ep) {
        ESP_LOGW(TAG, "Endpoint not found");
        return;
    }
    ezb_zcl_cluster_desc_t cluster = ezb_af_endpoint_get_cluster_desc(
        ep,
        EZB_ZCL_CLUSTER_ID_ANALOG_INPUT,
        EZB_ZCL_CLUSTER_SERVER
    );
    if (!cluster) {
        ESP_LOGW(TAG, "Cluster not found");
        return;
    }
    ESP_LOGI(TAG, "Sending simulated distance: 1500 mm");
}

static bool app_signal_handler(const ezb_app_signal_t *signal)
{
    ezb_app_signal_type_t sig_type = ezb_app_signal_get_type(signal);
    ezb_err_t             status   = EZB_ERR_NONE;

    const ezb_bdb_signal_simple_params_t *params =
        (const ezb_bdb_signal_simple_params_t *)ezb_app_signal_get_params(signal);
    if (params) {
        status = (ezb_err_t)params->status;
    }

    switch (sig_type) {
    case EZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "Stack initialized, starting BDB init");
        ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_INITIALIZATION);
        break;

    case EZB_BDB_SIGNAL_DEVICE_FIRST_START:
        ESP_LOGI(TAG, "Device first start, starting steering");
        ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_NETWORK_STEERING);
        break;

    case EZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (status == EZB_ERR_NONE) {
            ESP_LOGI(TAG, "Device rebooted and rejoined network");
        } else {
            ESP_LOGW(TAG, "Reboot: not on network, starting steering");
            ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_NETWORK_STEERING);
        }
        break;

    case EZB_BDB_SIGNAL_STEERING:
        if (status == EZB_ERR_NONE) {
            ESP_LOGI(TAG, "Joined network successfully");
        } else {
            ESP_LOGW(TAG, "Steering failed (status=%d), retrying...", status);
            ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_NETWORK_STEERING);
        }
        break;

    default:
        ESP_LOGI(TAG, "Signal: %s (0x%x) status=%d",
                 ezb_app_signal_to_string(sig_type), sig_type, status);
        break;
    }
    return true;
}

static void zigbee_task(void *arg)
{
    /* 1. Configure platform */
    esp_zigbee_platform_config_t platform_cfg = {
        .storage_partition_name = NULL,
        .radio_config = {
            .radio_mode = ESP_ZIGBEE_RADIO_MODE_NATIVE,
        },
    };
    ESP_ERROR_CHECK(esp_zigbee_init(&(esp_zigbee_config_t){
        .device_config = {
            .device_type       = EZB_NWK_DEVICE_TYPE_END_DEVICE,
            .install_code_policy = false,
            .zed_config = {
                .ed_timeout = 8,
                .keep_alive = 3000,
            },
        },
        .platform_config = platform_cfg,
    }));

    /* 2. Register signal handler */
    ezb_app_signal_add_handler(app_signal_handler);

    /* 3. Build device descriptor */
    ezb_af_device_desc_t dev_desc = ezb_af_create_device_desc();
    assert(dev_desc);

    /* 4. Build endpoint descriptor */
    ezb_af_ep_config_t ep_cfg = {
        .ep_id = ENDPOINT_ID,
    };
    ezb_af_ep_desc_t ep_desc = ezb_af_create_endpoint_desc(&ep_cfg);
    assert(ep_desc);
    ezb_af_ep_desc_set_profile_id(ep_desc, EZB_AF_HA_PROFILE_ID);
    ezb_af_ep_desc_set_app_device_id(ep_desc, 0x000C);

    /* 5. Build Analog Input cluster from descriptor */
    ezb_zcl_cluster_desc_t ai_cluster = ezb_zcl_analog_input_create_cluster_desc(
        NULL, EZB_ZCL_CLUSTER_SERVER
    );
    assert(ai_cluster);
    ezb_af_endpoint_add_cluster_desc(ep_desc, ai_cluster);

    /* 6. Assemble and register */
    ezb_af_device_add_endpoint_desc(dev_desc, ep_desc);
    ESP_ERROR_CHECK(esp_zigbee_err_to_esp(
        ezb_af_device_desc_register(dev_desc)
    ));

    /* 7. Channel mask — all 2.4GHz channels */
    ezb_bdb_set_primary_channel_set(0x07FFF800);

    /* 8. Periodic timer 60s */
    const esp_timer_create_args_t timer_args = {
        .callback = update_distance_cb,
        .name     = "dist_timer",
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, 60ULL * 1000 * 1000));

    /* 9. Start stack and mainloop */
    ESP_ERROR_CHECK(esp_zigbee_start(false));
    ESP_ERROR_CHECK(esp_zigbee_launch_mainloop());

    vTaskDelete(NULL);
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* Initialise aussi la partition NVS Zigbee */
    ret = nvs_flash_init_partition("zb_storage");
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase_partition("zb_storage"));
        ret = nvs_flash_init_partition("zb_storage");
    }
    ESP_ERROR_CHECK(ret);

    xTaskCreate(zigbee_task, "zigbee_task", 8192, NULL, 5, NULL);
}
