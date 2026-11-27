#include "hal/nvs_store.hpp"

#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

namespace selfwar::hal {

namespace {
constexpr const char* kTag = "nvs_store";
constexpr const char* kNamespace = "selfwar";
constexpr const char* kKey = "cfg";
}  // namespace

esp_err_t nvs_init_and_load(core::MotionConfig& cfg) {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        return err;
    }

    nvs_handle_t handle = 0;
    err = nvs_open(kNamespace, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        cfg = core::MotionConfig{};
        core::sanitize(cfg);
        return ESP_OK;
    }

    core::MotionConfig loaded{};
    size_t size = sizeof(loaded);
    err = nvs_get_blob(handle, kKey, &loaded, &size);
    nvs_close(handle);

    if (err == ESP_OK && size == sizeof(loaded) && loaded.schema_version == 1) {
        core::sanitize(loaded);
        cfg = loaded;
        ESP_LOGI(kTag, "Loaded calibration from NVS");
    } else {
        cfg = core::MotionConfig{};
        core::sanitize(cfg);
    }
    return ESP_OK;
}

esp_err_t nvs_save_config(const core::MotionConfig& cfg) {
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(kNamespace, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(handle, kKey, &cfg, sizeof(cfg));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    if (err == ESP_OK) {
        ESP_LOGI(kTag, "Saved calibration to NVS");
    }
    return err;
}

esp_err_t nvs_reset_config(core::MotionConfig& cfg) {
    cfg = core::MotionConfig{};
    core::sanitize(cfg);
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(kNamespace, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    nvs_erase_key(handle, kKey);
    err = nvs_commit(handle);
    nvs_close(handle);
    ESP_LOGI(kTag, "Reset calibration in NVS");
    return err;
}

}  // namespace selfwar::hal
