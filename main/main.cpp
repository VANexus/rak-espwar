#include <atomic>
#include <cstdint>
#include <string_view>

#include "core/config.hpp"
#include "core/motion_planner.hpp"
#include "core/protocol.hpp"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/ble_transport.hpp"
#include "hal/nvs_store.hpp"
#include "hal/servo_driver.hpp"

static_assert(__cplusplus > 202302L, "Expected C++26 (-std=gnu++26)");

namespace {
constexpr const char* kTag = "selfwar";

struct AppState {
    portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
    selfwar::core::DriveController controller{};
    selfwar::hal::ServoDriver servos{};
    selfwar::hal::BleTransport ble{};
    std::atomic<bool> pending_nvs_save{false};
    std::atomic<bool> pending_nvs_reset{false};
};

AppState g_app{};

uint32_t now_ms() {
    return static_cast<uint32_t>(esp_timer_get_time() / 1000ULL);
}

void on_ble_rx(const uint8_t* data, size_t len, void* ctx) {
    auto* app = static_cast<AppState*>(ctx);
    auto cmd = selfwar::core::parse_command(data, len);
    uint32_t t = now_ms();

#if CONFIG_SELFWAR_VERBOSE_LOGGING
    ESP_LOGI(kTag, "RX len=%u kind=%d", static_cast<unsigned>(len), static_cast<int>(cmd.kind));
#endif

    selfwar::core::CommandResult res{};
    taskENTER_CRITICAL(&app->lock);
    res = app->controller.apply_command(cmd, t);
    taskEXIT_CRITICAL(&app->lock);

    if (res.request_nvs_save) {
        app->pending_nvs_save.store(true, std::memory_order_release);
    }
    if (res.request_nvs_reset) {
        app->pending_nvs_reset.store(true, std::memory_order_release);
    }
    if (res.send_reply) {
        app->ble.notify(std::string_view{res.reply});
    }
}

void on_ble_disconnect(void* ctx) {
    auto* app = static_cast<AppState*>(ctx);
    taskENTER_CRITICAL(&app->lock);
    app->controller.on_disconnect();
    taskEXIT_CRITICAL(&app->lock);
}

}  // namespace

extern "C" void app_main(void) {
    selfwar::core::MotionConfig cfg{};
    ESP_ERROR_CHECK(selfwar::hal::nvs_init_and_load(cfg));
    g_app.controller.set_config(cfg);

    ESP_ERROR_CHECK(g_app.servos.init(CONFIG_SELFWAR_LEFT_SERVO_GPIO,
                                      CONFIG_SELFWAR_RIGHT_SERVO_GPIO));

    selfwar::hal::BleCallbacks cbs{
        .on_rx = on_ble_rx,
        .on_disconnect = on_ble_disconnect,
        .ctx = &g_app,
    };
    if (!g_app.ble.init(CONFIG_SELFWAR_DEVICE_NAME, cbs)) {
        ESP_LOGE(kTag, "BLE init failed");
        return;
    }

    ESP_LOGI(kTag, "SelfWar ESP32-C6 ready (reset_reason=%d, L=GPIO%d, R=GPIO%d, rate=%lu Hz)",
             static_cast<int>(esp_reset_reason()),
             CONFIG_SELFWAR_LEFT_SERVO_GPIO,
             CONFIG_SELFWAR_RIGHT_SERVO_GPIO,
             static_cast<unsigned long>(cfg.control_rate_hz));

    const TickType_t period_ticks = pdMS_TO_TICKS(5);  // 200 Hz
    const float dt_s = 0.005f;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t adv_check_ticks = 0;

    while (true) {
        vTaskDelayUntil(&last_wake, period_ticks);

        if (++adv_check_ticks >= 400) {  // every 2s
            adv_check_ticks = 0;
            g_app.ble.ensure_advertising();
        }

        selfwar::core::ServoOutput out{};
        taskENTER_CRITICAL(&g_app.lock);
        out = g_app.controller.step(now_ms(), dt_s);
        taskEXIT_CRITICAL(&g_app.lock);

        g_app.servos.set_pulse_us(out.left_us, out.right_us, out.active);

        if (g_app.pending_nvs_save.exchange(false, std::memory_order_acq_rel)) {
            selfwar::core::MotionConfig snapshot{};
            taskENTER_CRITICAL(&g_app.lock);
            snapshot = g_app.controller.config();
            taskEXIT_CRITICAL(&g_app.lock);
            selfwar::hal::nvs_save_config(snapshot);
        }

        if (g_app.pending_nvs_reset.exchange(false, std::memory_order_acq_rel)) {
            selfwar::core::MotionConfig fresh{};
            selfwar::hal::nvs_reset_config(fresh);
            taskENTER_CRITICAL(&g_app.lock);
            g_app.controller.set_config(fresh);
            taskEXIT_CRITICAL(&g_app.lock);
        }
    }
}
