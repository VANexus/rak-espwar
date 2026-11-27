#include "hal/servo_driver.hpp"

#include <algorithm>
#include <cmath>
#include "esp_check.h"
#include "esp_log.h"

namespace selfwar::hal {

namespace {
constexpr const char* kTag = "servo_driver";
constexpr uint32_t kTimerResolutionHz = 1'000'000;  // 1 us per tick
constexpr uint32_t kPeriodTicks = 20'000;           // 20 ms (50 Hz)
}  // namespace

uint32_t ServoDriver::us_to_ticks(float us) {
    float clamped = std::clamp(std::isfinite(us) ? us : 1500.0f, 400.0f, 2600.0f);
    return static_cast<uint32_t>(std::lround(clamped));
}

esp_err_t ServoDriver::init(int left_gpio, int right_gpio) {
    mcpwm_timer_config_t timer_cfg = {};
    timer_cfg.group_id = 0;
    timer_cfg.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
    timer_cfg.resolution_hz = kTimerResolutionHz;
    timer_cfg.period_ticks = kPeriodTicks;
    timer_cfg.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
    ESP_RETURN_ON_ERROR(mcpwm_new_timer(&timer_cfg, &timer_), kTag, "new timer failed");

    mcpwm_operator_config_t oper_cfg = {};
    oper_cfg.group_id = 0;
    ESP_RETURN_ON_ERROR(mcpwm_new_operator(&oper_cfg, &oper_), kTag, "new operator failed");
    ESP_RETURN_ON_ERROR(mcpwm_operator_connect_timer(oper_, timer_), kTag, "connect timer failed");

    mcpwm_comparator_config_t cmpr_cfg = {};
    cmpr_cfg.flags.update_cmp_on_tez = true;
    ESP_RETURN_ON_ERROR(mcpwm_new_comparator(oper_, &cmpr_cfg, &cmpr_left_), kTag, "new left cmpr failed");
    ESP_RETURN_ON_ERROR(mcpwm_new_comparator(oper_, &cmpr_cfg, &cmpr_right_), kTag, "new right cmpr failed");

    // Initialize both servos to exact neutral (1500 us) before enabling output
    uint32_t neutral_ticks = us_to_ticks(1500.0f);
    ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(cmpr_left_, neutral_ticks), kTag, "set left neutral");
    ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(cmpr_right_, neutral_ticks), kTag, "set right neutral");

    mcpwm_generator_config_t gen_cfg = {};
    gen_cfg.gen_gpio_num = left_gpio;
    ESP_RETURN_ON_ERROR(mcpwm_new_generator(oper_, &gen_cfg, &gen_left_), kTag, "new left gen failed");

    gen_cfg.gen_gpio_num = right_gpio;
    ESP_RETURN_ON_ERROR(mcpwm_new_generator(oper_, &gen_cfg, &gen_right_), kTag, "new right gen failed");

    auto setup_gen_actions = [](mcpwm_gen_handle_t gen, mcpwm_cmpr_handle_t cmpr) -> esp_err_t {
        ESP_RETURN_ON_ERROR(
            mcpwm_generator_set_action_on_timer_event(
                gen,
                MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)),
            kTag, "set timer action");
        ESP_RETURN_ON_ERROR(
            mcpwm_generator_set_action_on_compare_event(
                gen,
                MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, cmpr, MCPWM_GEN_ACTION_LOW)),
            kTag, "set compare action");
        return ESP_OK;
    };

    ESP_RETURN_ON_ERROR(setup_gen_actions(gen_left_, cmpr_left_), kTag, "left actions");
    ESP_RETURN_ON_ERROR(setup_gen_actions(gen_right_, cmpr_right_), kTag, "right actions");

    ESP_RETURN_ON_ERROR(mcpwm_timer_enable(timer_), kTag, "enable timer");
    ESP_RETURN_ON_ERROR(mcpwm_timer_start_stop(timer_, MCPWM_TIMER_START_NO_STOP), kTag, "start timer");

    // Start with PWM output forced LOW so servos never creep at idle on boot
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(gen_left_, 0, true), kTag, "force left low");
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(gen_right_, 0, true), kTag, "force right low");
    output_active_ = false;

    initialized_ = true;
    ESP_LOGI(kTag, "MCPWM 50Hz servo driver ready (L=GPIO%d, R=GPIO%d)", left_gpio, right_gpio);
    return ESP_OK;
}

esp_err_t ServoDriver::set_pulse_us(float left_us, float right_us, bool active) {
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!active) {
        if (output_active_) {
            ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(gen_left_, 0, true), kTag, "force left low");
            ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(gen_right_, 0, true), kTag, "force right low");
            output_active_ = false;
        }
        return ESP_OK;
    }

    ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(cmpr_left_, us_to_ticks(left_us)), kTag, "set left");
    ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(cmpr_right_, us_to_ticks(right_us)), kTag, "set right");
    if (!output_active_) {
        ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(gen_left_, -1, true), kTag, "release left");
        ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(gen_right_, -1, true), kTag, "release right");
        output_active_ = true;
    }
    return ESP_OK;
}

}  // namespace selfwar::hal
