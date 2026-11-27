#pragma once

#include <cstdint>
#include "driver/mcpwm_prelude.h"
#include "esp_err.h"

namespace selfwar::hal {

class ServoDriver {
public:
    esp_err_t init(int left_gpio, int right_gpio);
    esp_err_t set_pulse_us(float left_us, float right_us, bool active = true);

private:
    static uint32_t us_to_ticks(float us);

    mcpwm_timer_handle_t timer_ = nullptr;
    mcpwm_oper_handle_t oper_ = nullptr;
    mcpwm_cmpr_handle_t cmpr_left_ = nullptr;
    mcpwm_cmpr_handle_t cmpr_right_ = nullptr;
    mcpwm_gen_handle_t gen_left_ = nullptr;
    mcpwm_gen_handle_t gen_right_ = nullptr;
    bool initialized_ = false;
    bool output_active_ = false;
};

}  // namespace selfwar::hal
