#pragma once

#include "core/config.hpp"
#include "esp_err.h"

namespace selfwar::hal {

esp_err_t nvs_init_and_load(core::MotionConfig& cfg);
esp_err_t nvs_save_config(const core::MotionConfig& cfg);
esp_err_t nvs_reset_config(core::MotionConfig& cfg);

}  // namespace selfwar::hal
