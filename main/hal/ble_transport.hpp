#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

namespace selfwar::hal {

struct BleCallbacks {
    void (*on_rx)(const uint8_t* data, size_t len, void* ctx) = nullptr;
    void (*on_disconnect)(void* ctx) = nullptr;
    void* ctx = nullptr;
};

class BleTransport {
public:
    bool init(const char* device_name, BleCallbacks cbs);
    bool notify(std::string_view text);
    bool is_connected() const;
    void ensure_advertising();
};

}  // namespace selfwar::hal
