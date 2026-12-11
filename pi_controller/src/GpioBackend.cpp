#include "payirbot/GpioBackend.h"

namespace payirbot {

const char* toString(Level level) noexcept {
    return level == Level::High ? "HIGH" : "LOW";
}

}  // namespace payirbot
