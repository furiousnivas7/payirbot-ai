#pragma once
// Hardware abstraction for GPIO lines.
//
// This interface is deliberately independent of any Raspberry Pi GPIO
// library. A mock implementation exists (MockGpioBackend); a real backend
// (libgpiod, lgpio or pigpio) will be added once the Pi's installed library
// and version have been verified. Line numbers are BCM GPIO numbers.

#include <stdexcept>
#include <string>

namespace payirbot {

enum class Level { Low, High };

// Input bias. `Unchanged` leaves whatever the system has configured: the
// sensors used here (IR modules, HC-SR04 ECHO through a divider) drive their
// lines actively, so no bias is assumed.
enum class Bias { Unchanged, Disabled, PullUp, PullDown };

const char* toString(Level level) noexcept;

class GpioError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

// The line is already owned by someone else (another process, or another
// role in this process).
class GpioBusyError : public GpioError {
public:
    using GpioError::GpioError;
};

class IGpioBackend {
public:
    virtual ~IGpioBackend() = default;

    virtual std::string name() const = 0;

    // Claim `line` as an output that is driven to `initial` from the moment
    // it is claimed (never left floating or briefly HIGH).
    virtual void claimOutput(unsigned line, Level initial, const std::string& consumer) = 0;

    // Claim `line` as an input.
    virtual void claimInput(unsigned line, Bias bias, const std::string& consumer) = 0;

    virtual void write(unsigned line, Level level) = 0;
    virtual Level read(unsigned line) = 0;

    // Give the line back. Must be safe to call for any claimed line.
    virtual void release(unsigned line) = 0;
};

}  // namespace payirbot
