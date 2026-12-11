#include "payirbot/PinMap.h"

#include <set>
#include <stdexcept>

namespace payirbot {

namespace {

struct HeaderPin {
    unsigned bcm;
    unsigned physical;
};

// Raspberry Pi 4 40-pin header: BCM GPIO -> physical pin.
constexpr std::array<HeaderPin, 28> kHeader{{
    {2, 3},   {3, 5},   {4, 7},   {14, 8},  {15, 10}, {17, 11}, {18, 12},
    {27, 13}, {22, 15}, {23, 16}, {24, 18}, {10, 19}, {9, 21},  {25, 22},
    {11, 23}, {8, 24},  {7, 26},  {0, 27},  {1, 28},  {5, 29},  {6, 31},
    {12, 32}, {13, 33}, {19, 35}, {16, 36}, {26, 37}, {20, 38}, {21, 40},
}};

}  // namespace

const PinAssignment& pinFor(PinRole role) {
    for (const auto& pin : kPinMap) {
        if (pin.role == role) {
            return pin;
        }
    }
    throw std::logic_error("PinRole missing from kPinMap");
}

std::optional<unsigned> physicalPinForBcm(unsigned bcm) {
    for (const auto& header : kHeader) {
        if (header.bcm == bcm) {
            return header.physical;
        }
    }
    return std::nullopt;
}

std::vector<std::string> validatePinMap() {
    std::vector<std::string> problems;
    std::set<unsigned> bcmSeen;
    std::set<unsigned> physicalSeen;
    std::set<PinRole> rolesSeen;
    const std::set<unsigned> reserved(kReservedBcm.begin(), kReservedBcm.end());

    for (const auto& pin : kPinMap) {
        const std::string label = pin.name;
        if (!rolesSeen.insert(pin.role).second) {
            problems.push_back(label + ": role assigned twice");
        }
        if (!bcmSeen.insert(pin.bcm).second) {
            problems.push_back(label + ": BCM " + std::to_string(pin.bcm) + " used twice");
        }
        if (!physicalSeen.insert(pin.physical).second) {
            problems.push_back(label + ": physical pin " + std::to_string(pin.physical) + " used twice");
        }
        if (reserved.count(pin.bcm) != 0) {
            problems.push_back(label + ": BCM " + std::to_string(pin.bcm) + " is reserved");
        }
        const auto expected = physicalPinForBcm(pin.bcm);
        if (!expected) {
            problems.push_back(label + ": BCM " + std::to_string(pin.bcm) + " is not on the 40-pin header");
        } else if (*expected != pin.physical) {
            problems.push_back(label + ": BCM " + std::to_string(pin.bcm) + " is physical pin " +
                               std::to_string(*expected) + ", not " + std::to_string(pin.physical));
        }
    }
    return problems;
}

}  // namespace payirbot
