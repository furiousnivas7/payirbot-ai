#include "TestHarness.h"

#include "payirbot/LineFollower.h"

#include <cmath>
#include <limits>

using namespace payirbot;

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

bool near(double a, double b) {
    return std::fabs(a - b) < 1e-9;
}

LineFollowResult run(std::uint8_t mask, LineFollowerConfig config = {}) {
    LineFollower follower(config);
    return follower.update(lineReadingFromMask(mask));
}

void checkStopped(const LineFollowResult& result) {
    CHECK(result.leftSpeed == 0.0);
    CHECK(result.rightSpeed == 0.0);
    CHECK(!result.searching);
}

bool sameResult(const LineFollowResult& a, const LineFollowResult& b) {
    return a.status == b.status && a.ambiguity == b.ambiguity && a.position == b.position &&
           a.error == b.error && a.correction == b.correction && a.leftSpeed == b.leftSpeed &&
           a.rightSpeed == b.rightSpeed && a.searching == b.searching &&
           a.activeCount == b.activeCount && a.pattern == b.pattern &&
           a.consecutiveLost == b.consecutiveLost;
}

}  // namespace

// ── Single sensors and common patterns ───────────────────────────────────

TEST_CASE("line follower: each single sensor gives its weight as the position") {
    const double expected[5] = {-2.0, -1.0, 0.0, 1.0, 2.0};
    for (unsigned i = 0; i < 5; ++i) {
        const auto result = run(static_cast<std::uint8_t>(1u << (4 - i)));
        CHECK(result.status == LineStatus::Detected);
        CHECK(result.activeCount == 1u);
        CHECK(near(result.position, expected[i]));
        CHECK(near(result.error, expected[i]));
    }
}

TEST_CASE("line follower: centred line drives both tracks at base speed") {
    const auto result = run(0b00100);
    CHECK(result.status == LineStatus::Detected);
    CHECK(near(result.error, 0.0));
    CHECK(near(result.leftSpeed, 0.25));
    CHECK(near(result.rightSpeed, 0.25));

    const auto wide = run(0b01110);   // wide line, still centred
    CHECK(wide.status == LineStatus::Detected);
    CHECK(near(wide.error, 0.0));
}

TEST_CASE("line follower: line to the right steers right (left track faster)") {
    const auto result = run(0b00010);   // error +1
    CHECK(near(result.error, 1.0));
    CHECK(near(result.correction, 0.10));
    CHECK(near(result.leftSpeed, 0.35));
    CHECK(near(result.rightSpeed, 0.15));
}

TEST_CASE("line follower: line to the left steers left (right track faster)") {
    const auto result = run(0b01000);   // error -1
    CHECK(near(result.error, -1.0));
    CHECK(near(result.leftSpeed, 0.15));
    CHECK(near(result.rightSpeed, 0.35));
}

TEST_CASE("line follower: two adjacent sensors give the in-between position") {
    CHECK(near(run(0b00110).position, 0.5));
    CHECK(near(run(0b01100).position, -0.5));
    CHECK(near(run(0b11000).position, -1.5));
    CHECK(near(run(0b00011).position, 1.5));
    CHECK(near(run(0b11100).position, -1.0));   // three on the left
}

TEST_CASE("line follower: corrections are clamped to [0, maxSpeed]") {
    LineFollowerConfig config;
    config.correctionGain = 0.5;
    const auto farRight = run(0b00001, config);   // error +2 -> correction 1.0
    CHECK(near(farRight.leftSpeed, 0.40));        // 0.25 + 1.0 clamped to maxSpeed
    CHECK(farRight.rightSpeed == 0.0);            // 0.25 - 1.0 clamped to 0, never reverse
    const auto farLeft = run(0b10000, config);
    CHECK(farLeft.leftSpeed == 0.0);
    CHECK(near(farLeft.rightSpeed, 0.40));
}

// ── Lost, all-active and ambiguous patterns ──────────────────────────────

TEST_CASE("line follower: all sensors inactive is LOST and requests zero speed") {
    const auto result = run(0b00000);
    CHECK(result.status == LineStatus::Lost);
    CHECK(result.consecutiveLost == 1u);
    checkStopped(result);
}

TEST_CASE("line follower: all sensors active is AMBIGUOUS, not a line, zero speed") {
    const auto result = run(0b11111);
    CHECK(result.status == LineStatus::Ambiguous);
    CHECK(result.ambiguity == AmbiguityReason::AllActive);
    CHECK(result.activeCount == 5u);
    checkStopped(result);
}

TEST_CASE("line follower: split and too-wide patterns are AMBIGUOUS with zero speed") {
    for (const unsigned split : {0b10001u, 0b10100u, 0b01010u, 0b10101u, 0b11011u, 0b00101u}) {
        const auto result = run(static_cast<std::uint8_t>(split));
        CHECK(result.status == LineStatus::Ambiguous);
        CHECK(result.ambiguity == AmbiguityReason::NonContiguous);
        checkStopped(result);
    }
    for (const unsigned wide : {0b11110u, 0b01111u}) {
        const auto result = run(static_cast<std::uint8_t>(wide));
        CHECK(result.status == LineStatus::Ambiguous);
        CHECK(result.ambiguity == AmbiguityReason::TooWide);
        checkStopped(result);
    }
}

TEST_CASE("line follower: maxLineWidth controls what counts as too wide") {
    LineFollowerConfig narrow;
    narrow.maxLineWidth = 2;
    CHECK(run(0b01110, narrow).ambiguity == AmbiguityReason::TooWide);
    CHECK(run(0b01100, narrow).status == LineStatus::Detected);
    LineFollowerConfig wide;
    wide.maxLineWidth = 4;
    CHECK(run(0b11110, wide).status == LineStatus::Detected);
    CHECK(run(0b11111, wide).ambiguity == AmbiguityReason::AllActive);   // never a line
}

// ── Line-lost policy ─────────────────────────────────────────────────────

TEST_CASE("line follower: default line-lost policy is Stop, even after seeing the line") {
    LineFollower follower;
    CHECK(follower.config().lineLostPolicy == LineLostPolicy::Stop);
    (void)follower.update(lineReadingFromMask(0b00001));   // line far right
    for (unsigned i = 1; i <= 3; ++i) {
        const auto result = follower.update(lineReadingFromMask(0));
        checkStopped(result);
        CHECK(result.consecutiveLost == i);
    }
}

TEST_CASE("line follower: search policy pivots toward the last seen side, then gives up") {
    LineFollowerConfig config;
    config.lineLostPolicy = LineLostPolicy::SearchTowardLastSeen;
    config.maxSearchCycles = 2;
    LineFollower follower(config);

    (void)follower.update(lineReadingFromMask(0b00010));   // last seen right
    auto result = follower.update(lineReadingFromMask(0));
    CHECK(result.searching);
    CHECK(near(result.leftSpeed, 0.15));
    CHECK(result.rightSpeed == 0.0);
    result = follower.update(lineReadingFromMask(0));
    CHECK(result.searching);
    result = follower.update(lineReadingFromMask(0));      // beyond maxSearchCycles
    checkStopped(result);

    (void)follower.update(lineReadingFromMask(0b01000));   // found again, now on the left
    result = follower.update(lineReadingFromMask(0));
    CHECK(result.searching);
    CHECK(result.leftSpeed == 0.0);
    CHECK(near(result.rightSpeed, 0.15));
}

TEST_CASE("line follower: search policy does not move without a known side") {
    LineFollowerConfig config;
    config.lineLostPolicy = LineLostPolicy::SearchTowardLastSeen;
    LineFollower never(config);
    checkStopped(never.update(lineReadingFromMask(0)));    // never seen a line

    LineFollower centred(config);
    (void)centred.update(lineReadingFromMask(0b00100));    // last seen dead centre
    checkStopped(centred.update(lineReadingFromMask(0)));

    LineFollower afterReset(config);
    (void)afterReset.update(lineReadingFromMask(0b00001));
    afterReset.reset();
    checkStopped(afterReset.update(lineReadingFromMask(0)));
}

// ── Weights ──────────────────────────────────────────────────────────────

TEST_CASE("line follower: custom weights change the position and correction") {
    LineFollowerConfig config;
    config.weights = {{-4.0, -1.0, 0.0, 1.0, 4.0}};
    CHECK(near(run(0b00001, config).position, 4.0));
    CHECK(near(run(0b00011, config).position, 2.5));
    CHECK(near(run(0b00001, config).correction, 0.40));
}

TEST_CASE("line follower: error is measured from the middle sensor's weight") {
    LineFollowerConfig config;
    config.weights = {{0.0, 1.0, 2.0, 3.0, 4.0}};   // not centred on zero
    const auto centred = run(0b00100, config);
    CHECK(near(centred.position, 2.0));
    CHECK(near(centred.error, 0.0));
    CHECK(near(centred.leftSpeed, centred.rightSpeed));
    CHECK(near(run(0b00001, config).error, 2.0));
}

// ── Configuration validation ─────────────────────────────────────────────

TEST_CASE("line follower: invalid weights are rejected") {
    LineFollowerConfig notIncreasing;
    notIncreasing.weights = {{-2.0, -1.0, 0.0, 0.0, 2.0}};
    LineFollowerConfig reversed;
    reversed.weights = {{2.0, 1.0, 0.0, -1.0, -2.0}};
    LineFollowerConfig nonFinite;
    nonFinite.weights = {{-2.0, -1.0, kNaN, 1.0, 2.0}};
    for (const auto& config : {notIncreasing, reversed, nonFinite}) {
        CHECK_THROWS_AS(LineFollower{config}, LineFollowerConfigError);
    }
}

TEST_CASE("line follower: invalid speed and correction parameters are rejected") {
    const auto bad = [](auto change) {
        LineFollowerConfig config;
        change(config);
        return config;
    };
    const LineFollowerConfig configs[] = {
        bad([](LineFollowerConfig& c) { c.maxSpeed = 0.0; }),
        bad([](LineFollowerConfig& c) { c.maxSpeed = 1.5; }),
        bad([](LineFollowerConfig& c) { c.maxSpeed = kNaN; }),
        bad([](LineFollowerConfig& c) { c.baseSpeed = 0.0; }),
        bad([](LineFollowerConfig& c) { c.baseSpeed = -0.1; }),
        bad([](LineFollowerConfig& c) { c.baseSpeed = 0.5; }),   // above maxSpeed 0.4
        bad([](LineFollowerConfig& c) { c.baseSpeed = kNaN; }),
        bad([](LineFollowerConfig& c) { c.correctionGain = -0.1; }),
        bad([](LineFollowerConfig& c) { c.correctionGain = kNaN; }),
        bad([](LineFollowerConfig& c) { c.searchSpeed = 0.0; }),
        bad([](LineFollowerConfig& c) { c.searchSpeed = 0.9; }),
        bad([](LineFollowerConfig& c) { c.maxSearchCycles = 0; }),
        bad([](LineFollowerConfig& c) { c.maxLineWidth = 0; }),
        bad([](LineFollowerConfig& c) { c.maxLineWidth = 5; }),
    };
    for (const auto& config : configs) {
        CHECK_THROWS_AS(validateLineFollowerConfig(config), LineFollowerConfigError);
    }
    CHECK_NOTHROW(validateLineFollowerConfig(LineFollowerConfig{}));
    LineFollowerConfig zeroGain;
    zeroGain.correctionGain = 0.0;   // allowed: no steering correction
    CHECK_NOTHROW(validateLineFollowerConfig(zeroGain));
}

// ── Determinism and range ────────────────────────────────────────────────

TEST_CASE("line follower: identical readings give identical results") {
    for (unsigned mask = 0; mask < 32; ++mask) {
        const auto pattern = static_cast<std::uint8_t>(mask);
        const auto first = run(pattern);
        const auto second = run(pattern);
        CHECK(sameResult(first, second));
    }
    LineFollower follower;
    const auto a = follower.update(lineReadingFromMask(0b00110));
    const auto b = follower.update(lineReadingFromMask(0b00110));
    CHECK(sameResult(a, b));
}

TEST_CASE("line follower: every pattern gives speeds within [0, maxSpeed]") {
    for (unsigned mask = 0; mask < 32; ++mask) {
        const auto result = run(static_cast<std::uint8_t>(mask));
        CHECK(result.leftSpeed >= 0.0 && result.leftSpeed <= 0.40);
        CHECK(result.rightSpeed >= 0.0 && result.rightSpeed <= 0.40);
        CHECK(std::isfinite(result.leftSpeed) && std::isfinite(result.rightSpeed));
        if (result.status != LineStatus::Detected) {
            checkStopped(result);   // default policy: only a plain line moves the robot
        }
    }
}
