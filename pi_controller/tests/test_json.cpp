#include "TestHarness.h"

#include "payirbot/Json.h"

#include <limits>
#include <string>

using payirbot::Json;
using payirbot::JsonError;

TEST_CASE("json: parses objects, arrays, numbers, literals and keeps key order") {
    const Json j = Json::parse(R"( {"b": 1, "a": [true, false, null, -2.5e2, 0], "s": "x"} )");
    CHECK(j.isObject());
    CHECK(j.asObject().size() == 3);
    CHECK(j.asObject()[0].first == "b");
    CHECK(j.at("b").asNumber() == 1.0);
    const Json::Array& a = j.at("a").asArray();
    CHECK(a.size() == 5);
    CHECK(a.size() > 0 && a[0].asBool());
    CHECK(a.size() > 2 && a[2].isNull());
    CHECK(a.size() > 3 && a[3].asNumber() == -250.0);
    CHECK(j.at("s").asString() == "x");
    CHECK(j.find("missing") == nullptr);
    CHECK_THROWS_AS(j.at("missing"), JsonError);
    CHECK_THROWS_AS(j.at("b").asString(), JsonError);
}

TEST_CASE("json: string escapes and unicode round-trip") {
    const Json j = Json::parse(R"("q\" b\\ s\/ n\n t\t u\u00e9 \ud83d\ude00")");
    CHECK(j.asString() == "q\" b\\ s/ n\n t\t u\xC3\xA9 \xF0\x9F\x98\x80");
    const Json back = Json::parse(j.dump());
    CHECK(back == j);
    CHECK(Json(std::string("\x01")).dump() == "\"\\u0001\"");
}

TEST_CASE("json: dump formats integers without decimals and non-finite as null") {
    CHECK(Json(42).dump() == "42");
    CHECK(Json(-7.0).dump() == "-7");
    CHECK(Json(0.25).dump() == "0.25");
    CHECK(Json(std::numeric_limits<double>::quiet_NaN()).dump() == "null");
    CHECK(Json(std::numeric_limits<double>::infinity()).dump() == "null");
    CHECK(Json::object({{"a", 1}, {"b", Json::array({true, nullptr})}}).dump() == R"({"a":1,"b":[true,null]})");
}

TEST_CASE("json: rejects malformed documents") {
    for (const char* bad : {"", "   ", "{", "}", "[1,]", "{\"a\":1,}", "{'a':1}", "{\"a\" 1}", "01", "1.", ".5",
                            "-", "1e", "+1", "tru", "nul", "\"unterminated", "\"bad \\x escape\"",
                            "\"ctrl \x01 char\"", "\"\\ud83d\"", "\"\\ude00\"", "\"\\u12G4\"", "{} extra",
                            "[1 2]", "NaN", "Infinity", "1e999", "{\"a\":1,\"a\":2}"}) {
        CHECK_THROWS_AS(Json::parse(bad), JsonError);
    }
}

TEST_CASE("json: nesting depth is limited") {
    std::string deep;
    for (int i = 0; i < 40; ++i) {
        deep += "[";
    }
    for (int i = 0; i < 40; ++i) {
        deep += "]";
    }
    CHECK_THROWS_AS(Json::parse(deep), JsonError);
    CHECK_NOTHROW(Json::parse("[[[[1]]]]"));
}

TEST_CASE("json: set replaces existing keys and refuses non-objects") {
    Json j = Json::object({{"a", 1}});
    j.set("a", 2);
    j.set("b", "x");
    CHECK(j.asObject().size() == 2);
    CHECK(j.at("a").asNumber() == 2.0);
    Json n(5);
    CHECK_THROWS_AS(n.set("a", 1), JsonError);
}
