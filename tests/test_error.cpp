// error.hpp: Result<T> and make_error.

#include <bytee/anim/error.hpp>

#include <doctest/doctest.h>

namespace anim = bytee::anim;

namespace {

anim::Result<int> parse_positive(int value) {
    if (value <= 0) {
        return anim::make_error(anim::ErrorCode::InvalidArgument, "{} is not positive", value);
    }
    return value;
}

} // namespace

TEST_CASE("Result carries either a value or a formatted error") {
    const anim::Result<int> good = parse_positive(3);
    REQUIRE(good.has_value());
    CHECK(*good == 3);

    const anim::Result<int> bad = parse_positive(-2);
    REQUIRE_FALSE(bad.has_value());
    CHECK(bad.error().code == anim::ErrorCode::InvalidArgument);
    CHECK(bad.error().message == "-2 is not positive");
}

TEST_CASE("Error codes have readable names") {
    CHECK(anim::to_string(anim::ErrorCode::InvalidArgument) == "invalid argument");
    CHECK(anim::to_string(anim::ErrorCode::InvalidData) == "invalid data");
    CHECK(anim::to_string(anim::ErrorCode::Io) == "i/o error");
    CHECK(anim::to_string(anim::ErrorCode::CapacityExceeded) == "capacity exceeded");
}
