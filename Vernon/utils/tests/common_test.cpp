#include "utils/common.hpp"
#include "utils/format.hpp"
#include "utils/numeric.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"
#include <gtest/gtest.h>
#include <iostream>
#include <memory>
#include <sstream>

using namespace vernon;

template <typename T> using BorrowMut = std::reference_wrapper<T>;
template <typename T> using Borrow = std::reference_wrapper<const T>;

class A {
public:
    A() = default;
    A(int v) : val(v) {}
    [[nodiscard]] Result<int, std::string> divide(int v) const {
        if (!val.has_value()) {
            return Err<std::string>("value hasn't been inited");
        }
        if (v == 0) {
            return Err<std::string>("divide by zero");
        }
        return Ok(val.unwrap() / v);
    }
    [[nodiscard]] Option<int> value() const { return val; }
    void setValue(int value) { val = value; }
    friend std::ostream &operator<<(std::ostream &o, const A &a) {
        if (a.val.has_value()) {
            o << a.val.unwrap();
        } else {
            o << "value hasn't been inited";
        }
        o << std::endl;
        return o;
    }
    Option<int> val;
};

TEST(StringUtilsTest, FormatAndPrint) {
    std::string str = "  kk   jj  s  w  ";
    std::vector<ConstView<std::string>> res = split<std::string>(str, "jj");
    EXPECT_EQ(res.size(), 2);
    EXPECT_EQ(res[0].toValue(), "  kk   ");
    EXPECT_EQ(res[1].toValue(), "  s  w  ");

    std::string number = "  0.1   0.2  0.3  ";
    std::vector<ConstView<std::string>> pos = split<std::string>(number, " ");
    EXPECT_EQ(pos.size(), 3);
    EXPECT_EQ(pos[0].toValue(), "0.1");
    EXPECT_EQ(pos[1].toValue(), "0.2");
    EXPECT_EQ(pos[2].toValue(), "0.3");

    std::cout << utils::format("{},{},{}", 0, 2, 3) << std::endl;
    utils::print("{}{}{}\n", 3, 4, A());
}

TEST(OptionTest, OptionCheck) {
    A a;
    EXPECT_EQ(a.value().has_value(), false);
    Option<int> default_val = a.value().or_else([&]() { return Option<int>(20); });
    EXPECT_EQ(default_val.unwrap(), 20);
    a.setValue(10);
    Option<int> half_val = a.value().and_then([&](int v) { return Option<int>(v / 2); });
    int val = a.value().expect("no value in a");
    EXPECT_EQ(half_val.value(), 5);
    EXPECT_EQ(val, 10);
}

TEST(ResultTest, ResultCheck) {
    A a(10);
    EXPECT_EQ(a.divide(5).unwrap(), 2);
    EXPECT_EQ(a.divide(0).is_err(), true);
}

TEST(CommonTest, Subsets) {
    std::vector<int> items = {1, 2, 3, 4, 5};

    auto all = utils::subsets(items.begin(), items.end(), false); // false = skip empty subset
    int elem_size = items.size();
    EXPECT_EQ(all.size(), (1UL << elem_size) - 1);
    all = utils::subsets(items.begin(), items.end());
    EXPECT_EQ(all.size(), (1UL << elem_size));
}

TEST(UUIDTest, V4Generator) {
    int num = 1000000;
    std::unordered_set<std::string> uuids;
    for (int i = 0; i < num; ++i) {
        uuids.insert(generateUUIDv4());
    }
    EXPECT_EQ(uuids.size(), num);
}

// --- IDManager ---
TEST(IDManagerTest, AllocateDeallocateNoReuseUntilDeallocate) {
    IDManager mgr;
    int a = mgr.allocateID();
    int b = mgr.allocateID();
    EXPECT_NE(a, b);
    EXPECT_EQ(mgr.usedIds().count(a), 1u);
    EXPECT_EQ(mgr.usedIds().count(b), 1u);
    mgr.deallocateID(a);
    EXPECT_EQ(mgr.usedIds().count(a), 0u);
    int c = mgr.allocateID();
    EXPECT_EQ(c, a);
    mgr.clear();
    EXPECT_TRUE(mgr.usedIds().empty());
}

TEST(IDManagerTest, AllocateIDExplicit) {
    IDManager mgr;
    mgr.allocateID(42);
    EXPECT_EQ(mgr.usedIds().count(42), 1u);
    int x = mgr.allocateID();
    EXPECT_NE(x, 42);
}

// --- View / split ---
TEST(ViewTest, ViewSizeAndToValue) {
    std::string s = "hello";
    ConstView<std::string> v(s.begin(), s.end());
    EXPECT_EQ(v.size(), 5u);
    EXPECT_EQ(v.toValue(), "hello");
}

TEST(ViewTest, ViewMutableIndex) {
    std::vector<char> s = {'h', 'e', 'l', 'l', 'o'};
    View<std::vector<char>> w(s.begin(), s.end());
    EXPECT_EQ(w.size(), 5u);
    EXPECT_EQ(w[0], 'h');
    EXPECT_EQ(w[4], 'o');
}

TEST(ViewTest, SplitEmptyDelim) {
    std::string s = "ab";
    std::string delim = "";
    auto parts = split(s, delim);
    EXPECT_GE(parts.size(), 1u);
}

// --- format (spec: functionality.md — C++20 format string semantics) ---
TEST(FormatTest, FormatNoPlaceholders) {
    std::string r = utils::format("hello");
    EXPECT_EQ(r, "hello");
}

TEST(FormatTest, FormatOneArg) {
    std::string r = utils::format("x={}", 42);
    EXPECT_EQ(r, "x=42");
}

TEST(FormatTest, FormatMultipleArgs) {
    std::string r = utils::format("{}-{}-{}", 1, 2, 3);
    EXPECT_EQ(r, "1-2-3");
}

TEST(FormatTest, FormatPositionalArgs) {
    std::string r = utils::format("{1}-{0}-{1}", 10, 20);
    EXPECT_EQ(r, "20-10-20");
}

TEST(FormatTest, FormatSpecifiers) {
    EXPECT_EQ(utils::format("{:d}", 42), "42");
    EXPECT_EQ(utils::format("{:.2f}", 3.14159), "3.14");
    EXPECT_EQ(utils::format("{:x}", 255), "ff");
}

TEST(FormatTest, FormatLiteralBraces) {
    std::string r = utils::format("{{}} = {}", "empty");
    EXPECT_EQ(r, "{} = empty");
}

TEST(FormatTest, FormatToOstream) {
    std::ostringstream os;
    EXPECT_TRUE(utils::format(os, "a={} b={}", 1, 2).is_ok());
    EXPECT_EQ(os.str(), "a=1 b=2");
}

TEST(FormatTest, FormatToOstreamNoArgs) {
    std::ostringstream os;
    EXPECT_TRUE(utils::format(os, "hello").is_ok());
    EXPECT_EQ(os.str(), "hello");
}

// --- Option (extra) ---
TEST(OptionTest, MapNone) {
    Option<int> n = std::nullopt;
    Option<int> m = n.map([](int x) { return x + 1; });
    EXPECT_FALSE(m.has_value());
}

TEST(OptionTest, ExpectWithValue) {
    Option<int> some = 7;
    EXPECT_EQ(some.expect("no value"), 7);
}

TEST(OptionTest, MoveOnlyValueUsesRvalueOverload) {
    Option<std::unique_ptr<int>> some = std::make_unique<int>(7);
    Option<int> mapped = std::move(some).map([](std::unique_ptr<int> value) { return *value; });

    ASSERT_TRUE(mapped);
    EXPECT_EQ(mapped.unwrap(), 7);
}

TEST(OptionTest, AndThenRequiresOptionReturn) {
    Option<int> some = 8;
    Option<std::string> chained = some.and_then([](int value) { return Option<std::string>(std::to_string(value)); });

    ASSERT_TRUE(chained);
    EXPECT_EQ(chained.unwrap(), "8");
}

// --- Result and_then / or_else ---
TEST(ResultTest, AndThenPropagatesErr) {
    Result<int, std::string> err = Err<std::string>("fail");
    Result<float, std::string> chained =
        err.and_then([](int x) -> Result<float, std::string> { return Ok<float>(x * 0.5f); });
    EXPECT_TRUE(chained.is_err());
}

TEST(ResultTest, OrElsePropagatesOk) {
    Result<int, std::string> ok = Ok<int>(10);
    Result<int, std::string> chained =
        ok.or_else([](const std::string &) -> Result<int, std::string> { return Err<std::string>("other"); });
    EXPECT_TRUE(chained.is_ok());
    EXPECT_EQ(chained.unwrap(), 10);
}

TEST(ResultTest, OrElseCalledOnErr) {
    Result<int, std::string> err = Err<std::string>("x");
    Result<int, std::string> recovered =
        err.or_else([](const std::string &) -> Result<int, std::string> { return Ok<int>(42); });
    EXPECT_TRUE(recovered.is_ok());
    EXPECT_EQ(recovered.unwrap(), 42);
}

TEST(ResultTest, MapRustAlign) {
    Result<int, std::string> ok = Ok<int>(3);
    Result<float, std::string> mapped = ok.map([](int x) { return x * 0.5f; });
    EXPECT_TRUE(mapped.is_ok());
    EXPECT_FLOAT_EQ(mapped.unwrap(), 1.5f);
    Result<int, std::string> err = Err<std::string>("fail");
    Result<float, std::string> errMapped = err.map([](int) { return 0.0F; });
    EXPECT_TRUE(errMapped.is_err());
}

TEST(ResultTest, MapErrRustAlign) {
    Result<int, int> err = Err<int>(10);
    Result<int, std::string> mapped = err.map_err([](int e) { return "err:" + std::to_string(e); });
    EXPECT_TRUE(mapped.is_err());
    EXPECT_EQ(mapped.unwrap_err(), "err:10");
}

TEST(ResultTest, UnwrapErrAndOkErr) {
    Result<int, std::string> e = Err<std::string>("oops");
    EXPECT_EQ(e.unwrap_err(), "oops");
    EXPECT_FALSE(e.ok().has_value());
    EXPECT_TRUE(e.err().has_value());
    EXPECT_EQ(e.err().unwrap(), "oops");
    Result<int, std::string> o = Ok<int>(7);
    EXPECT_TRUE(o.ok().has_value());
    EXPECT_EQ(o.ok().unwrap(), 7);
    EXPECT_FALSE(o.err().has_value());
}

TEST(ResultTest, MoveOnlyValueUsesRvalueOverload) {
    Result<std::unique_ptr<int>, std::string> result = Ok(std::make_unique<int>(9));
    Result<int, std::string> mapped = std::move(result).map([](std::unique_ptr<int> value) { return *value; });

    ASSERT_TRUE(mapped);
    EXPECT_EQ(mapped.unwrap(), 9);
}

TEST(ResultTest, OrElseCanChangeErrorType) {
    Result<int, std::string> result = Err<std::string>("invalid");
    Result<int, int> mapped = result.or_else(
        [](const std::string &error) -> Result<int, int> { return Err<int>(static_cast<int>(error.size())); });

    ASSERT_TRUE(mapped.is_err());
    EXPECT_EQ(mapped.unwrap_err(), 7);
}

TEST(ResultTest, ReferenceWrapperMakesBorrowingExplicit) {
    int value = 3;
    ResultRef<int, std::string> result = Ok(std::ref(value));
    result.unwrap().get() = 5;

    EXPECT_EQ(value, 5);
}
