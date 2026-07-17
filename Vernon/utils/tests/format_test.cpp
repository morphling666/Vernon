// Format module tests — generated from specs/format/ (functionality, modularity, metadata).
// Exercises: pre/post conditions, format string semantics, supported types, error cases A–D,
// format_to, format_to_n, literal braces, specifiers, stream path, and invariants.

#include "utils/format.hpp"
#include <gtest/gtest.h>
#include <sstream>

namespace vernon {
namespace utils {

// -----------------------------------------------------------------------------
// Pre/Post — format with no args (Case 1)
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, Case1_NoArgs_ReturnsLiteral) {
    EXPECT_EQ(format("hello"), "hello");
    std::ostringstream out_stream;
    EXPECT_TRUE(format(out_stream, "hello").is_ok());
    EXPECT_EQ(out_stream.str(), "hello");
}

TEST(FormatSpecTest, Case1_NoArgs_WithLiteralBraces) {
    EXPECT_EQ(format("a{{b}}c"), "a{b}c");
    std::ostringstream out_stream;
    EXPECT_TRUE(format(out_stream, "{{}}").is_ok());
    EXPECT_EQ(out_stream.str(), "{}");
}

// -----------------------------------------------------------------------------
// Pre/Post — format with args; replacement fields in order and by index
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, Post_FormatWithArgs_InOrder) {
    EXPECT_EQ(format("{}", 42), "42");
    EXPECT_EQ(format("{} {}", 1, 2), "1 2");
    EXPECT_EQ(format("lights[{}].type", 3), "lights[3].type");
}

TEST(FormatSpecTest, Post_FormatWithArgs_Positional) {
    EXPECT_EQ(format("{0}", 10), "10");
    EXPECT_EQ(format("{1}-{0}-{1}", 10, 20), "20-10-20");
    EXPECT_EQ(format("{0}{0}", "ab"), "abab");
}

// -----------------------------------------------------------------------------
// Invariant — left-to-right; replacement fields filled in order or by index
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, Invariant_LeftToRightAutoIndex) { EXPECT_EQ(format("{}-{}-{}", 1, 2, 3), "1-2-3"); }

TEST(FormatSpecTest, Invariant_ExplicitIndexOrder) { EXPECT_EQ(format("{2}{1}{0}", 10, 20, 30), "302010"); }

// -----------------------------------------------------------------------------
// Format string semantics — literal braces
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, LiteralBraces_DoubleOpenClose) {
    EXPECT_EQ(format("{{"), "{");
    EXPECT_EQ(format("}}"), "}");
    EXPECT_EQ(format("{{}} = {}", "x"), "{} = x");
}

// -----------------------------------------------------------------------------
// Format specifiers — width, precision, alignment, type
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, Specifier_IntegerDecimal) {
    EXPECT_EQ(format("{:d}", 42), "42");
    EXPECT_EQ(format("{:d}", -1), "-1");
}

TEST(FormatSpecTest, Specifier_IntegerHex) {
    EXPECT_EQ(format("{:x}", 255), "ff");
    EXPECT_EQ(format("{:X}", 255), "FF");
}

TEST(FormatSpecTest, Specifier_IntegerOctal) { EXPECT_EQ(format("{:o}", 8), "10"); }

TEST(FormatSpecTest, Specifier_FloatPrecision) {
    EXPECT_EQ(format("{:.2f}", 3.14159), "3.14");
    EXPECT_EQ(format("{:.0f}", 3.9), "4");
}

TEST(FormatSpecTest, Specifier_FloatScientific) {
    constexpr double thousand = 1000.0;
    std::string exp_str = format("{:e}", thousand);
    EXPECT_TRUE(exp_str.find('e') != std::string::npos || exp_str.find('E') != std::string::npos);
}

TEST(FormatSpecTest, Specifier_Width) {
    EXPECT_EQ(format("{:5}", 1), "    1");
    EXPECT_EQ(format("{:2}", 99), "99");
}

TEST(FormatSpecTest, Specifier_Alignment) {
    EXPECT_EQ(format("{:<5}", 1), "1    ");
    EXPECT_EQ(format("{:>5}", 1), "    1");
    EXPECT_EQ(format("{:^5}", 1), "  1  ");
}

TEST(FormatSpecTest, Specifier_String) {
    EXPECT_EQ(format("{:s}", std::string("hi")), "hi");
    EXPECT_EQ(format("{:s}", "world"), "world");
}

TEST(FormatSpecTest, Specifier_Char) {
    EXPECT_EQ(format("{:c}", 'A'), "A");
    EXPECT_EQ(format("{}", 'x'), "x");
}

TEST(FormatSpecTest, Specifier_Pointer) {
    int val = 0;
    std::string out_str = format("{:p}", &val);
    EXPECT_TRUE(out_str.find('x') != std::string::npos || out_str.find('0') != std::string::npos);
}

// -----------------------------------------------------------------------------
// Supported types (int, float, string, char, pointer)
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, SupportedType_Int) {
    EXPECT_EQ(format("{}", 42), "42");
    EXPECT_EQ(format("{}", -42), "-42");
}

TEST(FormatSpecTest, SupportedType_Unsigned) {
    EXPECT_EQ(format("{}", 42u), "42");
    EXPECT_EQ(format("{:x}", 255u), "ff");
}

TEST(FormatSpecTest, SupportedType_Float) {
    EXPECT_EQ(format("{}", 1.5f), "1.500000");
    EXPECT_EQ(format("{:.1f}", 1.5), "1.5");
}

TEST(FormatSpecTest, SupportedType_String) {
    EXPECT_EQ(format("{}", std::string("hello")), "hello");
    EXPECT_EQ(format("{}", "world"), "world");
}

TEST(FormatSpecTest, SupportedType_Char) { EXPECT_EQ(format("{}", 'c'), "c"); }

TEST(FormatSpecTest, SupportedType_Pointer) {
    char chr = '\0';
    // Use {:p} to format as pointer; "{}" with char* is treated as C-string (per C++20-like semantics)
    std::string out = format("{:p}", &chr);
    EXPECT_FALSE(out.empty());
}

// -----------------------------------------------------------------------------
// format_to
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, FormatTo_BackInserter) {
    std::string buf;
    auto out_it = format_to(std::back_inserter(buf), "{} {}", 1, 2).unwrap();
    EXPECT_EQ(buf, "1 2");
    buf.clear();
    constexpr std::size_t buf_size = 4;
    constexpr int twelve = 12;
    buf.resize(buf_size);
    auto out_it2 = format_to(buf.begin(), "ab{}", twelve).unwrap();
    EXPECT_EQ(buf, "ab12");
    (void)out_it;
    (void)out_it2;
}

TEST(FormatSpecTest, FormatTo_ReturnsPastLastWritten) {
    constexpr std::size_t buf_size = 32;
    std::string buf;
    buf.resize(buf_size);
    auto res = format_to(buf.begin(), "hello").unwrap();
    EXPECT_EQ(std::distance(buf.begin(), res), 5);
}

// -----------------------------------------------------------------------------
// format_to_n
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, FormatToN_FullOutput) {
    constexpr std::size_t buf_size = 64;
    constexpr int forty_two = 42;
    std::string buf(buf_size, '\0');
    auto result = format_to_n(buf.begin(), buf_size, "{}", forty_two).unwrap();
    EXPECT_EQ(result.written, 2u);
    EXPECT_EQ(result.total_size, 2u);
    EXPECT_EQ(std::string(buf.data(), result.written), "42");
}

TEST(FormatSpecTest, FormatToN_Truncation) {
    constexpr std::size_t buf_size = 64;
    constexpr std::size_t max_write = 2;
    std::string buf(buf_size, '\0');
    auto result = format_to_n(buf.begin(), max_write, "hello").unwrap();
    EXPECT_EQ(result.written, 2u);
    EXPECT_EQ(result.total_size, 5u);
    EXPECT_EQ(std::string(buf.data(), max_write), "he");
}

// -----------------------------------------------------------------------------
// Stream path — format(os, fmt, args) produces correct output (single-buffer then write)
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, StreamPath_SingleWriteResult) {
    std::ostringstream out_stream;
    EXPECT_TRUE(format(out_stream, "a={} b={}", 1, 2).is_ok());
    EXPECT_EQ(out_stream.str(), "a=1 b=2");
}

TEST(FormatSpecTest, StreamPath_NoArgs) {
    std::ostringstream out_stream;
    EXPECT_TRUE(format(out_stream, "no placeholders").is_ok());
    EXPECT_EQ(out_stream.str(), "no placeholders");
}

TEST(FormatSpecTest, StreamPath_OutputFailureReturnsErr) {
    std::ostringstream out_stream;
    out_stream.setstate(std::ios::badbit);
    auto result = format(out_stream, "hello");
    ASSERT_TRUE(result.is_err());
    EXPECT_EQ(result.unwrap_err().code, FormatErrorCode::OutputFailure);
}

// -----------------------------------------------------------------------------
// Error Case A: More replacement fields than arguments
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, ErrorCaseA_MoreFieldsThanArgs_ReturnsErr) {
    EXPECT_EQ(try_format("{} {}", 1).unwrap_err().code, FormatErrorCode::ArgumentMismatch);
    EXPECT_EQ(try_format("{}{}{}", 1, 2).unwrap_err().code, FormatErrorCode::ArgumentMismatch);
}

// -----------------------------------------------------------------------------
// Error Case B: Argument type not formattable for specifier (e.g. pointer with :s)
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, ErrorCaseB_InvalidSpecifierForPointer_ReturnsErr) {
    int val = 0;
    EXPECT_EQ(try_format("{:s}", &val).unwrap_err().code, FormatErrorCode::InvalidTypeSpecifier);
    EXPECT_EQ(try_format("{:d}", &val).unwrap_err().code, FormatErrorCode::InvalidTypeSpecifier);
}

// -----------------------------------------------------------------------------
// Error Case C: Invalid format specifier syntax
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, ErrorCaseC_MissingCloseBrace_ReturnsErr) {
    auto first = try_format("{").unwrap_err();
    EXPECT_EQ(first.code, FormatErrorCode::MissingClosingBrace);
    ASSERT_TRUE(first.position);
    EXPECT_EQ(first.position.unwrap(), 0u);
    EXPECT_EQ(try_format("{} x {").unwrap_err().code, FormatErrorCode::MissingClosingBrace);
}

TEST(FormatSpecTest, ErrorCaseC_StrayCloseBrace_ReturnsErr) {
    EXPECT_EQ(try_format("}").unwrap_err().code, FormatErrorCode::StrayClosingBrace);
    auto second = try_format("x}").unwrap_err();
    EXPECT_EQ(second.code, FormatErrorCode::StrayClosingBrace);
    ASSERT_TRUE(second.position);
    EXPECT_EQ(second.position.unwrap(), 1u);
}

// -----------------------------------------------------------------------------
// Error Case D: Invalid positional index
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, ErrorCaseD_IndexOutOfRange_ReturnsErr) {
    EXPECT_EQ(try_format("{1}", 10).unwrap_err().code, FormatErrorCode::ArgumentIndexOutOfRange);
    EXPECT_EQ(try_format("{2}", 1, 2).unwrap_err().code, FormatErrorCode::ArgumentIndexOutOfRange);
    EXPECT_EQ(try_format("{0}{2}", 1, 2).unwrap_err().code, FormatErrorCode::ArgumentIndexOutOfRange);
}

TEST(FormatSpecTest, MixedIndexing_ReturnsErr) {
    auto error = try_format("{} {1}", 10, 20).unwrap_err();
    EXPECT_EQ(error.code, FormatErrorCode::MixedIndexing);
    ASSERT_TRUE(error.position);
    EXPECT_EQ(error.position.unwrap(), 3u);
}

TEST(FormatSpecTest, UnknownSpecifier_ReturnsErr) {
    EXPECT_EQ(try_format("{:q}", 1).unwrap_err().code, FormatErrorCode::InvalidTypeSpecifier);
    EXPECT_EQ(try_format("{:f}", 1).unwrap_err().code, FormatErrorCode::InvalidTypeSpecifier);
}

TEST(FormatSpecTest, NumericOverflow_ReturnsErr) {
    EXPECT_EQ(try_format("{999999999999999999999}", 1).unwrap_err().code, FormatErrorCode::NumericOverflow);
    EXPECT_EQ(try_format("{:999999999999999999999}", 1).unwrap_err().code, FormatErrorCode::NumericOverflow);
    EXPECT_EQ(try_format("{:.999999999999999999999f}", 1.0).unwrap_err().code, FormatErrorCode::NumericOverflow);
}

TEST(FormatSpecTest, FixedBufferTruncationDoesNotOverread) {
    auto result = try_format("{:.999f}", 1.0);
    ASSERT_TRUE(result.is_err());
    EXPECT_EQ(result.unwrap_err().code, FormatErrorCode::ValueFormattingFailed);
}

// -----------------------------------------------------------------------------
// No-args format with replacement field throws
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, NoArgsWithReplacementField_ReturnsErr) {
    EXPECT_EQ(try_format("{}").unwrap_err().code, FormatErrorCode::ArgumentMismatch);
    EXPECT_EQ(try_format("x{}y").unwrap_err().code, FormatErrorCode::ArgumentMismatch);
}

// -----------------------------------------------------------------------------
// print / println (output to cout)
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, Print_FormatsToCout) {
    std::streambuf *orig = std::cout.rdbuf();
    std::ostringstream capture;
    std::cout.rdbuf(capture.rdbuf());
    constexpr int seven = 7;
    print("{}", seven);
    std::cout.rdbuf(orig);
    EXPECT_EQ(capture.str(), "7");
}

TEST(FormatSpecTest, Println_FormatsToCoutWithNewline) {
    std::streambuf *orig = std::cout.rdbuf();
    std::ostringstream capture;
    std::cout.rdbuf(capture.rdbuf());
    constexpr int eight = 8;
    println("{}", eight);
    std::cout.rdbuf(orig);
    EXPECT_EQ(capture.str(), "8\n");
}

TEST(FormatSpecTest, PrintFallbackDoesNotThrow) {
    std::streambuf *orig = std::cout.rdbuf();
    std::ostringstream capture;
    std::cout.rdbuf(capture.rdbuf());
    EXPECT_NO_THROW(println("{", 1));
    std::cout.rdbuf(orig);
    EXPECT_EQ(capture.str(), "[format error] {\n");
}

// -----------------------------------------------------------------------------
// Panic — terminates process (invariant: no return)
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, Panic_Aborts) { EXPECT_DEATH(panic("die"), ".*"); }

TEST(FormatSpecTest, Panic_WithArgs_FormatsThenAborts) { EXPECT_DEATH(panic("x={}", 42), ".*x=42.*"); }

TEST(FormatSpecTest, Panic_MalformedFormatFallsBackAndAborts) { EXPECT_DEATH(panic("x={", 42), ".*x=\\{.*"); }

TEST(FormatSpecTest, TrustedFormatWrapper_MalformedFormatAborts) { EXPECT_DEATH((void)format("x={", 42), ".*x=\\{.*"); }

// -----------------------------------------------------------------------------
// format_to_n_result type
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, FormatToNResult_Structure) {
    constexpr std::size_t buf_size = 16;
    std::string buf(buf_size, '\0');
    auto result = format_to_n(buf.begin(), buf_size, "hi").unwrap();
    EXPECT_EQ(result.written, 2u);
    EXPECT_EQ(result.total_size, 2u);
    EXPECT_EQ(std::string(buf.data(), result.written), "hi");
}

// -----------------------------------------------------------------------------
// Backward compatibility: {} in order (existing call sites)
// -----------------------------------------------------------------------------
TEST(FormatSpecTest, BackwardCompat_EmptyPlaceholdersInOrder) {
    EXPECT_EQ(format("{},{},{}", 0, 2, 3), "0,2,3");
    EXPECT_EQ(format("{}{}{}", 3, 4, 5), "345");
}

} // namespace utils
} // namespace vernon
