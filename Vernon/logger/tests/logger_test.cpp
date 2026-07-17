// Logger module tests — generated from specs/logger/functionality.md, modularity.md, concurrency.md.
// Covers: level ordering, level filtering, getLogger registry, sink delivery, formatter, macros, no-sink/no-formatter,
// concurrency.

#include "logger/logger.h"
#include <gtest/gtest.h>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using namespace vernon;

// --- Test sink: captures written strings for assertion ---
class StringSink : public ISink {
public:
    void write(const std::string &formatted) override {
        std::lock_guard<std::mutex> lock(mutex_);
        lines_.push_back(formatted);
    }
    std::vector<std::string> lines() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return lines_;
    }
    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        lines_.clear();
    }
    size_t count() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return lines_.size();
    }

private:
    mutable std::mutex mutex_;
    std::vector<std::string> lines_;
};

// --- Severity levels: invariant — level comparison (Trace < Debug < ... < Fatal) ---
TEST(LoggerTest, Invariant_LevelOrdering) {
    EXPECT_LT(static_cast<int>(LogLevel::Trace), static_cast<int>(LogLevel::Debug));
    EXPECT_LT(static_cast<int>(LogLevel::Debug), static_cast<int>(LogLevel::Info));
    EXPECT_LT(static_cast<int>(LogLevel::Info), static_cast<int>(LogLevel::Warning));
    EXPECT_LT(static_cast<int>(LogLevel::Warning), static_cast<int>(LogLevel::Error));
    EXPECT_LT(static_cast<int>(LogLevel::Error), static_cast<int>(LogLevel::Fatal));
}

// --- Registry: getLogger(name) — Case 1 same name returns same logger; Case 2 new name creates new logger ---
TEST(LoggerTest, GetLogger_SameNameReturnsSameLogger) {
    Logger &log_a = Logging::instance().getLogger("registry_same");
    Logger &log_b = Logging::instance().getLogger("registry_same");
    EXPECT_EQ(&log_a, &log_b);
}

TEST(LoggerTest, GetLogger_DifferentNamesReturnDifferentLoggers) {
    Logger &log_a = Logging::instance().getLogger("registry_diff_a");
    Logger &log_b = Logging::instance().getLogger("registry_diff_b");
    EXPECT_NE(&log_a, &log_b);
}

TEST(LoggerTest, GetLogger_EmptyNameUsesDefault) {
    Logger &log = Logging::instance().getLogger("");
    // Implementation maps empty to "default"; we only check we get a valid reference and can use it
    log.setLevel(LogLevel::Info);
    EXPECT_NO_THROW(log.info("ok", __FILE__, __func__, __LINE__));
}

// --- Logger: Case 1 — message passes level filter → record delivered to every sink ---
TEST(LoggerTest, Case1_MessagePassesLevelFilter_SinkReceivesRecord) {
    auto sink = std::make_shared<StringSink>();
    Logger &log = Logging::instance().getLogger("case1_pass");
    log.clearSinks();
    log.addSink(sink);
    log.setLevel(LogLevel::Info);
    log.info("hello", __FILE__, __func__, __LINE__);
    ASSERT_EQ(sink->count(), 1U);
    EXPECT_TRUE(sink->lines()[0].find("hello") != std::string::npos);
    EXPECT_TRUE(sink->lines()[0].find("INFO") != std::string::npos);
}

// --- Logger: Case 2 — message below minimum level → no sink invoked ---
TEST(LoggerTest, Case2_MessageBelowLevel_NoSinkInvoked) {
    auto sink = std::make_shared<StringSink>();
    Logger &log = Logging::instance().getLogger("case2_below");
    log.clearSinks();
    log.addSink(sink);
    log.setLevel(LogLevel::Warning);
    log.info("should not appear", __FILE__, __func__, __LINE__);
    log.debug("also not", __FILE__, __func__, __LINE__);
    log.trace("also not", __FILE__, __func__, __LINE__);
    EXPECT_EQ(sink->count(), 0U);
}

TEST(LoggerTest, Case2_MessageAtOrAboveLevel_SinkInvoked) {
    auto sink = std::make_shared<StringSink>();
    Logger &log = Logging::instance().getLogger("case2_at_above");
    log.clearSinks();
    log.addSink(sink);
    log.setLevel(LogLevel::Info);
    log.info("one", __FILE__, __func__, __LINE__);
    log.warning("two", __FILE__, __func__, __LINE__);
    log.error("three", __FILE__, __func__, __LINE__);
    EXPECT_EQ(sink->count(), 3U);
}

// --- Logger: Case 3 — no sinks (or no formatter) → no-op, no UB ---
TEST(LoggerTest, Case3_NoSinks_ReturnsNormally) {
    Logger &log = Logging::instance().getLogger("case3_nosinks");
    log.clearSinks();
    log.setLevel(LogLevel::Trace);
    EXPECT_NO_THROW(log.info("no sink", __FILE__, __func__, __LINE__));
}

TEST(LoggerTest, Case3_EmptySinks_ReturnsNormally) {
    Logger &log = Logging::instance().getLogger("case3_empty");
    log.clearSinks();
    EXPECT_NO_THROW(log.info("empty", __FILE__, __func__, __LINE__));
}

// --- Multiple sinks: each log message that passes level is sent to all sinks ---
TEST(LoggerTest, MultipleSinks_AllReceiveMessage) {
    auto sink1 = std::make_shared<StringSink>();
    auto sink2 = std::make_shared<StringSink>();
    Logger &log = Logging::instance().getLogger("multi_sink");
    log.clearSinks();
    log.addSink(sink1);
    log.addSink(sink2);
    log.setLevel(LogLevel::Info);
    log.info("broadcast", __FILE__, __func__, __LINE__);
    EXPECT_EQ(sink1->count(), 1U);
    EXPECT_EQ(sink2->count(), 1U);
    EXPECT_TRUE(sink1->lines()[0].find("broadcast") != std::string::npos);
    EXPECT_TRUE(sink2->lines()[0].find("broadcast") != std::string::npos);
}

// --- Formatter: produces string from record (level and message at least) ---
TEST(LoggerTest, Formatter_ProducesStringWithLevelAndMessage) {
    auto sink = std::make_shared<StringSink>();
    Logger &log = Logging::instance().getLogger("formatter");
    log.clearSinks();
    log.addSink(sink);
    log.setFormat(MessageLog); // level is always included in DefaultFormatter
    log.setLevel(LogLevel::Warning);
    log.warning("formatted_msg", __FILE__, __func__, __LINE__);
    ASSERT_EQ(sink->count(), 1U);
    std::vector<std::string> lines = sink->lines();
    ASSERT_FALSE(lines.empty());
    const std::string &out = lines[0];
    EXPECT_TRUE(out.find("WARNING") != std::string::npos);
    EXPECT_TRUE(out.find("formatted_msg") != std::string::npos);
}

TEST(LoggerTest, Formatter_TimeAndLocationWhenEnabled) {
    auto sink = std::make_shared<StringSink>();
    Logger &log = Logging::instance().getLogger("formatter_loc");
    log.clearSinks();
    log.addSink(sink);
    log.setFormat(TimeLog | FileLog | FunctionLog | MessageLog);
    log.setLevel(LogLevel::Info);
    log.info("with_loc", __FILE__, __func__, __LINE__);
    ASSERT_EQ(sink->count(), 1U);
    std::vector<std::string> lines = sink->lines();
    ASSERT_FALSE(lines.empty());
    const std::string &out = lines[0];
    EXPECT_TRUE(out.find("with_loc") != std::string::npos);
    EXPECT_TRUE(out.find("function:") != std::string::npos || out.find(__func__) != std::string::npos);
}

// --- Macros: expand and call logger with __FILE__, __func__, __LINE__ ---
TEST(LoggerTest, Macros_ExpandAndCallLogger_LevelAndMessageDelivered) {
    auto sink = std::make_shared<StringSink>();
    Logger &log = Logging::instance().getLogger("macro_test");
    log.clearSinks();
    log.addSink(sink);
    log.setFormat(FunctionLog | MessageLog);
    log.setLevel(LogLevel::Info);
    log.VInfo("macro message");
    ASSERT_GE(sink->count(), 1U);
    EXPECT_TRUE(sink->lines()[0].find("macro message") != std::string::npos);
    EXPECT_TRUE(sink->lines()[0].find("INFO") != std::string::npos);
}

TEST(LoggerTest, Macros_FormatArgsExpanded) {
    auto sink = std::make_shared<StringSink>();
    Logger &log = Logging::instance().getLogger("macro_fmt");
    log.clearSinks();
    log.addSink(sink);
    log.setLevel(LogLevel::Info);
    log.VInfo("value={}", 42);
    ASSERT_EQ(sink->count(), 1U);
    EXPECT_TRUE(sink->lines()[0].find("42") != std::string::npos);
}

TEST(LoggerTest, FormatFailureLogsRawMessageAndReturnsNormally) {
    auto sink = std::make_shared<StringSink>();
    Logger &log = Logging::instance().getLogger("format_failure");
    log.clearSinks();
    log.addSink(sink);
    log.setLevel(LogLevel::Info);

    EXPECT_NO_THROW(log.info("value={", __FILE__, __func__, __LINE__, 42));
    ASSERT_EQ(sink->count(), 1U);
    EXPECT_NE(sink->lines()[0].find("value={"), std::string::npos);
    EXPECT_NE(sink->lines()[0].find("[format error]"), std::string::npos);
}

// --- Level filtering: setLevel changes which messages pass ---
TEST(LoggerTest, SetLevel_ChangesFilter) {
    auto sink = std::make_shared<StringSink>();
    Logger &log = Logging::instance().getLogger("set_level");
    log.clearSinks();
    log.addSink(sink);
    log.setLevel(LogLevel::Error);
    log.info("no", __FILE__, __func__, __LINE__);
    log.warning("no", __FILE__, __func__, __LINE__);
    EXPECT_EQ(sink->count(), 0U);
    log.setLevel(LogLevel::Warning);
    log.warning("yes", __FILE__, __func__, __LINE__);
    EXPECT_EQ(sink->count(), 1U);
}

// --- Existing behavior: level and format (kept for regression) ---
TEST(LoggerTest, LevelAndFormat) {
    std::string str("ssss");
    const int value = 10;
    Logger &log = Logging::instance().getLogger("test_logger");
    log.VError("test error str={}", str);
    log.setLevel(LogLevel::Debug);
    log.VInfo("test info");
    log.setFormat(TimeLog | FileLog | FunctionLog | MessageLog);
    log.VDebug("test debug str={}", str);
    log.setFormat(FunctionLog | MessageLog);
    log.VWarning("test warning str={}, a={}", str, value);
    log.VFatal("test fatal str={}, a={}", str, value);
    log.VError("test error str={}, a", str);
    log.VError("test error str={}, a={}", str, value);
    log.VError("test error str={}, a={}", str, value);
}

// --- Concurrency: getLogger from multiple threads returns same logger for same name ---
TEST(LoggerTest, Concurrency_GetLoggerSameNameFromMultipleThreads) {
    constexpr int num_threads = 8;
    std::vector<Logger *> refs(num_threads);
    std::vector<std::thread> threads;
    threads.reserve(static_cast<size_t>(num_threads));
    for (int i = 0; i < num_threads; ++i) {
        threads.emplace_back([&refs, i]() {
            Logger &logger_ref = Logging::instance().getLogger("concurrent_reg");
            refs[i] = &logger_ref;
        });
    }
    for (auto &thr : threads) {
        thr.join();
    }
    for (int i = 1; i < num_threads; ++i) {
        EXPECT_EQ(refs[0], refs[i]) << "getLogger(same name) must return same logger from all threads";
    }
}

// --- Concurrency: concurrent log calls do not crash; output is serialized per sink (no interleave) ---
TEST(LoggerTest, Concurrency_ConcurrentLogCalls_NoCrash_CompleteLines) {
    auto sink = std::make_shared<StringSink>();
    Logger &log = Logging::instance().getLogger("concurrent_log");
    log.clearSinks();
    log.addSink(sink);
    log.setLevel(LogLevel::Trace);
    constexpr int num_threads = 4;
    constexpr int messages_per_thread = 50;
    std::vector<std::thread> threads;
    threads.reserve(static_cast<size_t>(num_threads));
    for (int tid = 0; tid < num_threads; ++tid) {
        threads.emplace_back([&log, messages_per_thread, tid]() {
            for (int i = 0; i < messages_per_thread; ++i) {
                log.trace("thread=" + std::to_string(tid) + " msg=" + std::to_string(i), __FILE__, __func__, __LINE__);
            }
        });
    }
    for (auto &thr : threads) {
        thr.join();
    }
    const size_t total = sink->count();
    EXPECT_EQ(total, static_cast<size_t>(num_threads * messages_per_thread));
    // Each line should be a single complete message (no half-written lines): default formatter ends with \n
    std::vector<std::string> lines = sink->lines();
    for (const std::string &line : lines) {
        EXPECT_FALSE(line.empty());
        EXPECT_EQ(line.back(), '\n') << "Each log line should end with newline (no interleave)";
    }
}
