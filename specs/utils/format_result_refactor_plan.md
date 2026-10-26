# Result-Based Format Refactor

## Goal

Make formatting use `Option` and `Result` for expected failures, remove expected-path exceptions, and break the
current dependency from `Option`/`Result` back to `format.hpp`.

Selected behavior:

- `try_format`, stream formatting, `format_to`, and `format_to_n` return `Result`.
- String-producing `format` is the ergonomic trusted-format wrapper; it returns `std::string` and raw-panics if
  formatting fails.
- `print`, `println`, logger formatting, and panic are terminal boundaries. They handle `Err` internally and emit
  raw fallback text.
- Fix safety and error-propagation defects without attempting full C++20 `std::format` compatibility.

## Dependency layering

Introduce `Vernon/utils/panic.hpp` containing only dependency-free raw diagnostics and termination:

```text
panic.hpp -> option.hpp -> result.hpp -> format.hpp
```

- Raw panic must be `[[noreturn]] noexcept`, use low-level stderr output, and always call `std::abort()`.
- `option.hpp` and `result.hpp` must include `panic.hpp`, not `format.hpp`.
- `unwrap()` and `expect()` use raw panic because formatting cannot be below `Result` in the dependency graph.
- `format.hpp` includes `result.hpp`; `Result` already exposes `Option`, `Unit`, `unit`, and `none`.
- Rich formatted panic remains at the formatting boundary. On formatting failure it falls back to raw panic using
  the original message.
- Add direct `format.hpp` includes to callers that currently receive it transitively through `Option` or `Result`.

## Error model and APIs

Replace `format_error : std::runtime_error` with a value error:

```cpp
enum class FormatErrorCode : u8 {
    MissingClosingBrace,
    StrayClosingBrace,
    NumericOverflow,
    ArgumentIndexOutOfRange,
    ArgumentMismatch,
    MixedIndexing,
    InvalidTypeSpecifier,
    ValueFormattingFailed,
    OutputFailure,
};

struct FormatError {
    FormatErrorCode code;
    Option<usize> position;
};
```

Primary APIs:

```cpp
template <typename... Args>
Result<std::string, FormatError> try_format(std::string_view fmt, Args&&... args);

template <typename... Args>
std::string format(std::string_view fmt, Args&&... args);

template <typename... Args>
Result<Unit, FormatError> format(std::ostream& output, std::string_view fmt, Args&&... args);

template <typename OutputIt, typename... Args>
Result<OutputIt, FormatError> format_to(OutputIt out, std::string_view fmt, Args&&... args);

template <typename OutputIt, typename... Args>
Result<format_to_n_result<OutputIt>, FormatError>
format_to_n(OutputIt out, usize count, std::string_view fmt, Args&&... args);
```

Make `format_to_n_result` unambiguous:

```cpp
template <typename OutputIt>
struct format_to_n_result {
    OutputIt out;
    usize written;
    usize total_size;
};
```

Expected invalid input returns `Err`. Allocation failure remains outside this model and may still throw
`std::bad_alloc` or terminate according to the build policy.

## Formatter implementation fixes

Refactor parsing and value formatting helpers to return `Result` and propagate errors without `throw`.

Required fixes:

- Include `<string_view>` directly.
- Detect integer overflow while parsing argument indexes, width, and precision.
- Reject mixed automatic and explicit indexing such as `"{} {1}"`.
- Reject unknown or type-incompatible specifiers instead of silently falling back.
- Check every `snprintf` result for both negative failure and `size >= buffer capacity`; never construct a
  `string_view` past a fixed buffer.
- Correctly report formatting failures for integer, floating-point, pointer, and stream-backed custom values.
- Preserve the existing supported output behavior for valid format strings; do not expand this task into complete
  `std::format` conformance.
- Ensure stream output detects failure and returns `FormatErrorCode::OutputFailure`.
- Ensure `format_to_n` reports both bytes written and full formatted size.

## Boundary behavior

`print` and `println` remain `void`:

- On `Ok`, write the formatted output.
- On `Err`, write a concise format-error marker and the original unformatted source text.
- Do not throw or recursively invoke panic.

Update `Vernon/logger/logger.h` at its central `utils::format(message, args...)` call:

- Use the formatted value on `Ok`.
- On `Err`, log the original message plus a concise format-error marker.
- Logging failure must not terminate normal application execution.

Rich panic behavior:

- Try the Result-based formatter.
- If formatting succeeds, print the formatted message.
- If it fails, pass the original message and source location to raw panic.
- Raw panic never calls `format`.

## Call-site migration

Direct string-producing callers with trusted format literals continue to use `format`. Callers with dynamic or
untrusted format strings use `try_format` and explicitly consume the `Result`.

Important call-site groups:

- Render uniform names in `Vernon/render/mesh_render_pass.cpp`,
  `Vernon/render/pass/forward_shading.cpp`, and `Vernon/render/pass/ssao.cpp`.
- Scene/entity/symbol names in `Vernon/scene/scene.cpp`, symbolic code, URDF loading, and half-edge code.
- Landscape path construction in `Vernon/procedual_generator/landscape.h` and `.cpp`.
- Editor/UI strings and test helpers.

Keep `print`, `println`, logging macros, `VERNON_EXPECT`, and `VERNON_PANIC` call syntax stable.

## Tests

Rewrite `Vernon/utils/tests/format_test.cpp`:

- Replace `EXPECT_THROW` with assertions on `is_err()` and `FormatErrorCode`.
- Unwrap successful formatting in existing value assertions.
- Test missing/stray braces and argument mismatch with source positions.
- Test mixed indexing, unknown specifiers, incompatible pointer specifiers, and numeric parse overflow.
- Add a regression for fixed-buffer truncation/over-read.
- Verify `format_to_n_result.written` and `total_size`.
- Verify malformed rich panic formatting still aborts through raw fallback.
- Verify print/println fallback does not throw.

Retain and run Option/Result and typed-transform tests because the dependency graph changes their headers.

## Verification

1. Run `clang-format` on changed C++ files.
2. Check IDE lints on changed headers and tests.
3. Build `UtilsUnitTests` under `windows_build`.
4. Run format, Option, Result, and typed-transform test filters.
5. Build the full Windows `tests` target to catch all direct and transitive call-site migrations.

## Implementation order

1. Extract raw panic and decouple `Option`/`Result`.
2. Add `FormatError` and convert parser/formatter internals to `Result`.
3. Convert public format APIs and fix safety defects.
4. Implement print/println/logger/rich-panic boundary fallback.
5. Migrate direct callers and missing includes.
6. Update tests, documentation, lint, and full Windows build.
