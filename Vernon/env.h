#ifndef VERNON_ENV_H
#define VERNON_ENV_H

#include <cmath>
#include <string>

#ifndef M_PI
#define M_PI (3.14159265358979323846)
#endif
#ifndef M_PI_2
#define M_PI_2 (M_PI / 2.0)
#endif

#define VERNON_STR(x) #x
#define VERNON_STRINGIFY(x) VERNON_STR(x)

// clang-format off
#define DELETE_COPY_CONSTRUCTOR(cls_name)   cls_name(const cls_name &obj) = delete; \
                                            cls_name &operator=(const cls_name &obj) = delete;
#define DELETE_MOVE_CONSTRUCTOR(cls_name)   cls_name(cls_name&& obj) = delete; \
                                            cls_name &operator=(cls_name&& obj) = delete;

#define DELETE_ALL(cls_name)                DELETE_COPY_CONSTRUCTOR(cls_name) \
                                            DELETE_MOVE_CONSTRUCTOR(cls_name)
// clang-format on

namespace vernon {

// clang-format off

#ifndef PROJECT_DIR
inline std::string vernon_base_dir = "";
#else
inline std::string vernon_base_dir = VERNON_STRINGIFY(PROJECT_DIR/);
#endif

// clang-format on

} // namespace vernon

#endif
