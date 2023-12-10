#ifndef DIALOG_H
#define DIALOG_H

#include "window.h"
#include <unordered_set>

namespace Vernon {

class FileDialog : public WindowNoEnd {
public:
    FileDialog(const std::string &name);
    void setSuffix(const std::string &suffix);
    std::string selectedFile() const { return selected_path; }
    void update() override;
    std::function<void(const std::string &)> select_file_handler;

protected:
    std::vector<std::string> suffixes;
    std::string current_dir;
    std::unordered_map<std::string, std::string> parent_path;
    std::unordered_map<std::string, std::unordered_set<std::string>> child_path;
    std::string selected_path;
};

} // namespace Vernon

#endif