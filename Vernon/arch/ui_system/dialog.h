#ifndef VERNON_DIALOG_H
#define VERNON_DIALOG_H

#include "ui_element.h"

#include <unordered_map>
#include <unordered_set>

namespace Vernon {

class FileDialog : public UIElement {
public:
    FileDialog(const std::string &name);
    void setSuffix(const std::string &suffix);
    std::string selectedFile() const { return selected_path; }
    void update() override;
    std::function<void(const std::string &)> select_file_handler;

protected:
    std::string _name;
    std::vector<std::string> suffixes;
    std::string current_dir;
    std::unordered_map<std::string, std::string> parent_path;
    std::unordered_map<std::string, std::unordered_set<std::string>> child_path;
    std::string selected_path;
};

} // namespace Vernon

#endif