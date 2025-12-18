#ifndef VERNON_DIALOG_H
#define VERNON_DIALOG_H

#include "ui_element.h"

#include <filesystem>
#include <unordered_map>
#include <unordered_set>

namespace vernon {

class FileDialog : public UIElement {
public:
    FileDialog(const std::string &name);
    void setSuffix(const std::string &suffix);
    std::string selectedFile() const { return selected_path; }
    bool begin() override;
    std::function<void(const std::string &)> select_file_handler;

protected:
    std::string _name;
    std::vector<std::string> suffixes;
    std::string current_dir;
    std::unordered_map<std::string, std::string> parent_path;
    std::unordered_map<std::string, std::unordered_set<std::string>> child_path;
    std::string selected_path;
};

class FileDialogEx : public UIElement {
public:
    FileDialogEx(std::string name, const std::string &suffix, std::string default_dir);
    void attachGUI(GUI *gui) override;

    std::function<void(const std::string &)> select_file_handler;

private:
    void setSuffix(const std::string &suffix);
    void setDefaultDirectory(std::string current_dir);

    void createFileNodes(UIElement *dialog);
    std::string name_;
    std::filesystem::path current_dir_;
    std::unordered_map<std::string, std::string> parent_path_;
    std::unordered_map<std::string, std::unordered_set<std::string>> child_path_;
    // .obj, .stl, .gltf
    std::vector<std::string> suffixes_;
    std::filesystem::path selected_path_;
};

} // namespace vernon

#endif