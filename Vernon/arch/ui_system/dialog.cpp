#include "dialog.h"
#include "application.h"
#include "env.h"
#include "imgui.h"
#include "utils/common.hpp"
#include <filesystem>
#include <iostream>

namespace vernon {

FileDialog::FileDialog(const std::string &name) : _name(name), current_dir(vernon_base_dir + "robotics/models") {}

void FileDialog::setSuffix(const std::string &suffix) {
    for (auto &str : split<std::string>(suffix, ";")) {
        suffixes.emplace_back(str.toValue());
    }
}

bool FileDialog::begin() {
    if (ImGui::Button("previous level")) {
        if (parent_path.count(current_dir)) {
            current_dir = parent_path[current_dir];
        }
    }
    for (auto &path : std::filesystem::directory_iterator(current_dir)) {
        std::string sub_path = path.path().string();
        child_path[current_dir].insert(sub_path);
        parent_path[sub_path] = current_dir;
        if (path.is_directory()) {
            if (ImGui::Button(path.path().filename().string().c_str())) {
                // dir
                current_dir = sub_path;
            }
        } else if (path.path().has_extension()) {
            // match file suffix
            for (auto &suffix : suffixes) {
                if (path.path().extension() == suffix) {
                    if (ImGui::Button(path.path().filename().string().c_str())) {
                        // matched file
                        selected_path = sub_path;
                        if (select_file_handler) {
                            select_file_handler(selected_path);
                        }
                    }
                }
            }
        }
        // ImGui::SameLine();
    }
    return true;
}

} // namespace vernon