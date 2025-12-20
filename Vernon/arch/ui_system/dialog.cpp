#include "dialog.h"
#include "arch/ui_system/gui.h"
#include "env.h"
#include "imgui.h"
#include "utils/common.hpp"

namespace vernon {

FileDialog::FileDialog(std::string name) : name_(std::move(name)), current_dir_(vernon_base_dir + "robotics/models") {}

void FileDialog::setSuffix(const std::string &suffix) {
    for (auto &str : split<std::string>(suffix, ";")) {
        suffixes_.emplace_back(str.toValue());
    }
}

bool FileDialog::begin() {
    if (ImGui::Button("previous level")) {
        if (parent_path_.count(current_dir_)) {
            current_dir_ = parent_path_[current_dir_];
        } else {
            current_dir_ = std::filesystem::path(current_dir_).parent_path().filename().string();
        }
    }

    for (auto &path : std::filesystem::directory_iterator(current_dir_)) {
        std::string sub_path = path.path().string();
        child_path_[current_dir_].insert(sub_path);
        parent_path_[sub_path] = current_dir_;
        if (path.is_directory()) {
            if (ImGui::Button(path.path().filename().string().c_str())) {
                // dir
                current_dir_ = sub_path;
            }
        } else if (path.path().has_extension()) {
            // match file suffix
            for (auto &suffix : suffixes_) {
                if (path.path().extension() == suffix) {
                    if (ImGui::Button(path.path().filename().string().c_str())) {
                        // matched file
                        selected_path_ = sub_path;
                        if (select_file_handler) {
                            select_file_handler(selected_path_);
                        }
                    }
                }
            }
        }
        // ImGui::SameLine();
    }
    return true;
}

FileDialogEx::FileDialogEx(std::string name, const std::string &suffix, std::string default_dir)
    : name_(std::move(name)) {
    setSuffix(suffix);
    setDefaultDirectory(std::move(default_dir));
}

void FileDialogEx::setSuffix(const std::string &suffix) {
    for (auto &str : split<std::string>(suffix, ";")) {
        suffixes_.emplace_back(str.toValue());
    }
}

void FileDialogEx::setDefaultDirectory(std::string current_dir) { current_dir_ = std::move(current_dir); }

void FileDialogEx::createFileNodes(UIElement *dialog) {

    auto *prev_level = gui_->buildElement<Button>("previous level");
    prev_level->addEventHandler<MouseEvent>([dialog, this](const MouseEvent &event) {
        if (event.buttons == LeftButton) {
            current_dir_ = current_dir_.parent_path();
            dialog->closeChildren();
            createFileNodes(dialog);
        }
    });
    dialog->addChild(prev_level);

    for (const auto &path : std::filesystem::directory_iterator(current_dir_)) {
        if (path.is_directory()) {
            // create dir button
            auto *dir_btn = gui_->buildElement<Button>(path.path().filename().string().c_str());
            dir_btn->addEventHandler<MouseEvent>([dialog, path, this](const MouseEvent &event) {
                if (event.buttons == LeftButton) {
                    current_dir_ = path;
                    dialog->closeChildren();
                    createFileNodes(dialog);
                }
            });
            dialog->addChild(dir_btn);
        } else if (path.path().has_extension()) {
            // match file suffix
            for (auto &suffix : suffixes_) {
                if (path.path().extension() == suffix) {
                    auto *leaf = gui_->buildElement<Button>(path.path().filename().string().c_str());
                    leaf->addEventHandler<MouseEvent>([path, this](const MouseEvent &event) {
                        if (event.buttons == LeftButton) {
                            // matched file
                            selected_path_ = path;
                            if (select_file_handler) {
                                select_file_handler(selected_path_.filename().string());
                            }
                        }
                    });
                    dialog->addChild(leaf);
                }
            }
        }
    }
}

void FileDialogEx::attachGUI(GUI *gui) {
    gui_ = gui;
    // create elements
    auto *dialog = gui_->buildElement<Window>(name_);
    createFileNodes(dialog);
}

} // namespace vernon