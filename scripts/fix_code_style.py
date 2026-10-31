import argparse
import glob
import hashlib
import os
import subprocess
import sys

import yaml


def format_cpp_files(yaml_path, clang_format_bin="clang-format"):
    # Load C++ file list from YAML
    with open(yaml_path, "r") as f:
        file_list = yaml.load(f, Loader=yaml.FullLoader)
    for file_name in file_list:
        command = [clang_format_bin, "-style", "file", "-i", file_name]
        print("Formatting C++:", " ".join(command))
        p = subprocess.Popen(command)
        p.wait()
        if p.returncode != 0:
            print(f"Error formatting {file_name}")
            sys.exit(p.returncode)


def run_ruff_on_python_file(ruff_bin, file_path):
    """Apply ruff auto-fixes then ruff format to a single .py file.

    `ruff check --fix` may rewrite imports / drop unused names, so it must
    run BEFORE `ruff format` — otherwise format would tidy code that fix is
    about to delete. `--exit-zero` is used on the check step so leftover
    (unfixable) lints don't abort the whole script; formatting still runs.
    """
    fix_cmd = [ruff_bin, "check", "--fix", "--exit-zero", file_path]
    print("Linting Python:", " ".join(fix_cmd))
    p = subprocess.Popen(fix_cmd)
    p.wait()
    if p.returncode != 0:
        print(f"Error linting {file_path}")
        sys.exit(p.returncode)

    fmt_cmd = [ruff_bin, "format", file_path]
    print("Formatting Python:", " ".join(fmt_cmd))
    p = subprocess.Popen(fmt_cmd)
    p.wait()
    if p.returncode != 0:
        print(f"Error formatting {file_path}")
        sys.exit(p.returncode)


def format_python_files(py_root, ruff_bin="ruff"):
    """Recursively lint-fix and format all Python files under py_root."""
    for root, _, files in os.walk(py_root):
        for file in files:
            if file.endswith(".py"):
                run_ruff_on_python_file(ruff_bin, os.path.join(root, file))


def dump_files_to_yaml():
    vernon_root = os.path.dirname(os.path.abspath(__file__)) + "/../"
    vernon_root = vernon_root.replace("\\", "/")
    core_root = vernon_root + "Vernon/"
    app_root = vernon_root + "applications/"
    folders = [
        "editor",
        "utils",
        "types",
        "geometry",
        "render",
        "scene",
        "model",
        "terrain",
        "world",
        "math",
        "app",
        "backends",
        "bindings",
        "physics",
        "robotics",
        "reflection",
        "pcg",
        "testing",
        "tools",
        "animation",
        "stroke",
    ]
    path_list = []

    path_list += glob.glob(core_root + "/*.h", recursive=True)
    path_list += glob.glob(core_root + "/*.hpp", recursive=True)
    path_list += glob.glob(core_root + "/*.cpp", recursive=True)
    for folder in folders:
        path_list += glob.glob(core_root + folder + "/**/*.h", recursive=True)
        path_list += glob.glob(core_root + folder + "/**/*.hpp", recursive=True)
        path_list += glob.glob(core_root + folder + "/**/*.cpp", recursive=True)

    app_folders = ["game", "psim", "robot_simulator"]
    for folder in app_folders:
        path_list += glob.glob(app_root + folder + "/**/*.h", recursive=True)
        path_list += glob.glob(core_root + folder + "/**/*.hpp", recursive=True)
        path_list += glob.glob(app_root + folder + "/**/*.cpp", recursive=True)

    path_list_modified = []
    for path in path_list:
        path_modified = path.replace("\\", "/")
        path_modified = os.path.abspath(path_modified)
        path_list_modified.append(path_modified)

    yaml_file = open(
        os.path.join(vernon_root + "scripts/source_file.yaml"), "w"
    )
    yaml.safe_dump(path_list_modified, yaml_file, indent=4)


def find_tool(tool_name):
    # Get the directory of the current Python executable
    py_dir = os.path.dirname(sys.executable)
    # On Windows, tools are in Scripts; on Unix, in bin
    candidates = [
        os.path.join(py_dir, tool_name + (".exe" if os.name == "nt" else "")),
        os.path.join(
            py_dir, "Scripts", tool_name + (".exe" if os.name == "nt" else "")
        ),
        os.path.join(py_dir, "bin", tool_name),
    ]
    for path in candidates:
        if os.path.isfile(path):
            return path
    raise FileNotFoundError(
        f"{tool_name} not found in Python environment. Please install it with pip."
    )


def get_staged_files():
    # Get list of staged files
    result = subprocess.run(
        ["git", "diff", "--cached", "--name-only"],
        stdout=subprocess.PIPE,
        text=True,
    )
    files = result.stdout.strip().split("\n")
    return [f for f in files if f]  # Remove empty strings


def file_hash(path):
    # Compute SHA256 hash of a file
    h = hashlib.sha256()
    with open(path, "rb") as f:
        while True:
            chunk = f.read(8192)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def is_cmake_file(file_name):
    base = os.path.basename(file_name)
    return (
        base == "CMakeLists.txt" or os.path.splitext(file_name)[1] == ".cmake"
    )


def format_cmake_files(cmake_format_bin):
    """Recursively format all CMakeLists.txt and *.cmake files under the repo root."""
    vernon_root = os.path.abspath(
        os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
    )
    cmake_files = glob.glob(
        os.path.join(vernon_root, "**/CMakeLists.txt"), recursive=True
    ) + glob.glob(os.path.join(vernon_root, "**/*.cmake"), recursive=True)
    for file_path in cmake_files:
        command = [cmake_format_bin, "-i", file_path]
        print("Formatting CMake:", " ".join(command))
        p = subprocess.Popen(command)
        p.wait()
        if p.returncode != 0:
            print(f"Error formatting {file_path}")
            sys.exit(p.returncode)


def format_and_readd(files, clang_format_bin, ruff_bin, cmake_format_bin):
    for file_name in files:
        ext = os.path.splitext(file_name)[1]
        if not os.path.isfile(file_name):
            continue  # Skip deleted files

        before = file_hash(file_name)

        if ext in [".c", ".cpp", ".h", ".hpp"]:
            formatter = [clang_format_bin, "-style", "file", "-i", file_name]
        elif ext == ".py":
            # Python gets the lint-fix + format pair; bail out of the
            # generic single-command path below.
            run_ruff_on_python_file(ruff_bin, file_name)
            after = file_hash(file_name)
            if before != after:
                print(f"File changed after formatting, re-adding: {file_name}")
                subprocess.run(["git", "add", file_name])
            continue
        elif is_cmake_file(file_name):
            formatter = [cmake_format_bin, "-i", file_name]
        else:
            continue

        print("Formatting:", " ".join(formatter))
        p = subprocess.Popen(formatter)
        p.wait()
        if p.returncode != 0:
            print(f"Error formatting {file_name}")
            sys.exit(p.returncode)
        after = file_hash(file_name)
        if before != after:
            print(f"File changed after formatting, re-adding: {file_name}")
            subprocess.run(["git", "add", file_name])


def format_all_files(clang_format_bin, ruff_bin, cmake_format_bin):
    script_dir = os.path.dirname(os.path.abspath(__file__))
    yaml_path = os.path.join(script_dir, "source_file.yaml")
    python_root = os.path.abspath(
        os.path.join(script_dir, "..", "frontend", "python")
    )
    dump_files_to_yaml()
    format_cpp_files(yaml_path, clang_format_bin)
    format_python_files(python_root, ruff_bin)
    format_cmake_files(cmake_format_bin)


def format_staged_files(clang_format_bin, ruff_bin, cmake_format_bin):
    staged_files = get_staged_files()
    if not staged_files:
        print("No staged files to format.")
        sys.exit(0)

    format_and_readd(staged_files, clang_format_bin, ruff_bin, cmake_format_bin)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Code Style Fix.")
    parser.add_argument(
        "--all", type=bool, default=False, help="format all files in vernon"
    )
    args = parser.parse_args()
    clang_format_bin = find_tool("clang-format")
    ruff_bin = find_tool("ruff")
    cmake_format_bin = find_tool("cmake-format")

    if not args.all:
        format_staged_files(clang_format_bin, ruff_bin, cmake_format_bin)
    else:
        format_all_files(clang_format_bin, ruff_bin, cmake_format_bin)
