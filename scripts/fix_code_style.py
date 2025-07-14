import yaml
import os
import sys
import subprocess
import glob

def format_cpp_files(yaml_path, clang_format_bin='clang-format'):
    # Load C++ file list from YAML
    with open(yaml_path, 'r') as f:
        file_list = yaml.load(f, Loader=yaml.FullLoader)
    for file_name in file_list:
        command = [clang_format_bin, '-style', 'file', '-i', file_name]
        print("Formatting C++:", ' '.join(command))
        p = subprocess.Popen(command)
        p.wait()
        if p.returncode != 0:
            print(f"Error formatting {file_name}")
            sys.exit(p.returncode)

def format_python_files(py_root, yapf_bin='yapf'):
    # Recursively find all .py files under py_root
    for root, _, files in os.walk(py_root):
        for file in files:
            if file.endswith('.py'):
                file_path = os.path.join(root, file)
                command = [yapf_bin, '-i', file_path]
                print("Formatting Python:", ' '.join(command))
                p = subprocess.Popen(command)
                p.wait()
                if p.returncode != 0:
                    print(f"Error formatting {file_path}")
                    sys.exit(p.returncode)


def dump_files_to_yaml():
    vernon_root = os.path.dirname(os.path.abspath(__file__)) + "/../"
    vernon_root = vernon_root.replace('\\', '/')
    core_root = vernon_root + "Vernon/"
    app_root = vernon_root + "applications/"
    folders =['editor', 'utils', 'types', 'geometry', 'render', 'scene', 'logger', 'math', 'arch', 'backends', 'wrapper',
            'physics_engine', 'robotics', 'reflection', 'procedual_generator', 'animation', 'stroke'] 
    path_list = []

    path_list += glob.glob(core_root + '/*.h', recursive = True)
    path_list += glob.glob(core_root + '/*.hpp', recursive = True)
    path_list += glob.glob(core_root + '/*.cpp', recursive = True)
    for folder in folders:
        path_list += glob.glob(core_root + folder + '/**/*.h', recursive = True)
        path_list += glob.glob(core_root + folder + '/**/*.hpp', recursive = True)
        path_list += glob.glob(core_root + folder + '/**/*.cpp', recursive = True)

    app_folders =['game', 'psim', 'robot_simulator']
    for folder in app_folders:
        path_list += glob.glob(app_root + folder + '/**/*.h', recursive = True)
        path_list += glob.glob(core_root + folder + '/**/*.hpp', recursive = True)
        path_list += glob.glob(app_root + folder + '/**/*.cpp', recursive = True)

    path_list_modified = []
    for path in path_list:
        path_modified = path.replace('\\', '/')
        path_modified = os.path.abspath(path_modified)
        path_list_modified.append(path_modified)

    yaml_file = open(os.path.join(vernon_root + 'scripts/source_file.yaml'), 'w')
    yaml.safe_dump(path_list_modified, yaml_file, indent = 4)

def find_tool(tool_name):
    # Get the directory of the current Python executable
    py_dir = os.path.dirname(sys.executable)
    # On Windows, tools are in Scripts; on Unix, in bin
    candidates = [
        os.path.join(py_dir, tool_name + ('.exe' if os.name == 'nt' else '')),
        os.path.join(py_dir, 'Scripts', tool_name + ('.exe' if os.name == 'nt' else '')),
        os.path.join(py_dir, 'bin', tool_name)
    ]
    for path in candidates:
        if os.path.isfile(path):
            return path
    raise FileNotFoundError(f"{tool_name} not found in Python environment. Please install it with pip.")

if __name__ == "__main__":
    script_dir = os.path.dirname(os.path.abspath(__file__))
    yaml_path = os.path.join(script_dir, 'source_file.yaml')
    python_root = os.path.abspath(os.path.join(script_dir, '..', 'frontend', 'python'))

    # Use the pip-installed binaries (should be in PATH)
    clang_format_bin = find_tool('clang-format')
    yapf_bin = find_tool('yapf')

    dump_files_to_yaml()
    # Format C++ files
    format_cpp_files(yaml_path, clang_format_bin)
    # Format Python files
    format_python_files(python_root, yapf_bin)
