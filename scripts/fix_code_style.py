import yaml
import os
import sys
import subprocess
import glob

clang_format = 'clang-format-11'

vernon_root = os.path.dirname(os.path.abspath(__file__)) + "/../"
def main() :
    # Get the directory of the current script
    filePath = os.path.dirname(os.path.abspath(__file__))

    # Construct the path to the YAML file using forward slashes
    yamlPath = os.path.join(filePath, 'source_file.yaml').replace('\\', '/')

    # Open and load the YAML file
    with open(yamlPath, 'r') as f:
        file_list = yaml.load(f, Loader=yaml.FullLoader)
    #print(f "file_list={file_list}")
    for file_name in file_list :
        source_path = file_name
        command =[clang_format, source_path]
        command.extend(['-style', 'FILE'])
        command.extend(['-i'])
        print("cmd:", command)
        p = subprocess.Popen(command,
                            stdout = subprocess.PIPE,
                            stderr = None,
                            stdin = subprocess.PIPE,
                            universal_newlines = True) 
        stdout, _ = p.communicate() 
        if p.returncode != 0 : 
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

if __name__ == "__main__" : 
    dump_files_to_yaml()
    main()
