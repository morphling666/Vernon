import yaml
import os
import subprocess

clang_format = 'clang-format-11'

def main():
    filePath = os.path.dirname(__file__)
    yamlPath = filePath + '/source_file.yaml'
    projectPath = filePath + '/../'
    f = open(yamlPath,'r')
    data = yaml.load(f, Loader=yaml.FullLoader)
    file_list = data.split(' ')
    for file_name in file_list:
        source_path = projectPath + file_name
        command = [clang_format, source_path]
        command.extend(['-style', 'FILE'])
        command.extend(['-i'])
        # print(command)
        p = subprocess.Popen(command,
                             stdout = subprocess.PIPE,
                             stderr = None,
                             stdin = subprocess.PIPE,
                             universal_newlines = True)
        stdout, _ = p.communicate()
        if p.returncode != 0:
            sys.exit(p.returncode)

if __name__ == "__main__":
    main()
