import yaml 
import os 
import subprocess 
import glob

clang_format = 'clang-format-11'

vernon_root = os.path.dirname(os.path.abspath(__file__)) + "/../" 
def main() : 
    filePath = os.path.dirname(__file__)
    yamlPath = filePath + '/source_file.yaml'
    f = open(yamlPath, 'r')
    file_list = yaml.load(f, Loader = yaml.FullLoader)
    #print(f "file_list={file_list}")
    for file_name in file_list :
        source_path = file_name
        command =[clang_format, source_path]
        command.extend(['-style', 'FILE'])
        command.extend(['-i'])
        #print(command)                                                                                                                                                                                                                                                                                                                                                                  
        p = subprocess.Popen(command, 
                            stdout = subprocess.PIPE,
                            stderr = None,
                            stdin = subprocess.PIPE,
                            universal_newlines = True) 
        stdout, _ = p.communicate() 
        if p.returncode != 0 : 
            sys.exit(p.returncode)

def dump_files_to_yaml() : 
    folders =['editor', 'utils', 'types', 'geometry', 'render', 'logger', 'math', 'arch/ecs', 'arch/job_system',
            'physics_engine', 'robotics', 'reflection', 'procedual_generator', 'animation', 'stroke'] 
    path_list = []
    path_list += glob.glob(vernon_root + '*.h', recursive = True)
    path_list += glob.glob(vernon_root + '*.cpp', recursive = True)
    for folder in folders :
        path_list += glob.glob(vernon_root + folder + '/**/*.h', recursive = True)
        path_list += glob.glob(vernon_root + folder + '/**/*.cpp', recursive = True)
    
    yaml_file = open(os.path.join(vernon_root + 'scripts/source_file.yaml'), 'w')
    yaml.safe_dump(path_list, yaml_file, indent = 4)

if __name__ == "__main__" : 
    dump_files_to_yaml()
    main()
