#include "editor.h"

int main(int argc, char *argv[]) {
    Vernon::Editor editor("Vernon Editor");
    editor.run();
    editor.compile();
    return 0;
}