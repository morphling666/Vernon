#include "editor/module_lib.h"
#include "tests/common.h"

using namespace vernon;

class EditorModuleTest : public AppTestEnvironment {};

TEST_F(EditorModuleTest, Register) { EditorModuleLibrary lib; }