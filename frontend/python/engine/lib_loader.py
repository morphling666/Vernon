import sys
import os

# Only needed on Windows and Python 3.8+
if sys.platform == "win32" and sys.version_info >= (3, 8):
    os.add_dll_directory(
        os.path.abspath(
            os.path.join(os.path.dirname(__file__),
                         '../../../vcpkg/installed/x64-windows/bin')))
    # debug version, enable this line
    # os.add_dll_directory(
    #     os.path.abspath(
    #         os.path.join(os.path.dirname(__file__),
    #                      '../../vcpkg/installed/x64-windows/debug/bin')))

from engine import libvcore
