"""Compile actual Jetson src packet/CRC and firmware receiver. No ROS required.
Use JETSON_SRC for a different reference src directory; CC/CXX select compilers.
"""
from pathlib import Path
import os
import subprocess
ROOT=Path(__file__).resolve().parents[1]
HOST=Path(os.environ.get("JETSON_SRC", str(Path.home()/"Downloads/cque_2026vision_ws/cque_2026vision_ws/src")))/"rm_serial_driver"
BUILD=ROOT/"work/jetson-protocol-test"
if __name__=="__main__":
    BUILD.mkdir(parents=True,exist_ok=True)
    common=["-Wall","-Wextra","-Werror","-I"+str(ROOT/"USER/task")]
    subprocess.run([os.environ.get("CC","gcc"),"-std=c99",*common,"-c",str(ROOT/"USER/task/usb_jetson.c"),"-o",str(BUILD/"receiver.o")],check=True)
    subprocess.run([os.environ.get("CXX","g++"),"-std=c++17",*common,"-Wno-unused-parameter","-I"+str(HOST/"include"),str(ROOT/"tests/test_jetson_protocol.cpp"),str(HOST/"src/crc.cpp"),str(BUILD/"receiver.o"),"-o",str(BUILD/"test.exe")],check=True)
    subprocess.run([str(BUILD/"test.exe")],check=True)
