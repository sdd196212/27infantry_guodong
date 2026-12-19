"""Run standalone parser plus actual ROS function-body transport regressions."""
from pathlib import Path
import os
import subprocess
import sys
ROOT=Path(__file__).resolve().parents[1]
BUILD=ROOT/'work/serial-stream-test'
if __name__=='__main__':
    BUILD.mkdir(parents=True,exist_ok=True)
    exe=BUILD/'serial_stream.exe'
    subprocess.run([os.environ.get('CXX','g++'),'-std=c++17','-Wall','-Wextra','-Werror','-Wno-unused-parameter',
                    '-I'+str(ROOT/'include'),str(ROOT/'tests/test_serial_stream.cpp'),str(ROOT/'src/crc.cpp'),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True,timeout=10)
    for test in ('test_receive_loop.py','test_send_completion.py'):
        subprocess.run([sys.executable,str(ROOT/'tests'/test)],check=True)
