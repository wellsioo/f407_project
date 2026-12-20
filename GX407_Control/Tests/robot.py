"""使用同目录树莓派工作区的任务规划器驱动单板模拟器，不访问真实串口。"""
from pathlib import Path
from tempfile import TemporaryDirectory
from subprocess import run, check_output
import sys
root=Path(__file__).resolve().parents[1]
ros=Path(sys.argv[1]) if len(sys.argv)>1 else root.parents[1]/'gx_ws/src/gx_control/src'
test=root/'Tests'
inc=root/'Core/Inc'
with TemporaryDirectory() as t:
    tmp=Path(t)
    (tmp/'chassis_hal.h').write_bytes((inc/'chassis_hal.h').read_bytes())
    run(['c++','-std=c++17','-I',ros,test/'emit.cpp','-o',tmp/'emit.exe'],check=True)
    steps=check_output([tmp/'emit.exe'])
    run(['gcc','-std=c11','-Wall','-Wextra','-Werror','-I',tmp,'-I',test,'-I',inc,
         test/'test_robot.c',*[root/'Core/Src'/(n+'.c') for n in
         ('gx_measured','gx_robot','gx_task','gx_arm','gx_control','chassis')],
         '-lm','-o',tmp/'robot.exe'],check=True)
    run([tmp/'robot.exe'],input=steps,check=True)
