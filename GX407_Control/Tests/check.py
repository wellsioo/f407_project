"""Build a host-only simulator with test fixtures outside the firmware tree."""
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess
import os

root = Path(__file__).resolve().parents[1]
inc = root / "Core/Inc"
src = root / "Core/Src"
test = root / "Tests"
with TemporaryDirectory() as folder:
    tmp = Path(folder)
    # 复制 HAL 入口头文件，令其从模拟目录解析 main.h。
    (tmp/"chassis_hal.h").write_bytes((inc/"chassis_hal.h").read_bytes())
    recipe = (inc/"gx_recipes.h").read_text(encoding="utf8")
    import sys
    sys.path.insert(0,str(root/"Tools"))
    from teach import template, build
    data=template()
    try:
        build(data)
        raise AssertionError("empty calibration accepted")
    except ValueError:
        pass
    data["servos"]={"gripper":1,"tray":2,"radar":3}
    data["axis"]=[[0,2000],[-1000,0],None,None]
    data["pwm"]=[[1100,1900],None,None,None]
    for name in data["actions"]:
        data["actions"][name]=[["servo","gripper",1500,150]]
    data["actions"]["raw_pick"]=[["axis",5,1000,100]]
    data["actions"]["slot_get_2"]=[["axis",6,-500,100]]
    table=build(data)
    assert table.count("    {")==62
    (tmp/"gx_calibration.h").write_text(table,encoding="utf8")
    (tmp/"gx_recipes.h").write_text(recipe.replace("GX_USE_CALIBRATION 0",
        "GX_USE_CALIBRATION 1"),encoding="utf8")
    data["actions"]["raw_pick"]=[["axis",5,2001,100]]
    try:
        build(data)
        raise AssertionError("out-of-range point accepted")
    except ValueError:
        pass
    exe = tmp/("check.exe" if os.name=="nt" else "check")
    subprocess.run(["gcc","-std=c11","-Wall","-Wextra","-I",tmp,"-I",test,"-I",inc,
                    test/"test_control.c",*[src/(f+".c") for f in
                    ("chassis","gx_task","gx_control","gx_motor","gx_arm")],
                    "-lm","-o",exe],check=True)
    subprocess.run([exe],check=True)
