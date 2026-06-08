#!/usr/bin/env python3.10
import sys
import os

# 配置扩展库路径
LIB_DIR = "/home/ubuntu/test/python3_pybind/lib"
sys.path.insert(0, LIB_DIR)

# 核心调用逻辑
if __name__ == "__main__":
    try:
        import DucoCobotAPI_PY
        robot = DucoCobotAPI_PY.DucoCobot("127.0.0.1", 7003)
        rlt = robot.open()
        print("open ", rlt)
        rlt = robot.power_on(True)
        print("power_on ", rlt)
        rlt =  robot.enable(True)
        print("enable ", rlt)
        rlt =  robot.movej2([0,0,1.57,0,-1.57,0], 1, 1,0,True)
        robot.close()
    except Exception as e:
        print(f"❌ 调用失败：{e}")
        sys.exit(1)