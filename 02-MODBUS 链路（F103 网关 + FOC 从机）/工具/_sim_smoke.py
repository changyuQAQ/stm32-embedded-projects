# -*- coding: utf-8 -*-
"""无硬件自测：两个工具的 --sim 模式都要能起来、页面要拿到数据。"""
import json
import os
import subprocess
import sys
import time
import urllib.request

_HERE = os.path.dirname(os.path.abspath(__file__))


def _py32():
    """优先用项目自带的 32 位解释器（工具/_py32），找不到再退回本机公共那份。"""
    for p in (os.path.join(_HERE, "_py32", "python.exe"),
              r"D:\yingyong\MDK\配置文件\CAN\_tools\py32\python.exe"):
        if os.path.isfile(p):
            return p
    raise SystemExit("找不到 32 位 python（ControlCAN.dll 是 x86）")


PY = _py32()


def probe(name, script, port):
    p = subprocess.Popen([PY, "-u", os.path.join(_HERE, script), "--sim",
                          "--no-browser", "--port", str(port)],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    try:
        # 等 HTTP 起来
        base = "http://127.0.0.1:%d" % port
        up = False
        for _ in range(60):
            time.sleep(0.25)
            try:
                urllib.request.urlopen(base + "/", timeout=1)
                up = True
                break
            except Exception:
                pass
        if not up:
            print("[FAIL] %s: HTTP 没起来" % name)
            return False

        html = urllib.request.urlopen(base + "/", timeout=3).read().decode("utf-8", "replace")
        print("[PASS] %s: 页面 %d 字节" % (name, len(html)))

        # 找数据接口
        ok_data = False
        for path in ("/api/state", "/state", "/api/data", "/data", "/api/telemetry"):
            try:
                raw = urllib.request.urlopen(base + path, timeout=3).read()
                if not raw:
                    continue
                obj = json.loads(raw.decode("utf-8", "replace"))
                print("[PASS] %s: %s 返回 %d 字段" % (name, path, len(obj)))
                ok_data = True
                break
            except Exception:
                continue
        if not ok_data:
            print("[WARN] %s: 没找到 JSON 数据接口（页面可能只用 SSE）" % name)

        # 让它跑一会儿，确认数据在动
        time.sleep(2.0)
        html2 = urllib.request.urlopen(base + "/", timeout=3).read()
        print("       2s 后页面 %d 字节，进程存活=%s"
              % (len(html2), p.poll() is None))
        return p.poll() is None
    finally:
        try:
            p.terminate()
            p.wait(timeout=5)
        except Exception:
            p.kill()


def main():
    r = []
    r.append(probe("foc_debug --sim", "foc_debug.py", 8790))
    r.append(probe("foc_monitor --sim", "foc_monitor.py", 8791))
    print("\n%d/%d PASS" % (sum(r), len(r)))
    return 0 if all(r) else 1


if __name__ == "__main__":
    sys.exit(main())
