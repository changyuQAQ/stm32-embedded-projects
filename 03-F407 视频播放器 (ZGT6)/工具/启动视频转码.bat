@echo off
rem ==========================================================================
rem  视频转码启动器（mp4/avi -> .vid）
rem
rem  ★ 本文件保存为 GBK + CRLF：cmd 按系统代码页(GBK)读取 .bat，
rem    而脚本文件名里带中文，所以这里必须跟着用 GBK，否则会
rem    报 "不是内部或外部命令"。02-MODBUS 那两个 .bat 是纯 ASCII 的。
rem
rem  为什么写死 py -3.14：
rem    注册表里 3.15 / 3.12 的解释器路径指向已删除的 E:\yingyong\PYTHON，
rem    裸 python / 双击 .py 会 "Unable to create process"。
rem    3.14 (AppData\Local\Python\pythoncore-3.14-64) 才有 numpy + opencv。
rem ==========================================================================
setlocal
set "HERE=%~dp0"
set "PY=py -3.14"

%PY% -c "import numpy, cv2" >nul 2>&1
if errorlevel 1 (
  echo [ERROR] 缺少依赖 numpy / opencv-python
  echo     安装:  py -3.14 -m pip install numpy opencv-python
  pause
  exit /b 1
)

cd /d "%HERE%"
%PY% "%HERE%转码.py" %*
endlocal
