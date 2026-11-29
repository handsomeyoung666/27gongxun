@echo off
chcp 65001 >nul
cd /d "%~dp0"
where py >nul 2>nul
if not errorlevel 1 (
  py -3 serve.py
  if errorlevel 1 goto fallback
  exit /b 0
)
where python >nul 2>nul
if not errorlevel 1 (
  python serve.py
  if errorlevel 1 goto fallback
  exit /b 0
)
:fallback
echo 本地服务未启动。离线版可直接打开 index.html，无需安装 Python。
start "" "%~dp0index.html"
exit /b 0
