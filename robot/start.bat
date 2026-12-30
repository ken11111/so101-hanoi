@echo off
cd /d "%~dp0"
rem 前の更新で、使われていて置き換えられなかったファイル(.new)を、起動の前に置き換える
if exist "app\server\finish_update.py" "app\python\python.exe" "app\server\finish_update.py" "%~dp0."
start "SO-101 arm server" /min "app\python\python.exe" "app\server\server.py" --kit "%~dp0."
start "" "app\so101_gui.exe"
