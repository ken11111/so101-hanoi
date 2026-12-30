@echo off
chcp 65001 > nul
cd /d "%~dp0"
rem 台座を合わせる(2026-12-13 段階 3)。基準からのずれと動かす向きを出す。2 mm 以内なら OK
"app\python\python.exe" "app\server\stand_check.py"
pause
