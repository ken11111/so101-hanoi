@echo off
chcp 65001 > nul
cd /d "%~dp0"
rem 台座の基準を取る(2026-12-13 段階 3)。台座を置きたい所に置き、腕は始めの姿勢、画面で cam2 を映した状態で
"app\python\python.exe" "app\server\stand_check.py" --ref
pause
