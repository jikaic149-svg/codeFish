@echo off
setlocal
set "ROBOFISH_LABEL_RUN=%~dp0..\vision\experiments\fish_body_yolo\runs\exposure-20261209-manual-review"
call "%~dp0label_incremental.cmd"
exit /b %errorlevel%
