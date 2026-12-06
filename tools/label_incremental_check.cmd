@echo off
call "%~dp0label_incremental.cmd" check
exit /b %errorlevel%
