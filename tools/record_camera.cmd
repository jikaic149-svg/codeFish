@echo off
setlocal
set "PYTHONHOME="
set "PYTHONPATH="
pushd "%~dp0.." || exit /b 1
set "camera_python=%ROBOFISH_VISION_PYTHON%"
if not defined camera_python set "camera_python=D:\python\venvs\yolo\ultralytics\8.4.118\Scripts\python.exe"
if not exist "%camera_python%" (
    echo OpenCV Python not found. Set ROBOFISH_VISION_PYTHON to an existing Python with OpenCV.
    popd
    pause
    exit /b 1
)
"%camera_python%" -B -X utf8 "%~dp0record_camera.py" %*
set "record_result=%errorlevel%"
popd
if not "%record_result%"=="0" pause
exit /b %record_result%
