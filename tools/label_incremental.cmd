@echo off
setlocal
set "PYTHONHOME="
set "PYTHONPATH="
set "QT_QPA_PLATFORM_PLUGIN_PATH="
pushd "%~dp0.." || exit /b 1
set "label_app=%ROBOFISH_LABEL_APP%"
if not defined label_app set "label_app=D:\python\venvs\labeling\x-anylabeling\4.0.3\Scripts\xanylabeling.exe"
set "camera_python=%ROBOFISH_VISION_PYTHON%"
if not defined camera_python set "camera_python=D:\python\venvs\yolo\ultralytics\8.4.118\Scripts\python.exe"
set "label_group=train"
if /i "%~1"=="check" set "label_group=check"
set "label_run=%ROBOFISH_LABEL_RUN%"
if not defined label_run set "label_run=%cd%\vision\experiments\fish_body_yolo\runs\yolov8n-960-incremental-20261206"
set "label_root=%label_run%\review\labeling"
if not exist "%label_app%" (
    echo X-AnyLabeling not found. Set ROBOFISH_LABEL_APP to the installed executable.
    popd
    pause
    exit /b 1
)
"%camera_python%" -B -X utf8 "%~dp0label_incremental_yolo.py" export --run "%label_run%"
if errorlevel 1 (
    popd
    pause
    exit /b 1
)
"%label_app%" --filename "%label_root%\%label_group%" --config "%label_root%\config.yaml" --work-dir "%label_root%\app-state" --nodata --autosave --no-auto-update-check
set "label_result=%errorlevel%"
popd
if not "%label_result%"=="0" pause
exit /b %label_result%
