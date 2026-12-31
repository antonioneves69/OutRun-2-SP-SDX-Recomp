@echo off
setlocal
set "OR2_ROOT=%~dp0"
cd /d "%OR2_ROOT%test\disk0\Jennifer" || exit /b 2
set "LINDBERGH_ARB_GLSL=0"
set "LINDBERGH_WINDOW=3840x2160"
set "LINDBERGH_REGION=1"
set "LINDBERGH_COUNTRY=1"
set "LINDBERGH_RAW_MOUSE=0"
set "LINDBERGH_UNPACED=0"
if exist "%OR2_ROOT%runtime.log" copy /y "%OR2_ROOT%runtime.log" "%OR2_ROOT%runtime.previous.log" >nul
:launch
"%OR2_ROOT%win64\or2.exe" Jennifer_VGA >"%OR2_ROOT%play.log" 2>"%OR2_ROOT%runtime.log"
set "OR2_EXIT=%errorlevel%"
if not "%OR2_EXIT%"=="75" exit /b %OR2_EXIT%
copy /y "%OR2_ROOT%runtime.log" "%OR2_ROOT%before-restart.log" >nul
set "OR2_MENU_TEST="
set "OR2_UI_SCRIPT="
goto launch
