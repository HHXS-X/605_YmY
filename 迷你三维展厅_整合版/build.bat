@echo off
setlocal
pushd "%~dp0"

set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
set "VS="
if exist "%VSWHERE%" (
  for /f "usebackq tokens=*" %%i in (`"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VS=%%i"
)
if not defined VS (
  for %%d in ("%ProgramFiles%\Microsoft Visual Studio\2022\Community" "%ProgramFiles%\Microsoft Visual Studio\2022\Professional" "%ProgramFiles%\Microsoft Visual Studio\2022\Enterprise" "%ProgramFiles%\Microsoft Visual Studio\2022\BuildTools") do (
    if exist "%%~d\VC\Auxiliary\Build\vcvars64.bat" set "VS=%%~d"
  )
)
if not defined VS (
  echo Cannot find Visual Studio 2022 C++ build tools.
  echo Open an x64 Native Tools Command Prompt and run cl manually.
  popd
  exit /b 1
)

call "%VS%\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 (
  echo Failed to initialize the MSVC environment.
  popd
  exit /b 1
)

if not exist build mkdir build

cl /nologo /std:c++17 /O2 /EHsc /utf-8 /D_CRT_SECURE_NO_WARNINGS /I src ^
   src\main.cpp src\A_.cpp src\B_.cpp src\C_.cpp src\D_.cpp ^
   /Fe:MiniGallery.exe /Fo:build\ ^
   /link user32.lib gdi32.lib
if errorlevel 1 (
  echo Build failed.
  popd
  exit /b 1
)

echo.
echo Built MiniGallery.exe
popd
endlocal
