@echo off
pushd "%~dp0"
MiniGallery.exe --demo
echo.
echo Demo images and demo.log are in screenshots\.
pause
popd
endlocal
