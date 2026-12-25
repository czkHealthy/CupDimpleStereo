@echo off
rem ============================================================
rem  Fallback build script without Visual Studio (csc, .NET 4.8)
rem  Usage: build.cmd          (Debug)
rem         build.cmd Release  (Release, optimized)
rem ============================================================
setlocal
set CSC=%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe
set OUT=bin\x64\Debug
set FLAGS=-nologo -platform:x64 -target:winexe
if "%1"=="Release" (
    set OUT=bin\x64\Release
    set FLAGS=%FLAGS% -optimize+
) else (
    set FLAGS=%FLAGS% -debug+ -define:DEBUG
)

if not exist %OUT% mkdir %OUT%

%CSC% %FLAGS% -out:%OUT%\CupDimpleStereo.exe ^
 -r:System.dll -r:System.Core.dll -r:System.Drawing.dll -r:System.Windows.Forms.dll ^
 -r:System.Data.dll -r:System.Xml.dll -r:System.IO.Compression.dll -r:netstandard.dll ^
 -r:libs\OpenCvSharp.dll -r:libs\MvCameraControl.Net.dll ^
 AppConfig.cs Program.cs MainForm.cs Workspace.cs ^
 Camera\CameraManager.cs Imaging\FrameConverter.cs Robot\QjRobotClient.cs ^
 Calibration\StereoCalibrator.cs Calibration\HandEyeCalibrator.cs Calibration\HandEyePrecision.cs Calibration\HandEyeSelection.cs SelectionForm.cs
if errorlevel 1 goto :err

rem Copy runtime dependencies
copy /Y libs\OpenCvSharp.dll %OUT%\ >nul
copy /Y libs\MvCameraControl.Net.dll %OUT%\ >nul
copy /Y libs\OpenCvSharpExtern.dll %OUT%\ >nul
copy /Y libs\opencv_videoio_ffmpeg4130_64.dll %OUT%\ >nul

echo.
echo Build OK: %OUT%\CupDimpleStereo.exe
goto :eof

:err
echo.
echo Build FAILED, check error messages above
exit /b 1
