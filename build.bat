@echo off
setlocal

REM === Сборка PZ3 Mechanics (MSVC 2022 + SFML 3.0.2) ===
set VCVARS="C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
set SFML=D:\Program\SFML-3.0.2

if not exist %VCVARS% (
    echo [ERROR] vcvars64.bat not found: %VCVARS%
    exit /b 1
)
call %VCVARS% >nul

if not exist build mkdir build

echo === Compiling ===
cl /nologo /std:c++17 /EHsc /O2 /MD /utf-8 /W3 ^
   /I"%SFML%\include" ^
   src\main.cpp src\app.cpp src\physics.cpp src\scene.cpp src\tests.cpp ^
   /Fo:build\ /Fe:build\pz3_mechanics.exe ^
   /link /LIBPATH:"%SFML%\lib" sfml-graphics.lib sfml-window.lib sfml-system.lib

if errorlevel 1 (
    echo [ERROR] compilation failed
    exit /b 1
)

echo === Copying SFML DLLs ===
copy /y "%SFML%\bin\sfml-graphics-3.dll" build\ >nul
copy /y "%SFML%\bin\sfml-window-3.dll"  build\ >nul
copy /y "%SFML%\bin\sfml-system-3.dll"  build\ >nul

echo === OK: build\pz3_mechanics.exe ===
echo   pz3_mechanics.exe          - интерактивная демо-сцена
echo   pz3_mechanics.exe --test   - консольные тесты физики
echo   pz3_mechanics.exe --demo   - автозапись кадров для GIF (18 с)
