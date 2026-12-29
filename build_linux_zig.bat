@echo off
rem Linux builds of RemoveDirt, x86_64 and aarch64: cross-compiled on Windows with zig (its Clang), CMake and Ninja.
rem They work from glibc 2.27 on (cmake\toolchains\zig-linux.cmake) and need no libstdc++: for the Python wheels
rem (scripts\make_wheels.py) and as plugin files.
rem Output: out\Linux\x86_64\libremovedirt.so, out\Linux\aarch64\libremovedirt.so
rem Compiles and links only: running needs Linux (WSL, Raspberry Pi).
rem
rem   ZIG        zig.exe (default: the one of the Python package, "pip install ziglang")
rem   BUILD_DIR  build directory root (default: build, as build\linux_x86_64, build\linux_aarch64,
rem              removed first)
setlocal
if not defined ZIG for /f "delims=" %%Z in ('python -c "import ziglang, os; print(os.path.join(os.path.dirname(ziglang.__file__), 'zig.exe'))" 2^>nul') do set "ZIG=%%Z"
if not defined BUILD_DIR set "BUILD_DIR=%~dp0build"

if not defined ZIG ( echo ERROR: zig not found, "pip install ziglang" or set ZIG & exit /b 1 )
if not exist "%ZIG%" ( echo ERROR: zig not found at "%ZIG%", set ZIG & exit /b 1 )
where ninja >nul 2>nul || ( echo ERROR: ninja.exe not found on PATH ^(e.g. pip install ninja^) & exit /b 1 )

call :build x86_64 || exit /b 1
call :build aarch64 || exit /b 1
echo Done: %~dp0out\Linux
endlocal
exit /b 0

rem :build <x86_64|aarch64>
:build
set "B=%BUILD_DIR%\linux_%~1"
set "OUT=%~dp0out\Linux\%~1"
if exist "%B%" rmdir /s /q "%B%"
cmake -S "%~dp0." -B "%B%" -G Ninja -DCMAKE_BUILD_TYPE=Release ^
  -DCMAKE_TOOLCHAIN_FILE="%~dp0cmake\toolchains\zig-linux.cmake" -DZIG="%ZIG%" -DRD_LINUX_ARCH=%~1
if errorlevel 1 ( echo ERROR: CMake configure failed: Linux %~1 & exit /b 1 )
cmake --build "%B%" --parallel
if errorlevel 1 ( echo ERROR: build failed: Linux %~1 & exit /b 1 )
if not exist "%OUT%" mkdir "%OUT%"
copy /y "%B%\RemoveDirt\libremovedirt.so" "%OUT%\" >nul || ( echo ERROR: libremovedirt.so not found & exit /b 1 )
exit /b 0
