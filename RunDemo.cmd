@echo off
rem Copyright (c) 2026 Advanced Micro Devices, Inc.
rem SPDX-License-Identifier: Zlib
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0assets\demo\RunDemo.ps1" %*
exit /b %errorlevel%
