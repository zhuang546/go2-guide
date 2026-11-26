@echo off
rem Go2 wired LAN connection for Windows 11 + WSL2. Double-click this file each time you connect.
rem Kept ASCII-only because cmd.exe may garble UTF-8 text; the PowerShell helper prints all messages.
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0helper_windows_network_for_go2.ps1"
pause
