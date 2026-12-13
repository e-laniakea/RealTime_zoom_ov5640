@echo off
cd /d "%~dp0"
python -B ov5640_zoom_viewer.py
if errorlevel 1 pause
