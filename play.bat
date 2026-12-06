@echo off
rem Start the local server and open the kite simulator in the browser.
cd /d "%~dp0web"
start "" http://127.0.0.1:8765/
python -m http.server 8765 --bind 127.0.0.1
