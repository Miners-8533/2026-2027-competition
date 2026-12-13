@echo off
rem Serve the review page at http://localhost:8765/ . Always open it from this address:
rem browser storage is per address, so opening it a different way (file://, another port) starts a fresh, empty set of scores.
cd /d "%~dp0"
start "" http://localhost:8765/
python -m http.server 8765 --bind 127.0.0.1
