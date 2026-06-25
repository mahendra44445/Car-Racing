@echo off
cd /d "%~dp0"
py -m venv .venv
call .venv\Scripts\activate
pip install -r requirements.txt
echo Opening Real City Drive V3...
start "" http://127.0.0.1:5000/real-drive
python app.py
pause
