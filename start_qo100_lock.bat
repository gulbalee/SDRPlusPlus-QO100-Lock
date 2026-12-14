@echo off
REM QO-100 beacon lock launcher (Windows).
REM Put this file, qo100_lock.py and rtl_tcp.exe (RTL-SDR Blog build) in the same folder.
REM Edit LNB_ERR below: rough LNB frequency error in kHz, read off your SDR++ waterfall.
set LNB_ERR=0

cd /d "%~dp0"
start "rtl_tcp" rtl_tcp.exe -a 127.0.0.1 -p 1234 -T
timeout /t 3 >nul
start "QO100 lock" cmd /k py qo100_lock.py --lnb-error-khz %LNB_ERR% --search-khz 60
echo.
echo Wait for "proxy listening on 127.0.0.1:1235" in the lock window,
echo then start SDR++ with Source = RTL-TCP, host 127.0.0.1, port 1235.
pause
