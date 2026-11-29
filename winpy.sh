# Locate Windows Python 3.12 without hard-coding a user name. Override with ROARM_PY=/mnt/c/.../python.exe
if [ -z "$ROARM_PY" ]; then
  _lad="$(cmd.exe /c "echo %LOCALAPPDATA%" 2>/dev/null | tr -d '\r')"
  ROARM_PY="$(wslpath "$_lad")/Programs/Python/Python312/python.exe"
fi
export ROARM_PY
