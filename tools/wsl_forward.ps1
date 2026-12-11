# Reach a server in WSL (NAT mode) from Windows without wslrelay, which wedges on ports a browser used.
# Windows 127.0.0.1:<ListenPort> -> the WSL address:<Port>, by a netsh portproxy (in the kernel, nothing to hang).
# Run it in an administrator PowerShell, again after a reboot or `wsl --shutdown` (WSL's address changes).
#   .\tools\wsl_forward.ps1                      # studio: http://127.0.0.1:18092/  ->  WSL :8092
#   .\tools\wsl_forward.ps1 -Port 8092 -ListenPort 18092
#   .\tools\wsl_forward.ps1 -Remove              # drop the forward
# The server in WSL must listen on 0.0.0.0 (not 127.0.0.1): PORT=8092 HOST=0.0.0.0 ACCESS_KEY=... ./worldstudio/run.sh ...
param([int]$Port = 8092, [int]$ListenPort = 18092, [switch]$Remove)

$admin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole(
    [Security.Principal.WindowsBuiltInRole]::Administrator)
if (-not $admin) { Write-Error "run this in an administrator PowerShell"; exit 1 }

netsh interface portproxy delete v4tov4 listenaddress=127.0.0.1 listenport=$ListenPort 2>$null | Out-Null
if ($Remove) { "forward on 127.0.0.1:$ListenPort removed"; exit 0 }

$wsl = ((wsl.exe -e hostname -I) -split '\s+' | Where-Object { $_ -match '^\d+\.\d+\.\d+\.\d+$' } | Select-Object -First 1)
if (-not $wsl) { Write-Error "no WSL address (is WSL running?)"; exit 1 }
netsh interface portproxy add v4tov4 listenaddress=127.0.0.1 listenport=$ListenPort connectaddress=$wsl connectport=$Port | Out-Null
"http://127.0.0.1:$ListenPort/  ->  ${wsl}:$Port"
netsh interface portproxy show v4tov4
