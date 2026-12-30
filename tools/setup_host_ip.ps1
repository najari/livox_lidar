# Run elevated. Gives the wired adapter 192.168.1.5/24 (the Mid-360's configured host IP) next to its
# existing address, and opens the Livox UDP ports.
#   setup_host_ip.ps1 [-InterfaceAlias "이더넷 2"]
# Without -InterfaceAlias the adapter is picked automatically: the one with link that is not Wi-Fi,
# Bluetooth, virtual (Hyper-V) or a phone tether (Remote NDIS).
param([string]$InterfaceAlias)
$log = Join-Path $PSScriptRoot "setup_host_ip.log"
Start-Transcript -Path $log -Force | Out-Null
if (-not $InterfaceAlias) {
  $cand = Get-NetAdapter -Physical | Where-Object {
    $_.Status -eq "Up" -and $_.InterfaceDescription -notmatch "Wi-?Fi|Wireless|Bluetooth|Remote NDIS|Hyper-V|Virtual"
  }
  if (@($cand).Count -ne 1) {
    Write-Host "Could not pick one wired adapter. Pass -InterfaceAlias. Adapters:"
    Get-NetAdapter | Format-Table Name, InterfaceDescription, Status
    Stop-Transcript | Out-Null
    exit 1
  }
  $InterfaceAlias = $cand.Name
}
$if = $InterfaceAlias
Write-Host "Adapter: $if"
netsh interface ipv4 set interface "$if" dhcpstaticipcoexistence=enabled
netsh interface ipv4 delete address "$if" 192.168.1.50
if (-not (Get-NetIPAddress -InterfaceAlias "$if" -IPAddress 192.168.1.5 -ErrorAction SilentlyContinue)) {
  netsh interface ipv4 add address "$if" 192.168.1.5 255.255.255.0
}
Get-NetFirewallRule -DisplayName "Livox LiDAR UDP" -ErrorAction SilentlyContinue | Remove-NetFirewallRule
New-NetFirewallRule -DisplayName "Livox LiDAR UDP" -Direction Inbound -Protocol UDP `
  -LocalPort 56000-56501 -RemoteAddress 192.168.1.0/24 -Action Allow -Profile Any | Out-Null
Get-NetIPAddress -InterfaceAlias "$if" -AddressFamily IPv4 | Format-Table IPAddress,PrefixLength,PrefixOrigin
Stop-Transcript | Out-Null
