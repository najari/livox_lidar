# Run elevated. Gives the wired adapter 192.168.1.5/24 (the Mid-360's configured host IP) next to DHCP,
# and opens the Livox UDP ports.
$log = Join-Path $PSScriptRoot "setup_host_ip.log"
Start-Transcript -Path $log -Force | Out-Null
$if = "이더넷"
netsh interface ipv4 set interface "$if" dhcpstaticipcoexistence=enabled
netsh interface ipv4 delete address "$if" 192.168.1.50
netsh interface ipv4 add address "$if" 192.168.1.5 255.255.255.0
Get-NetFirewallRule -DisplayName "Livox LiDAR UDP" -ErrorAction SilentlyContinue | Remove-NetFirewallRule
New-NetFirewallRule -DisplayName "Livox LiDAR UDP" -Direction Inbound -Protocol UDP `
  -LocalPort 56000-56501 -RemoteAddress 192.168.1.0/24 -Action Allow -Profile Any | Out-Null
Get-NetIPAddress -InterfaceAlias "$if" -AddressFamily IPv4 | Format-Table IPAddress,PrefixLength,PrefixOrigin
Stop-Transcript | Out-Null
