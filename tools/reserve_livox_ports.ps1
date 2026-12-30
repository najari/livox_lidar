# Run elevated. Hyper-V / WinNAT reserves random blocks of UDP ports at boot (see
# `netsh int ipv4 show excludedportrange protocol=udp`). When a block covers a Livox port
# (56000 discovery, 56101 command, 56201 state push, 56301 points, 56401 IMU) binding it fails with
# WinError 10013 and the viewer silently loses that channel (e.g. no device status from 56201).
# This frees those blocks and adds a persistent administered exclusion for each Livox port, so WinNAT
# never takes them again. Each port is reserved on its own because other services (ICS) may hold
# ephemeral ports in between. If a reserved port then cannot be bound, the reservation is undone.
$log = Join-Path $PSScriptRoot "reserve_livox_ports.log"
Start-Transcript -Path $log -Force | Out-Null
$ports = 56000, 56101, 56201, 56301, 56401
net stop winnat
foreach ($p in $ports) {
  netsh int ipv4 delete excludedportrange protocol=udp startport=$p numberofports=1 store=persistent 2>&1 | Out-Null
  netsh int ipv4 add excludedportrange protocol=udp startport=$p numberofports=1 store=persistent
}
net start winnat
foreach ($p in $ports) {
  $u = [System.Net.Sockets.UdpClient]::new()
  try {
    $u.Client.Bind([System.Net.IPEndPoint]::new([System.Net.IPAddress]::Any, $p)); Write-Host "bind $p OK"
  } catch {
    Write-Host "bind $p FAILED ($($_.Exception.Message)), removing its reservation"
    netsh int ipv4 delete excludedportrange protocol=udp startport=$p numberofports=1 store=persistent
  } finally { $u.Dispose() }
}
netsh int ipv4 show excludedportrange protocol=udp
Stop-Transcript | Out-Null
