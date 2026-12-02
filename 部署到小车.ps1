param(
    [string]$RobotHost = '192.0.2.120',
    [switch]$CheckOnly
)

$ErrorActionPreference = 'Stop'
if ($RobotHost -notmatch '^[A-Za-z0-9.-]+$') {
    throw 'Invalid robot host name or IP address.'
}

$key = Join-Path $env:USERPROFILE '.ssh\tarkbot_ed25519'
$scripts = Join-Path $PSScriptRoot 'patrol_integration'
$pythonFiles = @(Get-ChildItem -LiteralPath $scripts -Filter '*.py' -File | ForEach-Object FullName)
$mapConfigs = @(Get-ChildItem -LiteralPath $scripts -Filter '*.json' -File |
                Where-Object { $_.Name -match '_(scan_region|localisation_seed)\.json$' } |
                ForEach-Object FullName)
$dashboardFiles = @('bridge.py', 'dashboard_point.launch', 'start_bridge.sh',
                    'start_camera.sh', 'preview_planner.py', 'inspect_depth_once.py',
                    'app.py', 'ssh_output.py', 'region_editor.py', 'map_store.py',
                    'launch_local_dashboard.sh', 'tarkbot-dashboard.desktop') |
                  ForEach-Object { Join-Path $PSScriptRoot $_ }
if (-not (Test-Path -LiteralPath $key) -or $pythonFiles.Count -eq 0) {
    throw 'SSH key or robot Python scripts are missing.'
}
foreach ($file in $dashboardFiles) {
    if (-not (Test-Path -LiteralPath $file)) { throw "Missing file: $file" }
}
if (-not (Get-Command ssh.exe -ErrorAction SilentlyContinue) -or
    -not (Get-Command scp.exe -ErrorAction SilentlyContinue)) {
    throw 'Windows OpenSSH ssh.exe and scp.exe are required.'
}

Write-Host "Robot: xtark@$RobotHost"
Write-Host "Python scripts: $($pythonFiles.Count); map configuration files: $($mapConfigs.Count)"
Write-Host 'Includes bridge.py, launch, startup scripts and map-specific configuration.'
if ($CheckOnly) { Write-Host 'Local deployment check passed; no files transferred.'; return }

$remote = "xtark@$RobotHost"
$sshOptions = @('-4', '-T', '-i', $key, '-o', 'BatchMode=yes',
                '-o', 'ConnectTimeout=15', '-o', 'StrictHostKeyChecking=yes')
$scpOptions = @('-q', '-i', $key, '-o', 'BatchMode=yes',
                '-o', 'ConnectTimeout=15', '-o', 'StrictHostKeyChecking=yes')
$active = & ssh.exe @sshOptions $remote "if pgrep -f '[d]ashboard_point_navigator.py' >/dev/null || pgrep -f '[d]ashboard_coverage_mission.py' >/dev/null; then echo ACTIVE; else echo STOPPED; fi"
if ($LASTEXITCODE -ne 0 -or $active -ne 'STOPPED') {
    throw 'Robot navigation is active or unreachable. Exit automatic mode before deploying.'
}

$stamp = [DateTimeOffset]::UtcNow.ToUnixTimeSeconds()
$stage = "/home/xtark/.ros/car_dashboard/deploy_$stamp"
& ssh.exe @sshOptions $remote "mkdir -p '$stage/scripts' '$stage/dashboard' '$stage/config'"
if ($LASTEXITCODE -ne 0) { throw 'Could not prepare deployment staging directory.' }

& scp.exe @scpOptions @pythonFiles "${remote}:$stage/scripts/"
if ($LASTEXITCODE -ne 0) { throw 'Uploading robot Python scripts failed.' }
& scp.exe @scpOptions @dashboardFiles "${remote}:$stage/dashboard/"
if ($LASTEXITCODE -ne 0) { throw 'Uploading dashboard files failed.' }
if ($mapConfigs.Count -gt 0) {
    & scp.exe @scpOptions @mapConfigs "${remote}:$stage/config/"
    if ($LASTEXITCODE -ne 0) { throw 'Uploading map configuration failed.' }
}

$install = "python2 -m py_compile '$stage/scripts/'*.py '$stage/dashboard/bridge.py' && " +
    "if pgrep -f '[d]ashboard_point_navigator.py' >/dev/null || pgrep -f '[d]ashboard_coverage_mission.py' >/dev/null; then echo ACTIVE; exit 4; fi && " +
    "tar -C /home/xtark -czf '$stage/previous_runtime.tgz' car_patrol/scripts car_patrol/config car_dashboard/bridge.py car_dashboard/dashboard_point.launch car_dashboard/start_bridge.sh car_dashboard/start_camera.sh && " +
    "install -m 755 '$stage/scripts/'*.py /home/xtark/car_patrol/scripts/ && " +
    "install -m 755 '$stage/dashboard/bridge.py' /home/xtark/car_dashboard/ && " +
    "install -m 755 '$stage/dashboard/start_bridge.sh' '$stage/dashboard/start_camera.sh' /home/xtark/car_dashboard/ && " +
    "install -m 644 '$stage/dashboard/dashboard_point.launch' '$stage/dashboard/preview_planner.py' '$stage/dashboard/inspect_depth_once.py' /home/xtark/car_dashboard/ && " +
    "install -m 644 '$stage/dashboard/app.py' '$stage/dashboard/ssh_output.py' '$stage/dashboard/region_editor.py' '$stage/dashboard/map_store.py' /home/xtark/car_dashboard/ && " +
    "install -m 755 '$stage/dashboard/launch_local_dashboard.sh' /home/xtark/car_dashboard/ && " +
    "install -D -m 755 '$stage/dashboard/tarkbot-dashboard.desktop' /home/xtark/Desktop/tarkbot-dashboard.desktop"
if ($mapConfigs.Count -gt 0) {
    $install += " && install -m 644 '$stage/config/'*.json /home/xtark/car_patrol/config/"
}
$install += ' && echo DEPLOYED'
& ssh.exe @sshOptions $remote $install
if ($LASTEXITCODE -ne 0) { throw 'Board-side compile or install failed. See the staged backup on the robot.' }
Write-Host 'Deployment completed. Reconnect the Windows dashboard to load the new code.'
