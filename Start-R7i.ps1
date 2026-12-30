param([ValidateSet("Simulation","Live")][string]$Mode="Simulation")
Set-StrictMode -Version 3.0
$ErrorActionPreference = 'Stop'
Push-Location -LiteralPath $PSScriptRoot
try {
    if ($Mode -eq 'Live') {
        if ($env:R7I_DRONE_IP -and $env:R7I_DRONE_IP -ne '192.168.4.1') {
            throw '无人机地址与本机预检目标不一致，未启动。'
        }
        if ($env:R7I_GCS_PORT -and $env:R7I_GCS_PORT -ne '8090') {
            throw '当前工作台要求唯一的 8090 地面站，未启动。'
        }
        if (Get-NetTCPConnection -LocalPort 8090 -State Listen -ErrorAction SilentlyContinue) {
            throw '已有服务占用 8090，未启动第二个飞控连接。'
        }
        python -B -X utf8 air_link.py
        if ($LASTEXITCODE -ne 0) { throw '连接预检未通过，未启动。' }
        python -B -X utf8 -u gcs_server.py
    } else {
        python -B -X utf8 -u tools/sim_console.py
    }
    if ($LASTEXITCODE -ne 0) { throw "地面站退出码 $LASTEXITCODE" }
} finally {
    Pop-Location
}
