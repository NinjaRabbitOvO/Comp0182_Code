param(
    [ValidateSet('full','entry-offset','entry-before-stop')]
    [string] $Case = 'full'
)
$ErrorActionPreference = 'Stop'
$rootPath = (Resolve-Path (Join-Path $PSScriptRoot '../../..')).Path
$runName = "$Case-$([guid]::NewGuid().ToString('N').Substring(0,8))"
$resultDir = Join-Path $rootPath "Lab9/results/offline-r1-policy/$runName"
$ubuntuRoot = wsl -d Ubuntu-26.04 --exec wslpath -u $rootPath.Replace('\','/')
if ($LASTEXITCODE -ne 0) { throw 'Could not resolve workspace in WSL' }
$ubuntuRoot = $ubuntuRoot.Trim()
New-Item -ItemType Directory -Path $resultDir | Out-Null
$arguments = @(
    'run', '--rm', '--pull=never', '--network=none', '--shm-size=512m',
    '--env', 'ROS_DOMAIN_ID=203', '--env', 'ROS_LOCALHOST_ONLY=1',
    '--env', 'LAB8_FIELD_SERIAL=1', '--env', "R1_CASE=$Case",
    '--env', 'GAZEBO_MODEL_DATABASE_URI=', '--env', 'PYTHONDONTWRITEBYTECODE=1',
    '--volume', "${ubuntuRoot}/Lab8/8:/lab8:ro", '--volume', "${ubuntuRoot}/Lab9:/lab9:ro",
    '--volume', "${ubuntuRoot}/Lab9/results/offline-r1-policy/${runName}:/out:rw",
    'localhost/comp0182-lab7:humble', 'bash', '-c',
    'cp /lab9/scripts/offline_r1/sim_setup.sh /tmp/r1-run.sh && exec bash /tmp/r1-run.sh'
)
Write-Output $resultDir
wsl -d Ubuntu-26.04 --exec podman @arguments
$runStatus = $LASTEXITCODE
if (Test-Path (Join-Path $resultDir 'result.json')) {
    python (Join-Path $PSScriptRoot 'verify_sim.py') $resultDir
    if ($LASTEXITCODE -ne 0) { throw 'Could not verify run recordings' }
}
exit $runStatus
