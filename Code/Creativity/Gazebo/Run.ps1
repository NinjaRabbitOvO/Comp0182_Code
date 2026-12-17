param([ValidateSet(4,8)][int]$Robots=4)
$ErrorActionPreference='Stop'
Set-Location $PSScriptRoot
$g="$pwd/g"; $env:PATH="$g/Library/bin;$g;$g/Scripts;$env:PATH"; $env:GZ_SIM_SYSTEM_PLUGIN_PATH="$g/Library/lib/gz-sim-8/plugins"; $env:GZ_SIM_PHYSICS_ENGINE_PATH="$g/Library/lib/gz-physics-7/engine-plugins"; $env:GZ_IP="127.0.0.1"; $env:GZ_PARTITION="g36_cbs_local"; $env:GZ_RENDERING_PLUGIN_PATH="$g/Library/lib/gz-rendering-8/engine-plugins"; $env:PATH="$g/Library/bin/OGRE-Next;$env:PATH"; $env:OGRE2_RESOURCE_PATH="$g/Library/bin/OGRE-Next"; $env:OGRE_RESOURCE_PATH="$g/Library/bin"; 
./camera.exe $Robots
if($LASTEXITCODE){throw 'Gazebo run failed'}
