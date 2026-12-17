param(
    [string]$Engine = $env:UE_ROOT,
    [ValidateRange(0,5)][int]$Scenario = 5,
    [ValidateRange(1,999999)][int]$Seed = 1,
    [ValidateRange(0,200)][double]$Time = 0,
    [ValidateRange(0,2)][int]$View = 0,
    [switch]$Fly,
    [switch]$RawMap,
    [switch]$NoBuild,
    [switch]$BuildOnly,
    [switch]$Smoke,
    [switch]$Record,
    [switch]$Comparison,
    [switch]$Cinematic
)
$ErrorActionPreference = "Stop"
if (!$Engine) {
    $Engine = (Get-ItemProperty 'HKLM:\SOFTWARE\EpicGames\Unreal Engine\5.8' -ErrorAction SilentlyContinue).InstalledDirectory
}
if (!$Engine) {
    $Engine = @("$env:ProgramFiles\Epic Games\UE_5.8", "D:\Epic Games\UE_5.8") |
        Where-Object { Test-Path "$_\Engine\Binaries\Win64\UnrealEditor.exe" } | Select-Object -First 1
}
if (!$Engine) { throw 'Set UE_ROOT or pass -Engine with your UE_5.8 directory.' }
$project = Join-Path $PSScriptRoot 'Descent.uproject'
$editor = Join-Path $Engine 'Engine\Binaries\Win64\UnrealEditor.exe'
if (!$NoBuild) {
    & "$Engine\Engine\Build\BatchFiles\Build.bat" DescentEditor Win64 Development "-Project=$project" -WaitMutex -NoHotReloadFromIDE -MaxParallelActions=2 -NoUBA
    if ($LASTEXITCODE) { throw "Unreal build failed with exit code $LASTEXITCODE" }
}
if ($BuildOnly) { return }
if ($Comparison) { $Record = $true; $Scenario = 0; $View = 0; $Cinematic = $false }
elseif ($Cinematic) { $Record = $true; $Scenario = 5 }
elseif ($Record -and !$PSBoundParameters.ContainsKey('Scenario')) { $Scenario = 0 }
$options = @("`"$project`"", '-game', '-windowed', '-ResX=1440', '-ResY=810', '-NoSplash', '-NoLiveCoding',
             "-Scenario=$Scenario", "-FlightSeed=$Seed", "-FlightTime=$Time", "-FlightView=$View")
if ($Fly) { $options += '-Fly' }
if ($RawMap) { $options += '-RawMap' }
if ($Cinematic) { $options += '-DescentFilm' }
if ($Comparison) { $options += '-DescentCompare' }
if ($Smoke -or $Record) {
    $options += @('-RenderOffscreen', '-ForceRes', '-unattended', '-nosound')
    if ($Record) {
        if ($Scenario -notin 0,5 -or $Seed -ne 1 -or $Smoke -or $RawMap) { throw 'Use -Record for the cliff or -Record -Scenario 5 for Atlas.' }
        $ffmpeg = (Get-Command ffmpeg -CommandType Application).Source
        $options += '-DescentRecord'
        $success = 'Descent recording complete'
    } else {
        $options += '-DescentSmoke'
        $success = 'Descent smoke passed'
    }
    $run = Start-Process -FilePath $editor -ArgumentList $options -WindowStyle Hidden -PassThru -Wait
    if ($run.ExitCode) { throw "Unreal exited with code $($run.ExitCode)" }
    if (!(Select-String -Path "$PSScriptRoot\Saved\Logs\Descent.log" -SimpleMatch $success -Quiet)) {
        throw 'Flight did not complete. See Saved/Logs/Descent.log'
    }
    if ($Comparison) {
        & python "$PSScriptRoot\Comparison.py"
        if ($LASTEXITCODE) { throw 'Comparison encoding failed.' }
    } elseif ($Record) {
        $frames = "$PSScriptRoot\Saved\Screenshots\WindowsEditor"
        $video = "$PSScriptRoot\Saved\LunarDescent.mp4"
        if ($Scenario -eq 5) { $video = "$PSScriptRoot\Saved\AtlasDescent.mp4" }
        $count = 2100
        $prefix = 'descent'
        if ($Cinematic) {
            $count = 1080
            $prefix = 'film'
            $video = "$PSScriptRoot\Saved\AtlasApproach.mp4"
        }
        & $ffmpeg -hide_banner -loglevel error -y -framerate 60 -i "$frames\$prefix-%04d.png" -frames:v $count -c:v libx264 -crf 16 -pix_fmt yuv420p -movflags +faststart $video
        if ($LASTEXITCODE) { throw 'Video encoding failed.' }
        Write-Output $video
    }
} else {
    Start-Process -FilePath $editor -ArgumentList $options
}
