<#
The underwater_ws simulator on a Windows PC, from nothing to a double click (deploy/hil/windows/pool/README.md, section 0).

  install.bat              the parts every PC can run: physics, ArduSub, BlueOS, DVL, Cockpit, the HIL with the Pi
  install.bat -Isaac       also Isaac Sim 5.1 for the camera and the 3-D scene (NVIDIA RTX GPU, about 30 GB)
  install.bat -Check       only says what is missing
  install.bat -NoCockpit   without the Cockpit app; -NoShortcuts without the desktop icons; -NoBench without the benchmark
                           at the end (bench.bat: how well this PC runs the simulator, 3 minutes)

Every step is skipped when already done, so it can be run again at any time. Windows asks for permission for Git, for
WSL and (Windows 10) for a firewall rule. After enabling WSL the PC must restart: the installation goes on by itself at
the next login. Nothing is removed. Downloads are pinned and checked by sha256; winget is not needed.
Needs Windows 11, or Windows 10 21H2/22H2 with its updates (build 1904x.2311 or later, which WSL asks for), and
virtualization enabled in the BIOS. The network differs between the two: pool_up.py, "Two networks".
#>
[CmdletBinding()]
param(
    [switch]$Isaac, [switch]$Check, [switch]$NoCockpit, [switch]$NoShortcuts, [switch]$NoBench,
    [string]$Folder = (Join-Path $env:USERPROFILE 'underwater_ws'),
    [string]$Source = 'https://github.com/sjckness/underwater_ws.git',
    [string]$Branch = $(if ($env:UW_BRANCH) { $env:UW_BRANCH } else { 'main' })     # install.bat sets UW_BRANCH
)
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'           # Invoke-WebRequest is many times slower with the bar
$UwHome = Join-Path $env:LOCALAPPDATA 'uw'
$LightEnv = Join-Path $UwHome 'env'
$IsaacEnv = if ($env:ISAAC_ENV) { $env:ISAAC_ENV } elseif (Test-Path 'F:\envs\isaac') { 'F:\envs\isaac' } else { Join-Path $UwHome 'isaac' }
$Files = @{                                        # url, sha256
    Git     = @('https://github.com/git-for-windows/git/releases/download/v2.56.1.windows.2/Git-2.56.1.2-64-bit.exe',
                '4666c08263a3d9e2b2631cc27a4b4b4fac67ce9815470b8fe10219dc09bd8b1f')
    Python  = @('https://www.python.org/ftp/python/3.11.9/python-3.11.9-amd64.exe',
                '5ee42c4eee1e6b4464bb23722f90b45303f79442df63083f05322f1785f5fdde')
    Cockpit = @('https://github.com/bluerobotics/cockpit/releases/download/v1.19.0/Cockpit-win-x64-1.19.0.exe',
                '1371df0018981aa8122cd0ac01b6c22975378a0a16aae2458172ef689d253056')
    Wsl     = @('https://github.com/microsoft/WSL/releases/download/2.7.14/wsl.2.7.14.0.x64.msi',
                'db084e536279a59e90a26ec598d8aa8a4dff8309f41d078fd06242953ac1ebcd')
}
$script:Missing = 0
$env:PIP_CONFIG_FILE = 'nul'                        # a machine-wide pip.ini may name an index that is not reachable

New-Item -ItemType Directory -Force $UwHome | Out-Null
Start-Transcript (Join-Path $UwHome 'install.log') -Append | Out-Null      # %LOCALAPPDATA%\uw\install.log, for when it stops

function Ok($what) { Write-Host "[install] ok    $what" }
function Todo($what) {                              # $true: do it; $false: -Check, only counted
    if ($Check) { Write-Host "[install] TODO  $what"; $script:Missing++; return $false }
    Write-Host "[install] ...   $what"; return $true
}
function Stop-Install($what, $how) {
    Write-Host "[install] STOP  $what" -ForegroundColor Red
    Write-Host "                $how"
    exit 1
}
function Invoke-Native([string]$exe, [string[]]$arguments) {   # a native program's failure is not an exception in 5.1
    & $exe @arguments | Out-Host
    if ($LASTEXITCODE -ne 0) { throw "$exe $($arguments -join ' ') failed with exit code $LASTEXITCODE" }
}
function Update-Path {                              # what an installer has just added, for this process
    $env:Path = [Environment]::GetEnvironmentVariable('Path', 'Machine') + ';' + [Environment]::GetEnvironmentVariable('Path', 'User')
}
function Get-Download([string]$name) {              # the pinned file, checked; a good one from an earlier try is kept
    $url, $sha = $Files[$name]
    $file = Join-Path $env:TEMP ([IO.Path]::GetFileName($url))
    if (-not ((Test-Path $file) -and (Get-FileHash $file -Algorithm SHA256).Hash -eq $sha)) {
        Invoke-WebRequest -UseBasicParsing $url -OutFile $file
        if ((Get-FileHash $file -Algorithm SHA256).Hash -ne $sha) {
            Remove-Item $file
            Stop-Install "the download of $name is not the expected file" "run install.bat again; if it happens again, install $name by hand"
        }
    }
    return $file
}
function Invoke-Admin([string]$exe, [string[]]$arguments) {    # Windows asks; the exit code
    return (Start-Process $exe -ArgumentList $arguments -Verb RunAs -Wait -PassThru).ExitCode
}
function Test-Feature([string]$name) {              # a Windows component, readable without being administrator
    return (Get-CimInstance Win32_OptionalFeature -Filter "Name='$name'").InstallState -eq 1
}
function Get-Python311 {
    $candidates = @((Join-Path $env:LOCALAPPDATA 'Programs\Python\Python311\python.exe'), (Join-Path $env:ProgramFiles 'Python311\python.exe'))
    return $candidates | Where-Object { Test-Path $_ } | Select-Object -First 1
}
function Test-Wsl {                                 # the Store version of WSL, with its Windows feature active
    if (-not (Get-Command wsl.exe -ErrorAction SilentlyContinue)) { return $false }
    $old = $ErrorActionPreference; $ErrorActionPreference = 'Continue'
    & wsl.exe --version *> $null; $version = $LASTEXITCODE
    & wsl.exe --status *> $null; $status = $LASTEXITCODE
    $ErrorActionPreference = $old
    return ($version -eq 0) -and ($status -eq 0)
}
function Get-Cockpit {
    $candidates = @("$env:LOCALAPPDATA\Programs\Cockpit\Cockpit.exe", "$env:ProgramFiles\Cockpit\Cockpit.exe")
    return $candidates | Where-Object { Test-Path $_ } | Select-Object -First 1
}
function New-Shortcut([string]$name, [string]$target, [string]$description) {
    $link = Join-Path ([Environment]::GetFolderPath('Desktop')) "$name.lnk"
    $s = (New-Object -ComObject WScript.Shell).CreateShortcut($link)
    $s.TargetPath = $target; $s.WorkingDirectory = Split-Path $target; $s.Description = $description
    $s.Save()
}

# 1. Windows
[Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12
$build = [Environment]::OSVersion.Version.Build
$ubr = (Get-ItemProperty 'HKLM:\SOFTWARE\Microsoft\Windows NT\CurrentVersion').UBR
if ($build -lt 19044) { Stop-Install "Windows build $build" 'Windows 11, or Windows 10 21H2 or later, is needed (winver shows yours)' }
if ($build -lt 22000 -and $ubr -lt 2311) {
    Stop-Install "Windows 10 build $build.$ubr" 'WSL needs its updates (build 1904x.2311 or later): Windows Update, then run install.bat again'
}
Ok "Windows build $build.$ubr$(if ($build -lt 22621) { ', WSL behind its NAT' })"
$cpu = Get-CimInstance Win32_Processor | Select-Object -First 1
if (-not ((Get-CimInstance Win32_ComputerSystem).HypervisorPresent -or $cpu.VirtualizationFirmwareEnabled)) {
    Stop-Install 'virtualization is off' 'enable Intel VT-x / AMD-V (SVM) in the BIOS, then run install.bat again'
}
Ok 'virtualization'

# 2. Git and the repo (this one, when install.bat is started from inside it)
if (Get-Command git -ErrorAction SilentlyContinue) { Ok 'Git' }
elseif (Todo 'Git (75 MB; Windows asks for permission)') {
    $p = Start-Process (Get-Download 'Git') -ArgumentList '/VERYSILENT', '/NORESTART', '/NOCANCEL', '/SP-' -Wait -PassThru
    Update-Path
    if (-not (Get-Command git -ErrorAction SilentlyContinue)) { Stop-Install "Git did not install (exit $($p.ExitCode))" 'run install.bat again and answer yes' }
}
$repo = if ($PSScriptRoot) { [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..\..')) } else { $Folder }
if (-not (Test-Path (Join-Path $repo 'uw\__main__.py'))) { $repo = $Folder }
if (Test-Path (Join-Path $repo 'uw\__main__.py')) { Ok "the repo: $repo" }
elseif (Todo "the repo: $Source ($Branch) into $repo") { Invoke-Native git @('clone', '--branch', $Branch, $Source, $repo) }

# 3. Python 3.11 (what Isaac Sim 5.1 wants too) and the light environment: the physics needs numpy and yaml, nothing else
$python = Get-Python311
if ($python) { Ok "Python 3.11: $python" }
elseif (Todo 'Python 3.11 (for this user only)') {
    $p = Start-Process (Get-Download 'Python') -ArgumentList '/quiet', 'InstallAllUsers=0', 'PrependPath=0', 'Include_test=0', 'Include_launcher=0' -Wait -PassThru
    $python = Get-Python311
    if (-not $python) { Stop-Install "Python 3.11 did not install (exit $($p.ExitCode))" 'run install.bat again, or install it from python.org' }
}
$lightPython = Join-Path $LightEnv 'Scripts\python.exe'
$light = (Test-Path $lightPython) -and (Test-Path (Join-Path $LightEnv 'uw-ready-1'))
if ($light) { Ok "the environment $LightEnv" }
elseif (Todo "the environment $LightEnv (numpy, PyYAML)") {
    if (-not (Test-Path $lightPython)) { Invoke-Native $python @('-m', 'venv', $LightEnv) }
    Invoke-Native $lightPython @('-m', 'pip', 'install', '--quiet', '--disable-pip-version-check', 'numpy==1.26.4', 'PyYAML==6.0.2')
    Set-Content (Join-Path $LightEnv 'uw-ready-1') 'install.ps1'
}

# 4. Cockpit (before WSL: it needs no restart)
if ($NoCockpit) { Write-Host '[install] --    Cockpit (-NoCockpit)' }
elseif (Get-Cockpit) { Ok "Cockpit: $(Get-Cockpit)" }
elseif (Todo 'Cockpit 1.19.0 (385 MB)') {
    $exe = Get-Download 'Cockpit'
    Start-Process $exe -ArgumentList '/S' -Wait
    Remove-Item $exe -ErrorAction SilentlyContinue
    if (-not (Get-Cockpit)) { Write-Host '[install] note  Cockpit is not in its usual folder: set UW_COCKPIT to its .exe' }
}

# 5. Isaac Sim, only when asked for
if ($Isaac) {
    $isaacPython = Join-Path $IsaacEnv 'Scripts\python.exe'
    if ((Test-Path $isaacPython) -and (Test-Path (Join-Path $repo 'uw\runtime.local.yaml'))) { Ok "Isaac Sim: $IsaacEnv" }
    elseif (Todo "Isaac Sim 5.1 into $IsaacEnv (about 30 GB, a long download)") {
        if (-not (Test-Path $isaacPython)) { Invoke-Native $python @('-m', 'venv', $IsaacEnv) }
        # +cu126 or pip takes the CPU build (deploy/hil/windows/README.md)
        Invoke-Native $isaacPython @('-m', 'pip', 'install', '--disable-pip-version-check', 'torch==2.7.0+cu126', '--index-url', 'https://download.pytorch.org/whl/cu126')
        Invoke-Native $isaacPython @('-m', 'pip', 'install', '--disable-pip-version-check', 'isaacsim[all,extscache]==5.1.0', '--extra-index-url', 'https://pypi.nvidia.com')
        $env:OMNI_KIT_ACCEPT_EULA = 'YES'
        Invoke-Native $isaacPython @((Join-Path $repo 'deploy\hil\windows\setup_native.py'), '--write', '--data-root', (Join-Path $UwHome 'data').Replace('\', '/'))
        [Environment]::SetEnvironmentVariable('ISAAC_ENV', $IsaacEnv, 'User')
    }
}

# 6. the icons (before a possible restart, so that they are there anyway)
if (-not $NoShortcuts -and -not $Check) {
    New-Shortcut 'Vasca prove' (Join-Path $repo 'pool.bat') 'The pool: ArduSub, BlueOS, DVL, Cockpit (and Isaac, if installed)'
    New-Shortcut 'HIL Raspberry' (Join-Path $repo 'hil.bat') 'The HIL with the bench Raspberry Pi (first time: hil.bat setup)'
    New-Shortcut 'Benchmark PC' (Join-Path $repo 'bench.bat') 'How well this PC runs the simulator (3 minutes)'
    Ok 'the desktop icons'
}

# 7. WSL: Windows components (two on Windows 10, one on 11), then Microsoft's package. Hence the administrator and the restart
$features = @('VirtualMachinePlatform') + $(if ($build -lt 22000) { @('Microsoft-Windows-Subsystem-Linux') })
$off = @($features | Where-Object { -not (Test-Feature $_) })
if (-not $off -and (Test-Wsl)) { Ok 'WSL' }
elseif (Todo 'WSL (administrator; then the PC may have to restart)') {
    if ($off) {
        $dism = @('/Online', '/Enable-Feature', '/All', '/NoRestart', '/Quiet') + @($off | ForEach-Object { "/FeatureName:$_" })
        $code = Invoke-Admin 'dism.exe' $dism
        if ($code -ne 0 -and $code -ne 3010) { Stop-Install "the Windows components $($off -join ', ') were not enabled (DISM: $code)" 'run install.bat again and answer yes' }
    }
    $old = $ErrorActionPreference; $ErrorActionPreference = 'Continue'
    & wsl.exe --version *> $null; $package = $LASTEXITCODE -eq 0
    $ErrorActionPreference = $old
    if (-not $package) {
        $msi = Get-Download 'Wsl'
        $code = Invoke-Admin 'msiexec.exe' @('/i', "`"$msi`"", '/qn', '/norestart')
        if ($code -ne 0 -and $code -ne 3010) { Stop-Install "WSL's package did not install (msiexec: $code)" 'run install.bat again and answer yes' }
        Remove-Item $msi -ErrorAction SilentlyContinue
        Update-Path
    }
    if ($off) {                                     # only a component just enabled needs a restart: never twice
        $again = '"' + (Join-Path $repo 'install.bat') + '"'
        if ($Isaac) { $again += ' -Isaac' }
        if ($NoCockpit) { $again += ' -NoCockpit' }
        if ($NoShortcuts) { $again += ' -NoShortcuts' }
        if ($NoBench) { $again += ' -NoBench' }
        Set-ItemProperty 'HKCU:\Software\Microsoft\Windows\CurrentVersion\RunOnce' -Name 'uw-install' -Value ('cmd /c "' + $again + '"')
        Write-Host '[install] RESTART the PC now: the installation goes on by itself at the next login' -ForegroundColor Yellow
        exit 3010
    }
    if (-not (Test-Wsl)) { Stop-Install 'WSL is installed but does not answer' 'restart the PC and run install.bat again; `wsl --status` says why' }
}

# 8. the distribution, Docker, the images: pool_up.py, the same checks pool.bat makes
if ($Check) {
    if ($light -and (Test-Wsl)) { & $lightPython (Join-Path $repo 'deploy\hil\windows\pool\pool_up.py') --check --no-isaac | Out-Host; if ($LASTEXITCODE -ne 0) { $script:Missing++ } }
    Write-Host $(if ($script:Missing) { "[install] something is missing: install.bat" } else { "[install] all ready: pool.bat, hil.bat" })
    exit [int]($script:Missing -gt 0)
}
$env:PYTHONUTF8 = '1'
& $lightPython (Join-Path $repo 'deploy\hil\windows\pool\pool_up.py') --setup --no-isaac
if ($LASTEXITCODE -ne 0) { Stop-Install 'the WSL part did not finish' 'read the lines above, then run install.bat again: it goes on from there' }
# 9. how well this PC runs it. A slow PC is still installed: the result says so, and pool.bat reminds it
if (-not $NoBench) {
    if ($Isaac) { $env:ISAAC_ENV = $IsaacEnv }
    $env:UW_NO_PAUSE = '1'
    & (Join-Path $repo 'bench.bat') | Out-Host
    if ($LASTEXITCODE -eq 2) { Write-Host '[install] note  the benchmark did not finish: `pool.bat --test` says what does not work' -ForegroundColor Yellow }
}
Write-Host '[install] done. Double click "Vasca prove" (pool.bat) to fly; `pool.bat --test` checks everything by itself.' -ForegroundColor Green
exit 0
