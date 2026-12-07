# First login of winvm.sh's test VM: OpenSSH and linus's key from the answer disk, no UAC questions, no sleep, no updates by themselves.
$ErrorActionPreference = 'Stop'
Start-Transcript C:\uw_firstboot.log
Set-ItemProperty 'HKLM:\SOFTWARE\Microsoft\Windows\CurrentVersion\Policies\System' -Name ConsentPromptBehaviorAdmin -Value 0
powercfg /change standby-timeout-ac 0
powercfg /change monitor-timeout-ac 0
$au = 'HKLM:\SOFTWARE\Policies\Microsoft\Windows\WindowsUpdate\AU'
New-Item $au -Force | Out-Null
Set-ItemProperty $au -Name NoAutoUpdate -Value 1 -Type DWord            # they would keep the disk busy and restart during a test
$msi = Start-Process msiexec -Wait -PassThru -ArgumentList '/i', "`"$(Join-Path $PSScriptRoot 'openssh.msi')`"", '/qn', '/norestart'
if ($msi.ExitCode -notin 0, 3010) { throw "openssh.msi: $($msi.ExitCode)" }
Start-Service sshd                                                      # writes C:\ProgramData\ssh on its first start
Set-Service sshd -StartupType Automatic
$keys = 'C:\ProgramData\ssh\administrators_authorized_keys'
Copy-Item (Join-Path $PSScriptRoot 'authorized_keys') $keys
icacls $keys /inheritance:r /grant '*S-1-5-32-544:F' /grant '*S-1-5-18:F'
if (-not (Get-NetFirewallRule -Name 'uw-vm-ssh' -ErrorAction SilentlyContinue)) {
    New-NetFirewallRule -Name 'uw-vm-ssh' -DisplayName 'SSH' -Direction Inbound -Protocol TCP -LocalPort 22 -Profile Any -Action Allow | Out-Null
}
Stop-Transcript
