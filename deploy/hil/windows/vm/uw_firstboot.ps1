# First login of winvm.sh's test VM: OpenSSH with the key on the answer disk, no UAC questions, no sleep.
$ErrorActionPreference = 'Stop'
Start-Transcript C:\uw_firstboot.log
Set-ItemProperty 'HKLM:\SOFTWARE\Microsoft\Windows\CurrentVersion\Policies\System' -Name ConsentPromptBehaviorAdmin -Value 0
powercfg /change standby-timeout-ac 0
powercfg /change monitor-timeout-ac 0
for ($i = 0; $i -lt 30 -and $null -eq (Get-Service sshd -ErrorAction SilentlyContinue); $i++) {     # the network may come late
    try { Add-WindowsCapability -Online -Name 'OpenSSH.Server~~~~0.0.1.0' | Out-Null } catch { Start-Sleep 10 }
}
Start-Service sshd                                                      # writes C:\ProgramData\ssh on its first start
Set-Service sshd -StartupType Automatic
$keys = 'C:\ProgramData\ssh\administrators_authorized_keys'
Copy-Item (Join-Path $PSScriptRoot 'authorized_keys') $keys
icacls $keys /inheritance:r /grant '*S-1-5-32-544:F' /grant '*S-1-5-18:F'
if (-not (Get-NetFirewallRule -Name 'uw-vm-ssh' -ErrorAction SilentlyContinue)) {
    New-NetFirewallRule -Name 'uw-vm-ssh' -DisplayName 'SSH' -Direction Inbound -Protocol TCP -LocalPort 22 -Profile Any -Action Allow | Out-Null
}
Stop-Transcript
