#!/usr/bin/env bash
# A throw-away Windows VM on linus for install.bat, pool.bat --test and hil.bat (README, "La VM di prova"). It has no
# GPU: everything but Isaac. Needs VT-x on in the BIOS (/dev/kvm) and the ISO in $VMDIR. Other VMs are not touched.
# Windows 11 (uw-win11, WSL with the shared network) or, with UW_WIN=10 in front, Windows 10 (uw-win10, WSL behind its NAT).
#   winvm.sh create       install Windows without questions (about 20 minutes), then wait for SSH
#   winvm.sh install      this checkout's HEAD into the VM, installed as on a new PC, its restart included
#   winvm.sh test         pool.bat --test in the VM; the report comes back to output/winvm/<vm>/
#   winvm.sh cable        give the VM the Pi's cable (enp5s0, macvtap): it becomes 192.168.2.1, linus must not be
#   winvm.sh fakepi       no Pi at hand: the fake one (deploy/hil/pi/fakepi.sh) as 192.168.2.2 for the VM, with SSH
#   winvm.sh run CMD...   a command in the VM's desktop session (where WSL and the windows are), output back here
#   winvm.sh wait | ssh | view | snapshot NAME | revert NAME | down | destroy
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
HERE="$REPO/deploy/hil/windows/vm"
WIN=${UW_WIN:-11}
VM=${UW_WINVM:-uw-win$WIN}
VMDIR=${UW_WINVM_DIR:-/HDD2T/vm}
# Which Windows of the ISO. 11: the Enterprise evaluation, the only one on its ISO, no key. 10: Pro on Microsoft's ISO with
# every edition, where Setup wants a key to go on: this is the public one that only picks the edition and activates nothing.
case "$WIN" in
    11) ISO=$VMDIR/win11-ent-eval-x64-en-us.iso; IMAGE='<Key>/IMAGE/INDEX</Key><Value>1</Value>'; PRODUCT='' ;;
    10) ISO=$VMDIR/win10-22h2-x64.iso; IMAGE='<Key>/IMAGE/NAME</Key><Value>Windows 10 Pro</Value>'
        PRODUCT='<ProductKey><Key>VK7JG-NPHTM-C97JM-9MPGT-3V66T</Key><WillShowUI>OnError</WillShowUI></ProductKey>' ;;
    *) echo "winvm: UW_WIN is 10 or 11" >&2; exit 2 ;;
esac
ISO=${UW_WINVM_ISO:-$ISO}
# Microsoft's own package: Windows' optional feature comes through Windows Update, which took more than an hour and a half
SSHD=OpenSSH-Win64-v10.4.0.0.msi
SSHD_URL=https://github.com/PowerShell/Win32-OpenSSH/releases/download/10.4.0.0p1-Preview/$SSHD
SSHD_SHA256=788d8643464a01eb63640a2fd746f9ed23d106b5a901a35f88dc8cd40e446ac9
CABLE=${UW_HIL_IFACE:-enp5s0}
KEY=$VMDIR/$VM.key
OUT=$REPO/output/winvm/$VM
export LIBVIRT_DEFAULT_URI=qemu:///system

addr() { virsh domifaddr "$VM" 2>/dev/null | awk '/ipv4/ {sub("/.*", "", $4); print $4; exit}'; }
SSH=(-i "$KEY" -o StrictHostKeyChecking=accept-new -o UserKnownHostsFile="$VMDIR/$VM.known_hosts" -o ConnectTimeout=5 -o LogLevel=ERROR)
vm() { ssh "${SSH[@]}" "uw@$(addr)" "$@"; }
wait_ssh() {
    echo "winvm: waiting for SSH (up to ${1:-40} minutes; \`winvm.sh view\` shows the screen)"
    for _ in $(seq $((${1:-40} * 12))); do
        if [ -n "$(addr)" ] && vm exit 2>/dev/null; then echo "winvm: up at $(addr)"; return; fi
        # virt-install leaves the VM off at Setup's first restart (it only starts it again when it waits for the end)
        if [ "$(virsh domstate "$VM" 2>/dev/null)" = "shut off" ]; then virsh start "$VM" >/dev/null; fi
        sleep 5
    done
    echo "winvm: no SSH" >&2
    exit 1
}
answers() {   # LANGUAGE (the ISO's): the answer file
    sed -e "s/@PASSWORD@/$(openssl rand -hex 12)aA1/g" -e "s/@LANG@/$1/g" -e "s|@IMAGE@|$IMAGE|" -e "s|@PRODUCT@|$PRODUCT|" \
        "$HERE/autounattend.xml.in"
}
# In the logged-in desktop session, not in SSH's: WSL, UAC and the user's environment are then those of a double click.
# Its files are in the user's folder (SSH's too): without elevation nobody writes in C:\.
desktop() {
    local name="uwrun$$" rc
    printf '@echo off\r\nset UW_NO_PAUSE=1\r\ncd /d %%USERPROFILE%%\r\ncall %s > uwrun.log 2>&1\r\necho %%ERRORLEVEL%% > uwrun.rc\r\n' "$*" > "$OUT/uwrun.cmd"
    scp -q "${SSH[@]}" "$OUT/uwrun.cmd" "uw@$(addr):uwrun.cmd"
    vm "del uwrun.rc uwrun.log 2>nul & schtasks /create /f /tn $name /tr %USERPROFILE%\\uwrun.cmd /sc once /st 00:00 /it /ru uw >nul 2>&1 && schtasks /run /tn $name >nul"
    until vm 'if exist uwrun.rc (exit 0) else (exit 1)' 2>/dev/null; do sleep 5; done
    vm "type uwrun.log & schtasks /delete /f /tn $name >nul"
    rc=$(vm 'type uwrun.rc' | tr -dc 0-9)
    return "$((${rc:-1} > 255 ? 99 : ${rc:-1}))"        # 99: install.ps1's 3010, restart needed
}

mkdir -p "$OUT"
{   # read whole before it runs, with the exit at the end: an edit to this file during a long wait would otherwise make bash go on in the wrong place
case "${1:-}" in
    wait) wait_ssh 60 ;;
    create)
        [ -e /dev/kvm ] || { echo "winvm: no /dev/kvm: enable Intel VT-x in the BIOS" >&2; exit 1; }
        [ "$(cat /sys/module/kvm_intel/parameters/nested 2>/dev/null)" = Y ] ||
            { echo "winvm: nested virtualization is off (WSL needs it): kvm_intel nested=1" >&2; exit 1; }
        [ -f "$ISO" ] || { echo "winvm: no $ISO (README, 'La VM di prova')" >&2; exit 1; }
        [ -f "$VMDIR/$SSHD" ] || curl -fsSL -o "$VMDIR/$SSHD" "$SSHD_URL"
        echo "$SSHD_SHA256  $VMDIR/$SSHD" | sha256sum --check --quiet || { echo "winvm: delete $VMDIR/$SSHD and try again" >&2; exit 1; }
        [ -f "$KEY" ] || ssh-keygen -q -t ed25519 -N "" -C "$VM" -f "$KEY"
        A=$(mktemp -d)
        trap 'rm -rf "${A:?}"' EXIT
        lang=$(7z e -so "$ISO" sources/lang.ini 2>/dev/null | tr -d '\r' | awk '/Available/ {getline; print $1; exit}')
        [ -n "$lang" ] || { echo "winvm: $ISO is not a Windows ISO (no sources/lang.ini)" >&2; exit 1; }
        answers "$lang" > "$A/autounattend.xml"
        cp "$HERE/uw_firstboot.ps1" "$A/"
        cp "$KEY.pub" "$A/authorized_keys"
        cp "$VMDIR/$SSHD" "$A/openssh.msi"
        xorriso -as mkisofs -quiet -J -r -V UWANSWER -o "$VMDIR/$VM-answers.iso" "$A"
        # SATA and e1000e: Windows has their drivers on the ISO. host-passthrough: the guest sees VT-x, for WSL 2.
        # cache=unsafe: no waiting for the disk at every flush (/HDD2T is mechanical); a power cut on linus may cost the VM
        virt-install --name "$VM" --osinfo "win$WIN" --virt-type kvm --cpu host-passthrough --vcpus 6 --memory 16384 \
            --boot uefi --tpm backend.type=emulator,backend.version=2.0,model=tpm-crb \
            --disk "path=$VMDIR/$VM.qcow2,size=120,bus=sata,cache=unsafe,discard=unmap" \
            --cdrom "$ISO" --disk "path=$VMDIR/$VM-answers.iso,device=cdrom,bus=sata" \
            --network network=default,model=e1000e --graphics spice,listen=127.0.0.1 --video qxl --noautoconsole --wait 0
        for _ in 1 2 3 4 5 6; do sleep 2; virsh send-key "$VM" KEY_ENTER >/dev/null || true; done   # "press any key to boot from CD"
        wait_ssh 60
        ;;
    install)
        wait_ssh 10
        branch=$(git -C "$REPO" branch --show-current)
        git -C "$REPO" bundle create "$OUT/uw.bundle" "$branch" 2>/dev/null
        scp -q "${SSH[@]}" "$OUT/uw.bundle" "$REPO/deploy/hil/windows/install.ps1" "uw@$(addr):C:/Users/uw/"
        # install.ps1 alone, as on a PC without the repo: it clones the bundle the way it would clone GitHub
        rc=0
        desktop "powershell -NoProfile -ExecutionPolicy Bypass -File install.ps1 -Source %USERPROFILE%\\uw.bundle -Branch $branch" | tee "$OUT/install.log" || rc=$?
        if [ "$rc" = 99 ]; then
            echo "winvm: restarting Windows; the installation must go on by itself at the login (RunOnce)"
            vm 'shutdown /r /t 0' || true
            sleep 40
            wait_ssh 10
            until vm 'findstr /c:"[install] done" /c:"[install] STOP" %LOCALAPPDATA%\uw\install.log' 2>/dev/null; do sleep 15; done
            vm 'type %LOCALAPPDATA%\uw\install.log' > "$OUT/install_after_restart.log"
            rc=0
            grep -q '\[install\] done' "$OUT/install_after_restart.log" || rc=1
        fi
        exit "$rc"
        ;;
    test)
        rc=0
        desktop 'underwater_ws\pool.bat --test' | tee "$OUT/test.log" || rc=$?
        scp -q -r "${SSH[@]}" "uw@$(addr):C:/Users/uw/underwater_ws/output/pool/test" "$OUT/" || true
        exit "$rc"
        ;;
    cable)
        if ip -br -4 addr show dev "$CABLE" | grep -q '192\.168\.2\.1/'; then
            echo "winvm: linus has 192.168.2.1 on $CABLE too: take it off first (nmcli device modify $CABLE -ipv4.addresses 192.168.2.1/24)" >&2
            exit 1
        fi
        virsh attach-interface "$VM" direct "$CABLE" --model e1000e --live
        echo "winvm: the VM is on $CABLE (until it stops): now hil.bat setup in its window (winvm.sh view)"
        ;;
    fakepi)
        # Its own bridge, with linus out of 192.168.2.1 (the VM's). The target is hil-pi as for the real one: user, SSH, sudo
        user=$(awk '/^user:/ {print $2}' "$REPO/deploy/targets/hil-pi.example")
        password=$(openssl rand -hex 4)
        bash "$REPO/deploy/hil/pi/fakepi.sh" up
        docker network inspect uw-winpi >/dev/null 2>&1 ||
            docker network create --subnet 192.168.2.0/24 --gateway 192.168.2.254 -o com.docker.network.bridge.name=uw-winpi0 uw-winpi >/dev/null
        docker network connect --ip 192.168.2.2 uw-winpi uw-hilpi-fakepi 2>/dev/null || true
        docker exec -i uw-hilpi-fakepi sh -s "$user" "$password" <<'SH'
set -e
apk add --no-cache -q -u openssh sudo bash          # -u: the image has an older openssh client, which must go along
ssh-keygen -A >/dev/null
id "$1" >/dev/null 2>&1 || adduser -D -s /bin/bash "$1"
echo "$1:$2" | chpasswd 2>/dev/null
echo "$1 ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/uw
gid=$(stat -c %g /var/run/docker.sock)
g=$(awk -F: -v g="$gid" '$3 == g {print $1; exit}' /etc/group)
[ -n "$g" ] || { g=dockersock; addgroup -g "$gid" "$g"; }
addgroup "$1" "$g" 2>/dev/null || true
pgrep -x sshd >/dev/null || /usr/sbin/sshd
SH
        virsh domiflist "$VM" | grep -q uw-winpi0 || virsh attach-interface "$VM" bridge uw-winpi0 --model e1000e --live
        echo "winvm: the fake Pi is 192.168.2.2 for the VM, SSH password for $user: $password. Now hil.bat setup in its window"
        echo "winvm: off with \`docker network disconnect -f uw-winpi uw-hilpi-fakepi; docker network rm uw-winpi; fakepi.sh down\`"
        ;;
    run) shift; desktop "$@" ;;
    ssh) shift; vm "$@" ;;
    view) virt-manager --connect "$LIBVIRT_DEFAULT_URI" --show-domain-console "$VM" ;;
    snapshot)
        virsh shutdown "$VM" || true
        until [ "$(virsh domstate "$VM")" = "shut off" ]; do sleep 2; done
        virsh snapshot-create-as "$VM" "$2"
        virsh start "$VM"
        wait_ssh 10
        ;;
    revert)
        virsh snapshot-revert "$VM" "$2"
        virsh start "$VM" 2>/dev/null || true
        wait_ssh 10
        ;;
    down) virsh shutdown "$VM" ;;
    destroy)
        read -rp "winvm: delete $VM and its disk? [y/N] " a
        [ "$a" = y ] || exit 1
        virsh destroy "$VM" 2>/dev/null || true
        virsh undefine "$VM" --nvram --tpm --snapshots-metadata
        rm -f "${VMDIR:?}/${VM:?}.qcow2" "${VMDIR:?}/${VM:?}-answers.iso" "${KEY:?}" "${KEY:?}.pub" "${VMDIR:?}/${VM:?}.known_hosts"
        ;;
    answers) answers "${2:-en-US}" ;;       # only to look at it
    *) sed -n '2,11p' "$0" | sed 's/^# \{0,1\}//'; exit 2 ;;
esac
exit
}
