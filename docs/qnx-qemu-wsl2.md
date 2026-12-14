# Run GripGuard on QNX 8.0 in QEMU, on a Windows laptop (WSL2)

This is how the project was built and run on **QNX SDP 8.0** with no target hardware. The QNX virtual
machine runs in QEMU with KVM inside **WSL2 Ubuntu 22.04** on Windows 11. The simulator stays in
Ubuntu and talks to the Guardian in the VM over UDP.

| Item | Used here |
|---|---|
| QNX version | QNX SDP 8.0 (QNX 8.0.0 target), free non-commercial license (QNX Everywhere) |
| Target | QEMU x86_64 VM built with `mkqnximage --type=qemu`, 2 vCPUs, 1 GB, KVM |
| Toolchain | `q++ -Vgcc_ntox86_64` (gcc 12.2.0) through `qnx/Makefile` |
| Host | Windows 11, WSL2 Ubuntu 22.04.5, QEMU 6.2.0, Python 3.10 |

```
 WSL2 Ubuntu 22.04                                 QNX 8.0.0 VM (QEMU + KVM)
 ┌─────────────────────────────┐  UDP 45700        ┌──────────────────────────────┐
 │ light simulator + planner    │ ── GG_INPUT ───▶ │ gripguard  (main_qnx.cpp)     │
 │ host/evaluator (Python)      │ ◀── GG_OUTPUT ── │ safety thread SCHED_FIFO 30   │
 │ starts gripguard over SSH    │   virbr0 bridge  │ pulses + CLOCK_MONOTONIC timer│
 └─────────────────────────────┘ 192.168.122.0/24  └──────────────────────────────┘
```

## 1. Ubuntu in WSL2 with KVM

In PowerShell:

```powershell
wsl --install -d Ubuntu-22.04
```

In Ubuntu (`wsl -d Ubuntu-22.04`):

```sh
sudo apt-get update
sudo apt-get install -y qemu-system-x86 qemu-utils cpu-checker build-essential python3-venv python3-pip \
    openssh-client dosfstools mtools cpio genisoimage iproute2 net-tools socat curl wget unzip xz-utils
kvm-ok                                  # expect: KVM acceleration can be used
sudo usermod -aG kvm $USER              # then: wsl --shutdown, and open Ubuntu again
```

Systemd must be on for the libvirt network in step 4. Check that `/etc/wsl.conf` has:

```ini
[boot]
systemd=true
```

## 2. QNX SDP 8.0

1. Get the free non-commercial license: https://qnx.software/en/developers/get-started/qnx-everywhere (or qnx.com/getqnx).
2. From myQNX, download **QNX Software Center for Linux hosts** (`qnx-setup-<version>-linux.run`) into
   your Windows Downloads folder. Ubuntu sees it at `/mnt/c/Users/<you>/Downloads/`.
3. Install and start it. WSLg shows its window on the Windows desktop:
   ```sh
   sudo apt-get install -y libgtk-3-0 libwebkit2gtk-4.0-37 dmz-cursor-theme
   sh /mnt/c/Users/<you>/Downloads/qnx-setup-*-linux.run      # installs to ~/qnx/qnxsoftwarecenter
   GDK_BACKEND=x11 ~/qnx/qnxsoftwarecenter/qnxsoftwarecenter
   ```
4. Sign in, then **Add Installation → QNX Software Development Platform 8.0**, into `~/qnx800`.
5. Check:
   ```sh
   source ~/qnx800/qnxsdp-env.sh
   which q++ mkqnximage
   ```

If downloads fail with "Unknown host", WSL's DNS proxy dropped lookups. Two changes fixed it:
- Set `generateResolvConf = false` under `[network]` in `/etc/wsl.conf`, and put `nameserver 8.8.8.8` first in `/etc/resolv.conf`.
- Add `-Dsun.net.inetaddr.negative.ttl=0` to `~/qnx/qnxsoftwarecenter/qnxsoftwarecenter.ini`.

## 3. Build GripGuard for QNX

```sh
ln -s /mnt/c/Users/<you>/Downloads/gripguard ~/gripguard     # or git clone the repository
source ~/qnx800/qnxsdp-env.sh
cd ~/gripguard/qnx && make           # -> build-x86_64/gripguard and build-x86_64/gg_tests
```

## 4. Bridge networking for the VM

`mkqnximage --run` attaches the VM to the `virbr0` bridge, which libvirt provides:

```sh
sudo apt-get install -y bridge-utils dnsmasq libvirt-daemon-system libvirt-clients iptables
sudo systemctl disable --now dnsmasq          # libvirt runs its own dnsmasq for virbr0
sudo virsh net-autostart default && sudo virsh net-start default
echo "allow virbr0" | sudo tee /etc/qemu/bridge.conf
sudo chmod u+s /usr/lib/qemu/qemu-bridge-helper
ip -4 addr show virbr0                        # expect 192.168.122.1/24
```

## 5. Build and boot the QNX VM

Keep the image on the Linux file system, not under `/mnt/c`:

```sh
[ -f ~/.ssh/id_ed25519.pub ] || ssh-keygen -t ed25519 -N "" -f ~/.ssh/id_ed25519
mkdir -p ~/qnx-vm && cd ~/qnx-vm
source ~/qnx800/qnxsdp-env.sh
mkqnximage --type=qemu --ssh-ident=$HOME/.ssh/id_ed25519.pub --build
mkqnximage --run                              # boots QNX 8.0 in this terminal
```

In a second Ubuntu terminal, find the VM's address and log in:

```sh
sudo virsh net-dhcp-leases default            # for example 192.168.122.223
ssh root@192.168.122.223 uname -a             # QNX ... 8.0.0 ... x86_64
```

## 6. Unit tests and the full evaluation on QNX (one command)

```sh
cd ~/gripguard
python3 -m venv ~/venv && ~/venv/bin/pip install -r host/requirements.txt    # first time only
bash scripts/qnx_eval.sh root@192.168.122.223
```

`scripts/qnx_eval.sh` does five things:
1. Builds with the QNX toolchain.
2. Copies `gripguard`, `gg_tests`, the config and the test vectors to `/tmp/gg` on the VM.
3. Runs the 39 unit tests on QNX.
4. Runs every scenario and mode. For each run, it starts `gripguard` on QNX over SSH (`--exit-after-idle`), drives it from the simulator and copies the decision log back.
5. Repeats the real-time scenario while two busy loops at normal priority (10) load both CPUs.

Results go to `results_qnx/`:
- `summary.md`: outcomes plus the runtime's own timing table;
- `runtime_timing.csv`;
- one `*__guardian.txt` per run, holding the runtime's exit summary;
- `qnx_target_unit_tests.txt`;
- `cpu_load/`.

## 7. Drive the Guardian by hand

On QNX (real time; add `--lockstep` for the faster-than-real-time evaluator runs):

```sh
ssh root@192.168.122.223
/tmp/gg/gripguard --config /tmp/gg/gripguard.conf --peer 192.168.122.1 --log /tmp/gg/decisions.csv
```

In Ubuntu, start one run against it:

```sh
cd ~/gripguard/host
~/venv/bin/python -m evaluator.run_all --guardian-host 192.168.122.223 --scenarios link_dropout --out ../results_manual
```

The runtime checks that sequence numbers only move forward. Start a fresh `gripguard` for each run, or use `--exit-after-idle 1.0`. Ctrl+C prints decision-time percentiles, timer statistics and missed deadlines.

To see the threads and their priorities while it runs: `pidin -p gripguard`.

## What this does and does not show

- **It shows** that the Guardian builds with the QNX 8.0 toolchain and runs on QNX 8.0. It uses the QNX mechanisms it was designed around: pulses on a channel, a `CLOCK_MONOTONIC` timer delivering pulses, and `SCHED_FIFO` priorities. The full closed-loop scenario set gives the same outcomes as the host build.
- **It does not show** real-time performance on vehicle hardware. The VM runs under nested virtualization (Windows → WSL2 → QEMU/KVM), so its timing is only indicative. A Raspberry Pi 4/5 with the QNX Quick Start Target Image is the next step (`make ARCH=aarch64le`).
