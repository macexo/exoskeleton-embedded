# Suit Pi setup and deploy

Sets up the suit Pi from this repo instead of by hand.

| File | Runs on | What it does |
| --- | --- | --- |
| `deploy.sh` | Laptop | Copies `src/pi/` and `apis/can/python/` at the current commit to the Pi's `~/embedded_2026/` and writes `DEPLOYED_COMMIT` |
| `exo-can1.service` | Pi | systemd unit that brings `can1` up with `bitrate 1000000 sjw 2 restart-ms 100` whenever `can1` appears, including at boot |
| `install-can1.sh` | Pi | Installs and enables the unit. Safe to run again: it changes only what differs and prints each change |

`restart-ms 100` restarts the Pi's CAN controller 100 ms after a bus-off. With `restart-ms 0`, the value `can1` had after boot on Dec 3, a bus-off stays off until someone resets it by hand.

## Why a systemd unit

Raspberry Pi OS bookworm runs NetworkManager, which does not manage CAN, and systemd-networkd is off. Turning networkd on just for `can1` would add a second network manager, and its wait-online service can hold up `network-online.target`, which other services on the Pi wait for.

The unit runs the same `ip link` command we used to type by hand, so `systemctl status exo-can1` shows exactly what ran. It is tied to the `can1` device: it runs when the CAN HAT driver creates `can1` at boot, and does nothing if the HAT is missing.

## First-time setup

On the laptop, from a checkout of `main` that includes this folder:

```bash
src/pi/deploy/deploy.sh --dry-run <host>
src/pi/deploy/deploy.sh <host>
```

`<host>` is the Pi's ssh destination: `user@address`, or an alias from `~/.ssh/config`. You can set `PI_HOST` instead. The SSH runbook has the address. With an ssh key set up, the script doesn't ask for a password.

Then on the Pi:

```bash
sudo ~/embedded_2026/src/pi/deploy/install-can1.sh
sudo reboot
```

The installer may take `can1` down and back up, so never run it during a powered run. After the reboot, check the result (below).

## Each deploy

```bash
git switch main && git pull
src/pi/deploy/deploy.sh --dry-run <host>
src/pi/deploy/deploy.sh <host>
```

- It refuses to run if tracked files in the copied folders have uncommitted changes. Changes elsewhere in the repo don't matter.
- It copies from the commit (`git archive HEAD`), not the working tree. Untracked files never reach the Pi; any in the copied folders are listed so you notice.
- It copies only files whose content changed, and never deletes on the Pi. Old logs, bench captures and hand-copied scripts stay. It lists the Pi-only `.py` files in `src/pi/` and `apis/can/python/` at the end, so stale copies such as `pi_inference_loop_12-3.py` are easy to spot. Remove those by hand once nobody needs them.
- It prints the md5 of `pi_inference_loop.py` on the Pi before, the commit's md5, and the md5 after. It fails if the last two differ.
- It writes `~/embedded_2026/DEPLOYED_COMMIT` last, after the md5 check. Until then the file says `commit=incomplete`, so if a deploy is interrupted, run it again.

  ```text
  commit=<full hash>
  subject=<commit subject>
  branch=<branch>
  committed=<commit date>
  deployed=<UTC time of the deploy>
  pi_inference_loop_md5=<md5 of src/pi/pi_inference_loop.py>
  ```

- `--local DIR` deploys into a folder on the laptop, to try the script without a Pi.

If `exo-can1.service` changes, deploy, then run the installer on the Pi again.

## Check the result

On the Pi:

```bash
cat ~/embedded_2026/DEPLOYED_COMMIT
md5sum ~/embedded_2026/src/pi/pi_inference_loop.py
systemctl status exo-can1
ip -details link show can1
```

- The md5 matches `pi_inference_loop_md5`.
- `exo-can1` is `active (exited)`.
- `can1` shows `UP`, `can state ERROR-ACTIVE restart-ms 100`, `bitrate 1000000` and `sjw 2`.

Start the loop as `pi_inference_loop.py`, not a renamed copy, so what runs is what `DEPLOYED_COMMIT` says.

## Checks for the pre-flight checker (#25)

These belong in the pre-flight checker (SW-EMCO-015), not in these scripts:

- `can1` exists and is `UP`. `can state` is `ERROR-ACTIVE`: warn on `ERROR-WARNING` or `ERROR-PASSIVE`, fail on `BUS-OFF` or `STOPPED`.
- `restart-ms` is 100 (fail on 0), `bitrate` is 1000000 and `sjw` is 2.
- `can1`'s `parentdev` is `spi1.1`, the channel wired to the suit bus on Dec 3. The HAT has two MCP2515 chips, and the kernel names them in the order it finds them.
- `exo-can1.service` is enabled and active.
- The `ip -s -d link show can1` counters over the sniff window: bus-off, restarts, RX errors and overruns. Dec 3 had 33-101 RX overflows per run at about 3,200 frames/s, so warn on a rate, not on any overflow.
- `~/embedded_2026/DEPLOYED_COMMIT` exists and isn't `commit=incomplete`. Print the commit and deploy time, and fail if the md5 of `src/pi/pi_inference_loop.py` differs from `pi_inference_loop_md5` (edited on the Pi after the deploy).
- Warn about other `pi_inference_loop*.py` files in `src/pi/`.
- The Pi clock is synced (`timedatectl`), since the CSV logs and candump use it.
- Print the model server's commit and whether it has uncommitted edits. On Dec 3 it was running one.
- List running `exo-*` services. The old dashboard services start at boot and were stopped by hand on Dec 3.
