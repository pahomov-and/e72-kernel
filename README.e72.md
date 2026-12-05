**English** | [Українська](README.e72.uk.md)

# Linux kernel for the Nokia E72 (RM-530, RapuYama)

Linux 6.12 for the Nokia E72, booted from Symbian by the LinuxE72 loader. This repository holds
the kernel only: drivers, device trees and configs. The system around it (build, root file
system, desktop, modem runtime, tools, documentation) lives in the separate e72-linux
repository.

## Where it comes from

A GitHub fork of [fluffleswaffles/linux](https://github.com/fluffleswaffles/linux) (itself a fork
of gregkh/linux), so it shares upstream's history and pull requests can go back to it. The history
of branch `e72`, bottom to top:

| Layer | Commits | Source |
|---|---|---|
| Linux 6.12 and the RapuYama platform (E5/E6/E72 SoC): machine, clk, clocksource, irqchip, gpio, display, soc, modem runtime support | upstream | fluffleswaffles/linux branch `e5` up to 60da92c73560, as is |
| The E72 port: RAM top, secure watchdog, keypad, idle, battery, timer, vibra, wl1251, MDI layout | 13 | [NathansLab/nokia-e72-linux](https://github.com/NathansLab/nokia-e72-linux) `kernel/patches`, one commit per patch, author kept |
| SIM bridge, device trees, defconfigs, cpufreq, charging and charge limit, ACodec clock, aloop for the modem audio path, accelerometer and magnetometer | 13 | e72-linux |

## Branches

- `e72`: the working branch. Every kernel that goes to the phone is built from a commit here
  and tagged (`e72-YYYYMMDD[-n]`).
- Topic branches for work in progress, merged into `e72` once tested on the phone.

## Build

```sh
make ARCH=arm CROSS_COMPILE=arm-linux-gnueabi- O=../build-e72-cell e72_cell_defconfig
make ARCH=arm CROSS_COMPILE=arm-linux-gnueabi- O=../build-e72-cell -j$(nproc) Image modules dtbs
```

- `e72_defconfig`: the desktop kernel. `e72_cell_defconfig`: the same plus the modem runtime
  (VMSPLIT_3G25, Phonet, ISI, MDI, SIM bridge module, full preemption, HZ=1000).
- Device trees: `arch/arm/boot/dts/nokia/` (`e72.dtb`, `e72-cell.dtb`, `e72-level.dtb`). The
  loader reads `E:\Image` and `E:\e72.dtb`.
- Left empty in the defconfigs, set by the system build: `CONFIG_INITRAMFS_SOURCE` (the
  initramfs list) and `CONFIG_EXTRA_FIRMWARE`/`CONFIG_EXTRA_FIRMWARE_DIR` (wl1251 firmware and
  NVS, extracted from your own phone, not distributable).
- The loader takes at most 16 MB of `Image`, including the initramfs.

## Following upstream

`fluffleswaffles/linux` is the remote `upstream`; `e72` sits on its `e5` branch:

```sh
git fetch upstream e5
git log --oneline e72..upstream/e5        # what upstream has that we do not
git rebase upstream/e5 e72                # or a merge, once e72 is shared with others
```

A newer kernel or 6.12.y stable fixes come the same way, from upstream's branch: rebase `e72`
onto it, fix what API changes break commit by commit, and test on the phone (boot, display,
keypad, Wi-Fi, modem, SIM). Keep the 16 MB `Image` limit in mind.

## Pull requests to upstream

One topic per pull request, on a branch made from `upstream/e5` (`git switch -c <topic>
upstream/e5`, then `git cherry-pick` the commits), against fluffleswaffles/linux `e5`. The E72
port commits are Nathan Scheufele's: they go upstream from him or with his agreement.

## Rules

- One logical change per commit; the message says why, with the evidence (register values,
  phone tests, recordings).
- Foreign code keeps its author (`--author`) and says where it came from.
- Nothing private: no firmware, ROM or RAM dumps, IMEI, keys.

## License

GPL-2.0, as the Linux kernel (`COPYING`).
