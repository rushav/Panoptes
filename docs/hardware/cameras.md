# Cameras

This file is authoritative for **inventory and specifications**: which cameras
exist, their serials and status, model specs, and network layout.

For working settings, SDK behaviour and what has been measured on this
hardware, see [../FINDINGS.md](../FINDINGS.md).
For the commands to build and run the capture tooling, see
[../RUNBOOK.md](../RUNBOOK.md).

OptiTrack Prime 13W — **legacy Prime series, not PrimeX**.
The Linux SDK docs only name X-series; legacy support is undocumented
but verified working on this hardware.

| Property    | Value                                      |
|-------------|--------------------------------------------|
| Resolution  | 1280 x 1024, mono, global shutter          |
| Frame rate  | 120 Hz                                     |
| FOV         | 82 deg H x 70 deg V (ultra-wide)           |
| Interface   | Gigabit Ethernet, PoE                      |
| Illumination| 850 nm IR ring, SetIntensity 0-15          |
| IR filter   | Switchable 850 nm bandpass                 |
| Lens        | Manual focus, lockable ring                |

## Inventory

| Serial | Status                                          |
|--------|-------------------------------------------------|
| 33277  | In use                                          |
| 33659  | In use                                          |
| 33661  | In use                                          |
| 33663  | In use                                          |
| 33275  | Set aside — defocused, needs lens adjustment    |
| 33272  | Available, unlabeled                            |
| others | Available, unlabeled (9 total on hand)          |

Refocus 33275 with a variance-of-Laplacian metric rather than judging
sharpness by eye.

Working settings for ChArUco calibration capture (filter in, ring at full) are
recorded in [FINDINGS.md](../FINDINGS.md#4-the-ir-bandpass-filter-can-stay-in-for-charuco-capture),
not here.

## Network

Cameras self-assign link-local addresses and broadcast discovery on
UDP 13013. They reach the host on its one wired NIC, which holds a
link-local address for them and `192.168.1.11/24` for the Kinova arm;
internet comes over Wi-Fi.

The NIC is `enp7s0` on 2026-12-11 (MAC `7C:CF:0F:86:10:19`). The name has
changed before and can change again
([FINDINGS.md](../FINDINGS.md#22-the-wired-interface-name-changed-and-discovery-found-nothing)),
so find it instead of typing it:

    IF=$(ip -brief -4 addr | awk '/169\.254\./ && /192\.168\.1\.11\//{print $1}'); echo "$IF"
    sudo tcpdump -i "$IF" -n port 13013   # confirm a camera is alive

Profile and recovery: [RUNBOOK.md §4](../RUNBOOK.md#4-network-discovery-and-object-mode).

Discovery is staggered and can list a serial twice; see
[FINDINGS.md](../FINDINGS.md#10-device-discovery-is-staggered-and-can-duplicate).
