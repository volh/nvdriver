# GP107 laptop support (GTX 1050 Ti / Max-Q): status of this fork

Work in progress on branch `gp107-laptop` of [volh/nvdriver](https://github.com/volh/nvdriver),
on top of upstream PR [#332](https://github.com/nvdriver/nvdriver/pull/332) (GP107 CUDA runtime,
not merged yet). Not merged upstream. Experimental kernel code: a failure can leave the GPU held
until a reboot.

Tested hardware: one ThinkPad X1 Extreme with a GeForce GTX 1050 Ti with Max-Q Design
(`10de:1c8c`, subsystem `17aa:2267`, 4 GiB GDDR5, VBIOS only through ACPI `_ROM`), Linux 7.3,
NVIDIA userspace 580.196.07, Intel iGPU rendering the desktop. Other GP107 boards are untested.

Everything below marked *verified* was run on that laptop between 2026-12-05 and 2026-12-07.

## What works

**Cold start without the stock driver** (verified). `nvidia_rs` brings the GPU up from D3cold on
its own, with no stock `nvidia.ko` or nouveau load in the boot: PCIe no-snoop handling during
Devinit, cold clock control (FLLs from their post-POST form), and the memory clock trained up to
P0 from a cold start.

**CUDA with NVIDIA's userspace** (verified). Copy-engine replies identical to stock, CUDA context
creation in about 60 ms, `nvidia-smi` names the card. llama.cpp (built for `sm_61` with CUDA 12.9),
all layers on the GPU, `llama-bench -p 512 -n 128`:

| Model | Size | Prompt t/s | Generation t/s |
|---|---:|---:|---:|
| DeepSeek-R1-Distill-Qwen 1.5B Q8_0 | 1.76 GiB | 892 | 27.1 |
| Ministral-3 3B Q4_K_M | 1.99 GiB | 317 | 17.4 |
| Qwen3 4B Q4_K_M | 2.32 GiB | 254 | 14.5 |

CUDA sees 3840 MiB of VRAM (the GP107 reserve is 256 MiB instead of 512 MiB).

**External display through a Thunderbolt 3 dock** (verified). A native Pascal (EVO) display path,
derived from nouveau (MIT) and labelled as such in the code, not from the 580 binary:
DP AUX and MST sideband EDID, core channel, VBIOS init scripts, DP link training at HBR2 x4,
EDID-driven mode set, single stream through the dock's MST hub, 2560x1440 at 60 and 144 Hz.
A Dell P2725QE on the laptop's USB-C port (DisplayPort alt mode, HBR2 x4) runs at 3840x2160 at
60 Hz (verified 2026-12-07; its EDID has two extension blocks, all of which are read).
KMS goes through upstream's `nvidia_rs_modeset.ko` / `nvidia_rs_drm.ko` with a GP107 branch.
KDE Plasma (KWin, Wayland) used it as the scanout device for the external monitor while the Intel
GPU rendered (KWin's CPU copy path).

**GPU off when idle** (verified). Unbound, the GPU drops to D3cold if `power/control` is `auto`
(the kernel default is `on`; a udev rule for `10de:1c8c` fixes that). On this laptop that took
the idle draw on battery from about 21 W to about 10 W. With `gp107_release_to_d3cold=1` a
release that leaves the clock generators one bit off their cold form is noted instead of keeping
the GPU (FLL state is lost in D3cold anyway).

## Not working or not tested

- Device-to-device memory bandwidth on the cold path is 31 GB/s, against 49 GB/s after a stock
  warm-up. Ruled out so far: FBPA `0x900160` bit 4, `0x900390/0x900394`. Next lead: the memory
  PLL coefficients at P0.
- Hotplug (1 s sink-present poll in `nvidia_rs_modeset`): built, not tested.
- Runtime D3 while the driver stays bound (`gp107_rtd3=1`): built, not tested. With the display
  modules loaded the GPU stays on.
- Suspend/resume, several monitors at once (MST multi-stream), HBR3 (the link is capped at HBR2;
  modes it cannot carry, such as 4K@100, are not offered).
- OpenGL/Vulkan rendering on the NVIDIA GPU, NVENC/NVDEC.

## Trying it

Build as in the upstream README (`make modules`). Load on an unbound GPU (no `nvidia`, `nouveau`):

```sh
sudo insmod nvidia_rs.ko pci_target=0000:01:00.0 runtime_engines=1 bringup=0 \
    gp107_pmu_runtime_clock_control=1 enable_resizable_bar=0 idle_pstate=0 \
    force_pcie_gen=0 gddr5x_timing_profile=0 compat_chardev_major=0 gsp_abi=580 \
    driver_version=580.196.07 strict_version_check=1 gp107_release_to_d3cold=1
```

The device nodes are root-only and named `/dev/nvidia-rs-*`; run CUDA programs through upstream's
`tools/rmapi_namespace_launcher.py`, which presents them as `/dev/nvidia*` in a private namespace.
To run as your user, give the nodes to it for the session (`--user` drops privileges before the
command starts):

```sh
sudo chown "$(id -u):$(id -g)" /dev/nvidia-rs-rmapi-ctl /dev/nvidia-rs-rmapi-gpu0 /dev/nvidia-rs-uvm
sudo python3 tools/rmapi_namespace_launcher.py --gpu-node 0=/dev/nvidia-rs-rmapi-gpu0 \
    --bdf 0=0000:01:00.0 --user "$(id -u):$(id -g)" -- nvidia-smi
```

Release before unloading, and leave the module loaded if the release fails:

```sh
echo 1 | sudo tee /sys/bus/pci/devices/0000:01:00.0/prepare_remove && sudo rmmod nvidia_rs
echo auto | sudo tee /sys/bus/pci/devices/0000:01:00.0/power/control
```

Display only (boot clocks are enough, so `gp107_pmu_runtime_clock_control=0`): load `nvidia_rs`, then
`nvidia_rs_modeset.ko virtual_display=0` and `nvidia_rs_drm.ko modeset=1 fbdev=0 compat_drm_name=0`.
Keep the laptop panel enabled when the compositor adopts the new output. Once a compositor holds
the card, the modules stay loaded until reboot.

## GP107 module parameters added here

| Parameter | Default | Meaning |
|---|---|---|
| `gp107_release_to_d3cold` | off | The GPU is powered off after unload; tolerate FLL differences at release |
| `gp107_rtd3` | off | Allow runtime suspend while bound (experimental, untested) |
| `gp107_cold_fll_unlocked` | on | Clock control starts from FLLs in their cold-POST form |
| `gp107_mclk_cold` | on | Memory state init and P0 training after a cold POST |
| `gp107_display_probe` | off | Bring-up diagnostics for the display path |
| `gp107_fbpa160_bit4`, `gp107_fbpa390_clear` | off | Memory-bandwidth experiments (no effect measured) |
