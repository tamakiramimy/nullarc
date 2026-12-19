# Phoenix 780M integration notes

This branch records the local integration on a Hawk Point 780M with a 2560×1440 DP panel. It includes experimental code, with no firmware, EFI image, personal settings or binary drivers. It is not a release or a combined installer. Keep a separate working boot path. Do not run the register programming tools on an unverified panel.

## Sources and boundaries

* The local build 38 tree combines work from [izerok/nullarc](https://github.com/izerok/nullarc) and the upstream [pull requests](https://github.com/luuumi-dev/nullarc/pulls) for power and memory management (#14, #17, #18, #21, #24), boot recovery (#43), Mesa BO table lifetime (#52) and the power daemon (#53). These are integration changes with overlapping upstream submissions. See the individual sources and their license notices.
* The display code combines #59 with a DP startup path and a three-mode experiment. The optional double-buffer trial derives from [izerok's K8 patch](https://github.com/izerok/k8-tahoe-hackintosh/tree/2a27ca42bf1804fdb5af5afff477ca9aa979d6ca/patches) under LICENSE-K8. The trial defaults to off. The integration branch mirrors the gamma-disabled local build. The focused upstream DP branch retains upstream gamma support.
* The VCN kernel and decoder use a separate [AgnoyZ/nullarc base](https://github.com/AgnoyZ/nullarc/tree/90879ce58b831f42d0105c264a29afa1d05524ba), related to #51. Apply vcn-90879ce.patch at that revision, never on the build 38 tree. It includes fence retirement, sysctl capacity, UMA reservation, VideoToolbox plane alignment and transport changes with tests. stage.cpp uses that tree's ABI. The companion NVMTL bridge in src/nmplugin includes bi-planar import, GPU copies, lifetime tracking and publication ordering. The example configuration records the scheduling flags. Do not mix incompatible kernel ABIs.
* Copilot and Codex assisted with the local changes. The base repository's license split applies. The display and video experiments require independent hardware review.

## Checks

PhxAccel and the DP helper compiled locally. The VCN patch passes git apply --check on the pinned source. The simulated DP test covers a live M/N sample, all nine mode pairs and a stalled frame counter. The initial 144 Hz boot exposed only one mode. The revised mode filter permits up to 0.1% M drift.

After reboot on the integrated Radeon 780M build, macOS System Settings listed 144, 120 and 60 Hz at 2560×1440 with 144 Hz selected. A temporary CoreGraphics mode cycle returned success for each request. The driver validated the OTG frame counter on each switch.

| Requested Hz | Active CoreGraphics Hz | Driver VBL mHz | Horizontal × vertical total |
|---|---|---|---|
| 120 | 120 | 119997 | 2720 × 1525 |
| 60 | 60 | 59950 | 2720 × 1481 |
| 144 | 144 | 144000 | 2640 × 1480 |

The display submission failure counter stayed at zero. VBL values are driver settings, not independent panel measurements. The test ended at 144 Hz. Sleep/wake, long-term stability and other monitors remain untested.

On the integrated driver, the IOSurface probe sampled stale pixels after scheduling in 120/120 frames with publication waiting disabled and 0/120 enabled. Mean scheduling wait increased from 22 to 757 microseconds. Neither run showed stale pixels after completion. This is a visibility diagnostic, not proof of scanout quality.
