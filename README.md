# iOS on iPod nano

![Screenshot of iOS on iPod nano](resources/iOS-on-iPod-nano.png)

Say hello to the world’s lightest iOS device at just 31 grams. When running iPhone OS 1 up to iOS 10, iPod nano 7th generation transforms into an entirely different class of device, letting you take iconic iOS apps and games wherever you go. iOS on iPod nano supports GPU acceleration with OpenGL ES 1.1, multi-touch, storage, audio, microphone, accelerometer, and USB.

Contributions are welcome! See [Contributing to iOS on iPod nano](#contributing-to-ios-on-ipod-nano), join the [iOS and NanoApps Discord](https://discord.gg/Er3KJwaCMg), and share your setup on [r/ipod](https://www.reddit.com/r/ipod/).

## iOS 10 on Samsung Galaxy Tab S 10.5 LTE (chagallte, SM-T805, Exynos 5420)

This tree also builds the kernel for the `EXYNOS5420_CHAGALL` board: iOS 10.3.4 from the iPad 4 IPSW running on
the Tab S with touch, buttons, Mali-T628 GPU (Mesa Panfrost), audio, battery, RTC, accelerometer and Wi-Fi.
The kernel is never flashed. lk2nd (Exynos 5420 port) sits in BOOT, and every iOS boot
is a `fastboot boot`. Android's SYSTEM and USERDATA partitions are replaced by the iOS rootfs and `/var`.

Paths below beginning with `ios/` are relative to the chagallte workspace this repository is checked out in
(`ios/ext/iOSOniPodNano`). That workspace holds the Linux build wrapper, the toolchain and the boot-image packager.

### Compiling

Requirements (Linux host): clang 21, GNU make, python3. The toolchain in `ios/work/xnubuild/tc/` comes from an
Ubuntu trusty chroot: `ld64-274.2`, `mig`/`migcom`, `kextsymboltool`, `setsegname` and `unifdef`, plus the
`xcrun`/`clang` wrappers that map Apple flags onto host clang.

1. Kernel:

   ```sh
   cd ios
   work/xnubuild/build.sh EXYNOS5420_CHAGALL DEVELOPMENT
   # -> work/xnubuild/out/EXYNOS5420_CHAGALL/obj/DEVELOPMENT_ARM_EXYNOS5420_CHAGALL/mach_kernel
   #    (log: work/xnubuild/out/EXYNOS5420_CHAGALL/build.log)
   ```

   Make does not track flag changes. After you edit the wrappers, delete the `*.o`/`*.cpo` files under `out/`.

2. Boot image. This wraps the kernel with the DeviceTree, boot-args, the trampoline, the cpu1mon USB debug monitor,
   and the Bluetooth/Wi-Fi firmware:

   ```sh
   python3 tools/mkxnu5420_nano.py --args "-v cpus=1 debug=0x8 ios_ver=10" -o out/nano.bin
   # -> out/nano-boot.img (Android boot image for lk2nd)
   ```

   Useful boot-args:
   - `cpus=1|3`: `cpus=3` reaches the Home screen but is still experimental.
   - `exy_wifi=1`: starts the BCM4354 driver.

3. GL driver (optional, needed for GPU acceleration). This builds `Mali400GLDriverEX.bundle` from `ios/gpu/ios-gl`
   against the cross-built Mesa in `ios/gpu/build-ios9`:

   ```sh
   gpu/ios-gl/build.sh      # -> out/ios-gl/Mali400GLDriverEX.bundle
   ```

### Preparing the rootfs

`preproot.sh` turns a stock iPad 4 IPSW into the two eMMC images. You need
`iPad_32bit_10.3.4_14G61_Restore.ipsw` (MD5 `0cadbeb281dc07a0c276926619f4f891`); its rootfs is not encrypted.

```sh
# needs: sudo, hfsplus kernel module, hfsprogs (mkfs.hfsplus), img2simg, unzip, python3,
#        and xpwn's `dmg` (or Legacy-iOS-Kit's copy) or dmg2img
GLBUNDLE=../../out/ios-gl/Mali400GLDriverEX.bundle ./preproot.sh iPad_32bit_10.3.4_14G61_Restore.ipsw out-ios10
```

It produces:

- `out-ios10/root10-exy.raw` (SYSTEM): the stock rootfs with these changes:
  - `/etc/fstab` set to `disk0s1` = `/` read-only and `disk0s2` = `/private/var`.
  - `Setup.app` removed.
  - The zh-Hant linguistic assets removed, to make room.
  - The GL bundle installed.
- `out-ios10/var10.simg` (USERDATA): a journaled HFSX `/var` seeded from the rootfs, with Setup and activation
  pre-completed (`tools/chagallte/mkvar10.py`).
- `out-ios10/removed/`: the files taken out of the rootfs.

`HDR_PATCH=1` stubs `FigSampleBufferProcessorCreateForHDR` in the dyld cache. You only need it when running
without the GL bundle (mediaserverd aborts otherwise).

### Installing

Installing replaces Android SYSTEM and USERDATA. Back up anything you need first.

1. Flash lk2nd to BOOT from download mode (Vol- + Home + Power, then Vol+):

   ```sh
   heimdall flash --BOOT lk2nd.img        # lk2nd built for chagalllte
   ```

   The tab reboots into lk2nd fastboot. Check it with `fastboot devices`.

2. Write the iOS images from lk2nd:

   ```sh
   fastboot flash system   out-ios10/root10-exy.raw    # ~140 s
   fastboot flash userdata out-ios10/var10.simg         # wipes Android userdata
   ```

3. Boot iOS. The kernel is not flashed, so lk2nd stays in BOOT:

   ```sh
   fastboot boot out/nano-boot.img
   ```

   The Home screen appears after about 75-110 s. `ios/work/nanoboot.sh` does the same boot and also pulls the
   kernel log over USB through cpu1mon:

   ```sh
   PANEL=on IMG=out/nano-boot.img work/nanoboot.sh mylog     # -> work/mylog.log
   ```

   Live debugging: `python3 ~/exynos5/cpu1mon/host/mon.py status|log|fb|tap|key|screen on|reboot bootloader`.

To go back to Android, flash stock `system` from lk2nd, then flash stock `boot.img` with heimdall from download
mode. Charging works only under stock Android for now. Download mode does not reset the MUIC USB path, so after an
iOS run go through lk2nd before using heimdall.

## Installing iOS on iPod nano

1. [Install the latest version of NanoApps](https://github.com/nfzerox/NanoApps#download-and-install-nanoapps) on iPod nano.
2. Download [xnu_ios.bin](https://github.com/nfzerox/iOSOniPodNano/releases/latest/download/xnu_ios.bin) and your favorite iOS release: [iPhone OS 2](https://github.com/nfzerox/iOSOniPodNano/releases/latest/download/iOS_2.zip), [iPhone OS 3 (recommended)](https://github.com/nfzerox/iOSOniPodNano/releases/latest/download/iOS_3.zip), [iOS 4.2.1](https://github.com/nfzerox/iOSOniPodNano/releases/latest/download/iOS_4.zip), [iOS 4.3.5](https://github.com/nfzerox/iOSOniPodNano/releases/latest/download/iOS_4_3_5.zip), [iOS 5](https://github.com/nfzerox/iOSOniPodNano/releases/latest/download/iOS_5.zip), or [iOS 6](https://github.com/nfzerox/iOSOniPodNano/releases/latest/download/iOS_6.zip), then unzip it.
3. Copy [xnu_ios.bin](https://github.com/nfzerox/iOSOniPodNano/releases/latest/download/xnu_ios.bin) and the unzipped `iOS *.img` file into the "iOS" folder at the top level of your iPod's disk, then safely eject your iPod.
4. Open the iOS app on iPod nano, choose a version of iOS, and tap Boot.

Note: When upgrading to a new release, always update [NanoApps](https://github.com/nfzerox/NanoApps/releases/latest/download/NanoApps-disk.zip), [xnu_ios.bin](https://github.com/nfzerox/iOSOniPodNano/releases/latest/download/xnu_ios.bin), and [iOS images](https://github.com/nfzerox/iOSOniPodNano/releases) together.

## Frequently Asked Questions

### Which iOS version should I install?

iPhone OS 3 and iPhone OS 2 are recommended for optimal performance. iOS 4 up to iOS 6 trades performance for app compatibility. These releases are available as [direct downloads](https://github.com/nfzerox/iOSOniPodNano/releases).

iOS 7 up to iOS 10 are very slow on 64 MB of RAM, and are provided for hobbyists to experiment with. iPhone OS 1 currently exhibits graphical corruption issues. As a result, these releases don't currently have direct downloads, and you can [install them from source](#installing-ios-on-ipod-nano-from-source).

### Can I install multiple iOS versions at the same time?

Yes. All iOS releases share the same [xnu_ios.bin](https://github.com/nfzerox/iOSOniPodNano/releases/latest/download/xnu_ios.bin) kernel file, and you can place multiple `iOS *.img` files inside the "iOS" folder at the top level of your iPod's disk, like this:

```
iPod Disk/
├── Apps/
├── Data/
└── iOS/
    ├── xnu_ios.bin
    └── iOS *.img
    └── iOS *.img
    └── iOS *.img
└── Library/
```

You can switch between them from the iOS app on your iPod, and configure options such as Auto-Boot, or optional CPU Overclocking in Boot Settings.

### How do I adjust overclocking, app scaling, or other iPod nano settings?

By default, iOS runs at stock 342 MHz for maximum stability. If you want extra performance, open iOS > Boot Settings > CPU Overclock, and choose 532 MHz or 684 MHz. If you experience freezes or panics, switch back to 342 MHz.

When an app or game looks clipped or needs a different fit, use Settings > Zoom to switch between Automatic, Adaptive, Scale to Fill, Scale to Fit, and Stretch to Fill. To use Slide to Unlock, turn off Settings > Advanced > Skip Lock. When Auto Boot is on, hold Volume Up as soon as the Apple logo appears to boot into nanoOS instead of iOS.

### My iPod nano is stuck on the Apple logo after installing an earlier release of iOS on iPod nano. How do I recover it?

Earlier releases of iOS on iPod nano may cause a small number of iPod nano 7th generation (2012) units to get stuck on the Apple logo during boot. This issue is resolved in the current release, and affected devices can be recovered while preserving media and data.

To get started, connect your iPod nano to your Mac or Linux PC using a [Lightning to USB-A Cable](https://www.apple.com/shop/product/muqw3am/a/lightning-to-usb-cable-1-m) (with a [USB-C to USB-A Adapter](https://www.apple.com/shop/product/mw5l3am/a/usb-c-to-usb-adapter) if your computer only has USB-C ports). Then open Terminal, run the commands below, and follow the on-screen instructions.

```sh
git clone https://github.com/nfzerox/iOSOniPodNano.git
cd iOSOniPodNano
./start unbrick
```

### I ran into a crash, bug, or other issue. What should I do?

First, update to the latest version of iOS on iPod nano, and [check existing issues on Github](https://github.com/nfzerox/iOSOniPodNano/issues?q=is%3Aissue). If issues remain, point [Codex](https://chatgpt.com/codex), [Antigravity](https://antigravity.google), or [Claude Code](https://claude.com/product/claude-code) at this repository and ask it to diagnose live and fix the issue. Because many issues are specific to your setup or the apps and games you want to run, this is usually the fastest way to troubleshoot.

If you find a fix, please [open a pull request](https://github.com/nfzerox/iOSOniPodNano/pulls). If you don't have access to a frontier coding agent, ask for help in the [iOS and NanoApps Discord](https://discord.gg/Er3KJwaCMg) or [create a new issue on Github](https://github.com/nfzerox/iOSOniPodNano/issues).

## Installing iOS on iPod nano from source

Power users and developers can install and run iOS on iPod nano from source, customize partition sizes, or test in the NanoEmu emulator. To get started, open Terminal on Mac and run:

```sh
git clone https://github.com/nfzerox/iOSOniPodNano.git
cd iOSOniPodNano
./start
```

## Contributing to iOS on iPod nano

All contributions are welcome! A physical iPod nano is recommended for hardware qualification, performance tuning and driver bringup, but is not required to contribute! Run `./start` and start iOS in the NanoEmu emulator, and press `h` for home, or `p` for power.

Good places to start include:
- Support video playback, deep sleep and wake, and radio
- Performance optimizations, especially for iOS 7 and later
- Expand GLES 2.0 coverage to support more apps and games
- Fix layout issues when running apps at the iPod nano display size
- Improve Bluetooth compatibility with headphones, speakers, and Internet Sharing
- Support accessories such as Lightning headphones, USB adapters, docks, and more
- Support installing and developing iOS on iPod nano when using Windows and Linux

## Technical Overview

Bringing iPhone OS 1 through iOS 10 to the iPod nano 7th generation builds on [xnu-hd2](https://github.com/Garysss123/xnu-hd2), adapting its ARM XNU kernel to the iPod nano SoC using the hardware documentation from [NanoOS](https://github.com/j-w-i/NanoOS) and an initial QEMU emulator from [NanoEmu](https://github.com/tenspav/NanoEmu) (forked into [third_party/NanoEmu](third_party/NanoEmu)). On real hardware, the on-device iOS NanoApp and optional `silver_resident` auto-boot plugin hand off directly to a lightweight [XNU bundle loader](n31/xboot/pack_bundle.py), locating `/iOS/iOS <version>.img` extents on either HFS+ or FAT32 formatted iPods without modifying the RetailOS system partition.

Rather than maintaining ten separate kernels, the iOS 4-era XNU kernel from [xnu-hd2](https://github.com/Garysss123/xnu-hd2) is stretched in both directions, down to iPhone OS 1's legacy Mach and IOKit conventions, and up through iOS 10's newer syscalls, Mach VM flags, IOSurface semantics, and dyld shared cache interfaces. Each release pairs this unified kernel with a stock Apple userland assembled by [per-version rootfs builders](n31/tools) from the matching iPod touch or iPhone IPSW of that era.

Because iPod nano only has 64 MB of RAM, an in kernel [LZ4 memory compressor](xnu/osfmk/vm/n31_zpager.c) works alongside aggressive LaunchDaemon trimming to yield roughly 80 MB of effective memory, which gets close enough to the 128 MB iPod touch 1st and 2nd generation for full iOS userlands to stay responsive. Storage runs directly on internal flash through a [custom NAND driver](xnu/iokit/Drivers/KernelBuiltIn/ARM/AppleARMPlatform/n31_nand.c) and [block device layer](xnu/iokit/Drivers/KernelBuiltIn/ARM/AppleARMPlatform/N31BlockDev.cpp) with DMA pipelining and persistent writes.

Graphics acceleration takes advantage of a happy coincidence: iPod nano carries the same PowerVR MBX Lite GPU as the iPod touch 2nd generation. Through iOS 4.2.1, Apple's native OpenGL ES 1.1 userland driver runs directly over our [MBX hardware driver](xnu/iokit/Drivers/KernelBuiltIn/ARM/AppleARMPlatform/n31_mbx_hw.c), [IOKit accelerator](xnu/iokit/Drivers/KernelBuiltIn/ARM/AppleARMPlatform/AppleMBXDevice.cpp), and [zero-copy MIPI-DSI display pipeline](xnu/iokit/Drivers/KernelBuiltIn/ARM/AppleARMPlatform/IOS7LeoDisplay.cpp). From iOS 4.3 through iOS 10, an [OpenGL ES 2.0 translation shim](n31/tools/n31_gles2_mbx.c) wraps that same native GLES 1.1 driver so newer versions of SpringBoard and apps remain hardware-accelerated.

Board peripherals are wired into standard iOS subsystems across releases: [multi-touch](xnu/iokit/Drivers/KernelBuiltIn/ARM/AppleARMPlatform/n31_touch_transport.c), [PMU, backlight, RTC, buttons, and accelerometer](xnu/iokit/Drivers/KernelBuiltIn/ARM/AppleARMPlatform/N31PMU.cpp), [audio DAC, microphone, and Bluetooth](xnu/iokit/Drivers/KernelBuiltIn/ARM/AppleARMPlatform/N31Peripherals.cpp) backed by a [BSD/kernel-control UART transport](xnu/bsd/kern/n31_bt_bsd.c) and automatic [Bluetooth firmware extraction](n31/tools/extract_bt_firmware.py) from the connected iPod, plus [DWC2 USB gadget and USBMux](xnu/bsd/kern/n31_usbmux.c). On the userland side, a lightweight [UIKit and SpringBoard adapter](n31/tools/n31_ui_tweak.c) adapts the iOS user interface, keyboard, and per-app Zoom settings onto the 240×432 display, while an [mbedTLS SecureTransport shim](n31/tools/n31_tlsfix.c) brings modern TLS 1.2/1.3 HTTPS to classic releases.

## Credits

iOS on iPod nano is made possible with the culmination of these community research and projects combined with recent advances in agentic coding:

- [xnu-hd2](https://github.com/Garysss123/xnu-hd2) provides the upstream ARM XNU kernel port, IOKit display and HID architecture that this port adapts to iPod nano.
- [NanoEmu](https://github.com/tenspav/NanoEmu) provides the QEMU-based iPod nano emulator and PowerVR MBX Lite software rasterizer used for development and testing.
- [NanoOS](https://github.com/j-w-i/NanoOS) documents the iPod nano hardware registers, display, touch, audio, PMU, and flash interfaces.
- [FreeMyiPod U-Boot](https://github.com/freemyipod/u-boot) provides the U-Boot bootloader used for DFU kernel loading.
- [NanoApps](https://github.com/nfzerox/NanoApps) provides the homebrew runtime used to chainload directly into the XNU bundle loader.