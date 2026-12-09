#!/bin/bash
# preproot.sh: build the chagallte (Galaxy Tab S 10.5 LTE, SM-T805, Exynos 5420) iOS 10 eMMC images from a stock
# iPad 4 IPSW (iPad_32bit_10.3.4_14G61_Restore.ipsw, the last 32-bit iOS; rootfs is not encrypted).
#
#   usage: ./preproot.sh <iPad_32bit_10.3.4_14G61_Restore.ipsw> [outdir]      (default outdir: ./out-ios10)
#
# Output (outdir):
#   root10-exy.raw  SYSTEM partition (raw HFS+, ~2.4 GB)  -> fastboot flash system root10-exy.raw
#   var10.simg      USERDATA partition (sparse, journaled HFSX /private/var, Setup/activation skipped)
#                                                         -> fastboot flash userdata var10.simg
#   removed/        files taken out of the stock rootfs (Setup.app, zh-Hant linguistic assets)
#
# Changes made to the stock rootfs:
#   - /etc/fstab: disk0s1 = / (ro), disk0s2 = /private/var (rw); the kernel's eMMC driver publishes
#     SYSTEM as disk0s1 and USERDATA as disk0s2
#   - /Applications/Setup.app removed (crashes on this hardware; the var image carries the purplebuddy /
#     activation bypass instead)
#   - RequiredAssets_zh-Hant.bundle (27 MB) removed: the stock image has ~6 MB free, the GL bundle needs 15 MB
#   - Mali400GLDriverEX.bundle (Mesa Panfrost GL driver for the Mali-T628) installed if GLBUNDLE points at it
#   - optional HDR_PATCH=1: stub FigSampleBufferProcessorCreateForHDR in the dyld shared cache (only needed
#     without a working GL bundle: mediaserverd's HDR warm-up otherwise aborts it)
#
# Environment:
#   GLBUNDLE=<dir>    Mali400GLDriverEX.bundle to install (default: ../../out/ios-gl/Mali400GLDriverEX.bundle
#                     when it exists, i.e. the output of gpu/ios-gl/build.sh in the chagallte workspace)
#   HDR_PATCH=0|1     default 0
#   DMG=<tool>        UDIF -> raw converter: xpwn/Legacy-iOS-Kit `dmg` (default: found in PATH) or dmg2img
#   UD_SECTORS=<n>    USERDATA size in 512-byte sectors (default 24666112 = GPT #21 on chagallte, 12 GiB)
#   MNT=<dir>         mount point base (default /mnt/exy; keep it outside $HOME so file indexers stay away)
#
# Needs: unzip, sudo, Linux hfsplus module, mkfs.hfsplus (hfsprogs), img2simg (android-sdk-libsparse-utils),
#        python3, and `dmg` (xpwn) or dmg2img.
set -euo pipefail

IPSW=${1:?usage: $0 <iPad_32bit_10.3.4_14G61_Restore.ipsw> [outdir]}
OUT=$(mkdir -p "${2:-out-ios10}" && cd "${2:-out-ios10}" && pwd)
HERE=$(cd "$(dirname "$0")" && pwd)
MNT=${MNT:-/mnt/exy}
UD_SECTORS=${UD_SECTORS:-24666112}
HDR_PATCH=${HDR_PATCH:-0}
GLBUNDLE=${GLBUNDLE:-$HERE/../../out/ios-gl/Mali400GLDriverEX.bundle}
IPSW_MD5=0cadbeb281dc07a0c276926619f4f891          # iPad_32bit_10.3.4_14G61_Restore.ipsw (ipsw.me)
SUDO() { sudo /bin/sh -c "$*"; }
log() { printf '\n== %s\n' "$*"; }

cleanup() { SUDO "umount '$MNT/root10' '$MNT/var10' 2>/dev/null || true"; }
trap cleanup EXIT

# ---- 0. tools ----------------------------------------------------------------------------------------------
for t in unzip python3 mkfs.hfsplus img2simg; do
	command -v $t >/dev/null || { echo "missing: $t"; exit 1; }
done
if [ -z "${DMG:-}" ]; then
	if command -v dmg >/dev/null; then DMG=dmg
	elif [ -x "$HOME/exynos5/Legacy-iOS-Kit/bin/linux/x86_64/dmg" ]; then DMG=$HOME/exynos5/Legacy-iOS-Kit/bin/linux/x86_64/dmg
	elif command -v dmg2img >/dev/null; then DMG=dmg2img
	else echo "missing: dmg (xpwn / Legacy-iOS-Kit) or dmg2img"; exit 1; fi
fi

# ---- 1. IPSW sanity -----------------------------------------------------------------------------------------
log "checking $IPSW"
MANIFEST=$(unzip -p "$IPSW" BuildManifest.plist)
grep -q "<string>14G61</string>" <<<"$MANIFEST" || { echo "not a 14G61 (iOS 10.3.4) IPSW"; exit 1; }
grep -q "<string>iPad3,4</string>" <<<"$MANIFEST" || echo "warning: iPad3,4 (iPad 4) not in BuildManifest; continuing"
if [ "${SKIP_MD5:-0}" != 1 ]; then
	sum=$(md5sum "$IPSW" | cut -d' ' -f1)
	[ "$sum" = "$IPSW_MD5" ] || { echo "MD5 $sum != $IPSW_MD5 (corrupt download?) - SKIP_MD5=1 to ignore"; exit 1; }
fi
ROOTDMG=$(unzip -Z1 "$IPSW" | grep -E '^[0-9-]+\.dmg$' | while read -r f; do
	printf '%s %s\n' "$(unzip -Zl "$IPSW" "$f" | awk 'NR==1{print $4}')" "$f"; done | sort -n | tail -1 | cut -d' ' -f2)
echo "rootfs DMG: $ROOTDMG"

# ---- 2. rootfs: UDIF -> raw HFS+ ------------------------------------------------------------------------------
RAW=$OUT/root10-exy.raw
log "extracting + converting rootfs ($DMG)"
unzip -o -q "$IPSW" "$ROOTDMG" -d "$OUT"
rm -f "$RAW"
if [ "$(basename "$DMG")" = dmg2img ]; then "$DMG" -i "$OUT/$ROOTDMG" -o "$RAW"
else "$DMG" extract "$OUT/$ROOTDMG" "$RAW"; fi
rm -f "$OUT/$ROOTDMG"
[[ "$(file "$RAW")" == *"HFS Plus"* ]] || { echo "conversion failed: $(file "$RAW")"; exit 1; }

# ---- 3. rootfs edits -------------------------------------------------------------------------------------------
log "patching rootfs"
SUDO "mkdir -p '$MNT/root10' '$MNT/var10'"
cleanup
SUDO "mount -t hfsplus -o loop,force,rw '$RAW' '$MNT/root10'"
R=$MNT/root10
mkdir -p "$OUT/removed"
printf '/dev/disk0s1 / hfs ro 0 1\n/dev/disk0s2 /private/var hfs rw,nosuid,nodev 0 2\n' \
	| sudo tee "$R/private/etc/fstab" >/dev/null
for p in Applications/Setup.app System/Library/LinguisticData/RequiredAssets_zh-Hant.bundle; do
	if [ -e "$R/$p" ]; then
		SUDO "rm -rf '$OUT/removed/$(basename "$p")' && cp -a '$R/$p' '$OUT/removed/' && rm -rf '$R/$p'"
		echo "removed /$p"
	fi
done
if [ -f "$GLBUNDLE/Mali400GLDriverEX" ]; then
	SUDO "rm -rf '$R/System/Library/Extensions/Mali400GLDriverEX.bundle' && \
	      cp -a '$GLBUNDLE' '$R/System/Library/Extensions/Mali400GLDriverEX.bundle' && \
	      chown -R 0:0 '$R/System/Library/Extensions/Mali400GLDriverEX.bundle'"
	echo "installed GL bundle from $GLBUNDLE"
else
	echo "warning: no GL bundle at $GLBUNDLE (set GLBUNDLE=...): no GPU acceleration"
fi
if [ "$HDR_PATCH" = 1 ]; then
	# FigSampleBufferProcessorCreateForHDR (14G61 armv7s cache offset 0x309e59f8) -> movs r0,#0; subs r0,#1; bx lr
	SUDO "python3 - '$R/System/Library/Caches/com.apple.dyld/dyld_shared_cache_armv7s' <<'EOF'
import sys
f = open(sys.argv[1], 'r+b'); f.seek(0x309e59f8); o = f.read(6)
if o == bytes.fromhex('002001387047'): print('HDR stub already present')
elif o != bytes.fromhex('f0b503af85b0'): sys.exit('HDR patch: unexpected bytes ' + o.hex())
else: f.seek(0x309e59f8); f.write(bytes.fromhex('002001387047')); print('HDR stub applied')
EOF"
fi
SUDO "sync"
df -h "$R" | tail -1
VAR_SKEL=$OUT/var-skel
SUDO "rm -rf '$VAR_SKEL' && cp -a '$R/private/var' '$VAR_SKEL'"
SUDO "umount '$R'"

# ---- 4. USERDATA (/private/var) ------------------------------------------------------------------------------
log "building USERDATA ($((UD_SECTORS / 2048)) MiB HFSX, journaled)"
rm -f "$OUT/var10.raw"
truncate -s $((UD_SECTORS * 512)) "$OUT/var10.raw"
mkfs.hfsplus -s -J -v Data "$OUT/var10.raw" >/dev/null
SUDO "mount -t hfsplus -o loop,force,rw '$OUT/var10.raw' '$MNT/var10'"
SUDO "cp -a '$VAR_SKEL/.' '$MNT/var10/' && python3 '$HERE/tools/chagallte/mkvar10.py' '$MNT/var10' && sync"
SUDO "umount '$MNT/var10' && rm -rf '$VAR_SKEL'"
img2simg "$OUT/var10.raw" "$OUT/var10.simg"
rm -f "$OUT/var10.raw"

log "done"
ls -la "$RAW" "$OUT/var10.simg"
echo "flash from lk2nd fastboot:  fastboot flash system $RAW && fastboot flash userdata $OUT/var10.simg"
