#!/usr/bin/env python3
"""Host-only build of the TB375FC stage0 diagnostic chain-loader boot candidate.

stage0 is entered by LK as a Linux arm64 Image, copies the unmodified LOS Image
embedded at +2 MiB back to the load base (TB375FC's GenieZone/MKP platform expects
the kernel there), optionally records entry state into FDT /chosen
("tb375fc,stage0"), and enters Linux at the load base. This script builds stage0, unit-tests its FDT edit against the real
device FDT, embeds the LOS kernel from the given boot backup and produces an
UNSIGNED OFFLINE boot candidate via bin/ipados-boot-v4-check.py.

No adb/fastboot, no device writes. Output is not approved for flashing.
"""
import argparse
import gzip
import hashlib
import json
import os
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
WORK = ROOT / 'work'
SRC = ROOT / 'stage0'
TOOLS = WORK / 'sources/aosp-mkbootimg'
DEFAULT_SOURCE = ROOT.parent / '.local/postinstall/root-gapps/post-root-backup/boot_a.img'
DEFAULT_FDT = WORK / 'evidence/20261105T073419Z/fdt.dtb'
LINUX_OFFSET = 0x200000
# M3 UFS root: boot_a is LUN2 LBA 200704 (4 KiB blocks, sysfs start 1605632 x 512 B), 16384 blocks.
UFS_ROOT_OFFSET = 59 << 20
UFS_ROOT_LBA = 200704 + UFS_ROOT_OFFSET // 4096
UFS_ROOT_BLOCKS = 1024
# mrdump (sdc81): LUN2 LBA 31170552, 65536 blocks (256 MiB). Root images there are written from
# Android (bin/tb375fc-mrdump-root.py); user-approved place for a larger root (2026-11-08).
MRDUMP_LBA = 62410744
MRDUMP_BLOCKS = 65536
# super (sdc79, LUN2 LBA 444416, 9 GiB): its unallocated tail from 4 GiB in, up to 5 GiB (user-approved
# 2026-11-08; bin/tb375fc-mrdump-root.py --super writes it after checking lpdump and the OTA state).
SUPER_ROOT_LBA = 45633528   # tb_ipados start (this device, 64 GiB partition)
SUPER_ROOT_BLOCKS = (64 << 30) // 4096
# From the device's LK log: kernel @ 0x40000000, DTB @ 0x47c80000.
DTB_DISTANCE = 0x47c80000 - 0x40000000
TARGET_CFLAGS = [
    '--target=aarch64-none-elf', '-ffreestanding', '-fno-builtin', '-nostdlib',
    '-mgeneral-regs-only', '-mstrict-align', '-fno-vectorize', '-fno-slp-vectorize',
    '-fno-pic', '-mcmodel=small', '-fno-stack-protector', '-fno-unwind-tables',
    '-fno-asynchronous-unwind-tables', '-O2', '-Wall', '-Wextra', '-Werror',
]


def run(args, **kw):
    return subprocess.run([str(a) for a in args], check=True, capture_output=True, **kw)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def image_header(raw):
    if len(raw) < 64 or raw[56:60] != b'ARM\x64':
        raise ValueError('Not an arm64 Linux Image')
    text_offset, image_size, flags = struct.unpack_from('<QQQ', raw, 8)
    return text_offset, image_size, flags


PARAM_MAGIC = struct.pack('<Q', 0x3053303542335442)


def build_stage0(out, variant, xnu_checkpoint=1, next_hook=False, xnu_rtclock=False, display_snapshot=False, display_readprobe=False, xnu_ufs_ro=False, xnu_key=False, wdt=0, hang_test=False, display_test=False, display_console=False, ufs_root=False, ufs_root_window=None, memory_high=False, ramdisk1=False, display_video=False, smp=0, touch_probe=False, touch=False):
    """Returns (flat binary, memory footprint including bss/stack)."""
    objs = []
    defines = ['-DSTAGE0_RECORD'] if variant == 'record' else []
    if variant.startswith(('ufs-ro', 'ufs-hce', 'ufs-link')):
        defines += ['-DSTAGE0_UFS_RO']
    if '-qemu' in variant:
        defines += ['-DSTAGE0_UFS_QEMU']
    if variant == 'ufs-ro-qemu-disabled':
        defines += ['-DUFS_QEMU_DISABLED']
    if variant.startswith(('ufs-hce','ufs-link')) and '-qemu' in variant and not variant.endswith('-live'):
        defines += ['-DUFS_QEMU_COLD']
    if variant.startswith(('ufs-hce','ufs-link')) and variant.endswith('-profile'):
        defines += ['-DUFS_HCE_REQUIRE_MTK_PROFILE']
    if variant.startswith(('ufs-hce-bypass','ufs-link')):
        defines += ['-DUFS_HCE_BYPASS']
    if variant.startswith('ufs-link'):
        defines += ['-DUFS_LINK_PROBE']
    if variant.startswith('ufs-link-reset'):
        defines += ['-DUFS_DEVICE_RESET']
    if variant.startswith('ufs-link-reset-read'):
        defines += ['-DUFS_COLD_READ']
    if variant.startswith('ufs-link-reset-read-m1'):
        defines += ['-DUFS_M1A']
    if variant.startswith('ufs-link-reset-read-m1b'):
        defines += ['-DUFS_M1B', '-DXNU_BOOT', f'-DXNU_CHECKPOINT={xnu_checkpoint}']
        names_xnu = True
    else:
        names_xnu = False
    if xnu_rtclock:
        if not names_xnu or xnu_checkpoint != 0:
            raise ValueError('rtclock return requires M1b checkpoint 0')
        defines += ['-DSTAGE0_XNU_RTCLOCK']
    if display_snapshot and display_readprobe:
        raise ValueError('choose display snapshot or readprobe, not both')
    if display_snapshot or display_readprobe:
        if not names_xnu or not xnu_rtclock or next_hook:
            raise ValueError('display reads require isolated M1b rtclock, no debug next-hook')
        defines += ['-DSTAGE0_DISPLAY_SNAPSHOT']
    if xnu_ufs_ro:
        if not names_xnu or not xnu_rtclock or next_hook or display_snapshot or display_readprobe:
            raise ValueError('XNU UFS read-only requires isolated M1b rtclock')
        defines += ['-DSTAGE0_XNU_UFS_RO']
    if xnu_key:
        if not names_xnu or not xnu_rtclock or next_hook or xnu_ufs_ro or display_snapshot or display_readprobe:
            raise ValueError('M2b key requires isolated rtclock without other new peripherals')
        defines += ['-DSTAGE0_XNU_KEY']
    if wdt:
        if not names_xnu or not 2 <= wdt <= 31:
            raise ValueError('--wdt needs an XNU variant and 2..31 seconds')
        defines += [f'-DSTAGE0_WDT={wdt}u']
    if hang_test:
        if not wdt:
            raise ValueError('--hang-test needs --wdt')
        defines += ['-DSTAGE0_HANG_TEST']
    if display_test:
        if not wdt:
            raise ValueError('--display-test needs --wdt')
        defines += ['-DSTAGE0_DISPLAY_TEST']
    if os.environ.get('STAGE0_UEFI'):
        # UniXNU route: payload entry 'uefi' (Mu FD) instead of the XNU kernel; needs --wdt
        if not wdt:
            sys.exit('STAGE0_UEFI needs --wdt: the watchdog is the only way back from UEFI')
        defines += ['-DSTAGE0_UEFI']
    if touch:
        if not wdt or touch_probe:
            raise ValueError('--touch needs --wdt and excludes --touch-probe')
        defines += ['-DSTAGE0_TOUCH_PROBE', '-DSTAGE0_TOUCH_NOPOLL']
    if touch_probe:
        if not wdt:
            raise ValueError('--touch-probe needs --wdt')
        defines += ['-DSTAGE0_TOUCH_PROBE'] + ([f"-DSTAGE0_TOUCH_STEPS={os.environ['STAGE0_TOUCH_STEPS']}"] if os.environ.get('STAGE0_TOUCH_STEPS') else [])
    if smp:
        if not wdt:
            raise ValueError('--smp needs --wdt')
        if not 2 <= smp <= 8:
            raise ValueError('--smp takes 2..8 (cpu@0..3 A510, cpu@4..7 A715; MAX_CPUS=8)')
        defines += [f'-DSTAGE0_SMP={smp}']
    if ufs_root:
        if not xnu_ufs_ro:
            raise ValueError('--ufs-root needs --xnu-ufs-ro')
        lba, blocks = ufs_root_window or (UFS_ROOT_LBA, UFS_ROOT_BLOCKS)
        defines += ['-DSTAGE0_UFS_ROOT', f'-DSTAGE0_UFS_ROOT_LBA={lba}u', f'-DSTAGE0_UFS_ROOT_BLOCKS={blocks}u']
    if os.environ.get('STAGE0_IDENTITY'):
        # Darwin identity header (bin/tb375fc-identity-header.py, a build product with Apple data)
        defines += [f'-DSTAGE0_IDENTITY_H="{os.environ["STAGE0_IDENTITY"]}"']
    if display_video:
        if not display_console:
            raise ValueError('--display-video goes with --display-console (it prepares the layer)')
        defines += ['-DSTAGE0_DISPLAY_VIDEO']
    if memory_high:
        defines += ['-DSTAGE0_XNU_MEMORY_HIGH']
    if ramdisk1:
        if not ufs_root:
            raise ValueError('--ramdisk1 needs a UFS root (the payload image becomes /dev/md1 beside it)')
        defines += ['-DSTAGE0_RAMDISK1']
    if display_console:
        if not wdt:
            raise ValueError('--display-console needs --wdt')
        # console ring for stage0's postmortem log; STAGE0_POSTMORTEM_RING=<pa> to try another place
        defines += ['-DSTAGE0_DISPLAY_CONSOLE', '-DSTAGE0_POSTMORTEM_RING=' + os.environ.get('STAGE0_POSTMORTEM_RING', '0x4bff0000') + 'ul']
    if display_readprobe:
        defines += ['-DSTAGE0_DISPLAY_READPROBE']
    if next_hook:
        defines += ['-DSTAGE0_NEXT_HOOK']
    if variant.startswith('ufs-link') and variant.endswith('-bad-get'):
        defines += ['-DUFS_LINK_QEMU_BAD_GET']
    names = ['start.S', 'stage0.c']
    if variant.startswith('ufs-ro'):
        names += ['ufs_ro.c']
    if variant.startswith(('ufs-hce','ufs-link')):
        names += ['ufs_hce.c']
    if variant.startswith('ufs-link'):
        names += ['ufs_link.c']
    if variant.startswith('ufs-link-reset'):
        names += ['ufs_reset.c']
    if variant.startswith('ufs-link-reset-read'):
        names += ['ufs_ro.c']
    if names_xnu:
        names += ['xnu_boot.c']
        if xnu_checkpoint in (51, 21) or xnu_rtclock:
            names += ['gic_return.c']
    if xnu_key:
        names += ['key_ro.c']
    if wdt:
        names += ['wdt.c']
    if display_test or display_console:
        names += ['display_test.c']
    if touch_probe or touch:
        names += ['touch_probe.c', 'nvt/NvtProtocol.c']
    if display_snapshot or display_readprobe:
        names += ['display_snapshot.c']
    if display_readprobe:
        names += ['display_readprobe.c']
    if '-qemu' in variant:
        names += ['ufs_qemu.c']
    for name in names:
        obj = out / (name.replace('/', '_') + '.o')
        extra = ['-I', SRC / 'nvt'] if name.startswith('nvt/') else []
        run(['clang', *TARGET_CFLAGS, *defines, *extra, '-c', SRC / name, '-o', obj])
        if name in ('display_snapshot.c', 'display_readprobe.c'):
            relocations = run(['llvm-readelf', '-r', obj]).stdout.decode()
            if 'R_AARCH64_ABS' in relocations:
                raise ValueError('display snapshot contains absolute data pointers; stage0 relocates')
        objs.append(obj)
    elf = out / 'stage0.elf'
    run(['ld.lld', '-nostdlib', '-static', '-T', SRC / 'link.ld', *objs, '-o', elf])
    relocs = run(['llvm-readelf', '-r', elf]).stdout.decode()
    undefined = run(['llvm-nm', '-u', elf]).stdout.decode().split()
    disasm = run(['llvm-objdump', '-d', elf]).stdout.decode()
    simd = [l for l in disasm.splitlines() if any(f' {r}' in l for r in ('q0', 'q1', 'v0.', 'v1.', 'd0,'))]
    if 'no relocations' not in relocs or undefined or simd:
        raise ValueError(f'stage0 link check failed: relocs/undefined/simd {undefined} {simd[:3]}')
    expected_smc=variant in ('ufs-link-reset','ufs-link-reset-read','ufs-link-reset-read-m1a','ufs-link-reset-read-m1b')
    if ('smc\t#0' in disasm or 'smc\t#0x0' in disasm) != expected_smc:
        raise ValueError('secure reset instruction presence does not match physical-only variant')
    (out/'stage0-disassembly.txt').write_text(disasm)
    binary = out / 'stage0.bin'
    run(['llvm-objcopy', '-O', 'binary', elf, binary])
    data = binary.read_bytes()
    syms = dict(l.split()[::-2] for l in run(['llvm-nm', elf]).stdout.decode().splitlines()
                if len(l.split()) == 3)
    footprint = int(syms['_end'], 16)
    if footprint > LINUX_OFFSET or data.count(PARAM_MAGIC) != 1:
        raise ValueError('stage0 too large or parameter block not unique')
    return data, footprint


def host_fdt_test(out, fdt):
    exe = out / 'fdt_host_test'
    run(['clang', '-O2', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
         SRC / 'stage0.c', SRC / 'fdt_host_test.c', '-o', exe])
    results = {}
    edited = out / 'host-test-edited.dtb'
    p = subprocess.run([exe, fdt, edited, '0'], capture_output=True)
    results['records_on_real_fdt'] = p.returncode == 0
    a = run(['dtc', '-q', '-I', 'dtb', '-O', 'dts', fdt]).stdout.decode().splitlines()
    b = run(['dtc', '-q', '-I', 'dtb', '-O', 'dts', edited]).stdout.decode().splitlines()
    added = [l for l in b if l not in a]
    results['only_stage0_property_added'] = (len(b) == len(a) + 1 and len(added) == 1
                                             and 'tb375fc,stage0 = <0x53304431 0x01 0x11' in added[0])
    again = out / 'host-test-again.dtb'
    p = subprocess.run([exe, edited, again, '0'], capture_output=True)
    results['second_run_refused_unchanged'] = p.returncode == 4 and again.read_bytes() == edited.read_bytes()
    noroom = out / 'host-test-noroom.dtb'
    end_on_page = (0x1000 - (fdt.stat().st_size % 0x1000)) % 0x1000
    p = subprocess.run([exe, fdt, noroom, format(end_on_page, 'x')], capture_output=True)
    results['no_room_refused_unchanged'] = p.returncode == 5 and noroom.read_bytes() == fdt.read_bytes()
    padded = out / 'host-test-padded-input.dtb'
    run(['dtc', '-q', '-I', 'dtb', '-O', 'dtb', '-p', '4096', '-o', padded, fdt])
    padded_out = out / 'host-test-padded-edited.dtb'
    p = subprocess.run([exe, padded, padded_out, '0'], capture_output=True)
    pa = run(['dtc', '-q', '-I', 'dtb', '-O', 'dts', padded]).stdout.decode().splitlines()
    pb = run(['dtc', '-q', '-I', 'dtb', '-O', 'dts', padded_out]).stdout.decode().splitlines()
    results['uses_free_space_without_growth'] = (
        p.returncode == 0 and padded_out.stat().st_size == padded.stat().st_size
        and len(pb) == len(pa) + 1 and len([l for l in pb if l not in pa]) == 1)
    bad = out / 'host-test-bad-input.dtb'
    bad.write_bytes(b'\0' * 64)
    p = subprocess.run([exe, bad, out / 'host-test-bad-output.dtb', '0'], capture_output=True)
    results['bad_magic_refused_unchanged'] = p.returncode == 1
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=DEFAULT_SOURCE)
    parser.add_argument('--fdt', type=Path, default=DEFAULT_FDT, help='real device FDT for host test')
    parser.add_argument('--out', required=True, type=Path, help='new host directory')
    parser.add_argument('--variant', choices=['record', 'reloc', 'ufs-ro', 'ufs-ro-qemu', 'ufs-ro-qemu-disabled',
                        'ufs-hce', 'ufs-hce-qemu', 'ufs-hce-qemu-live', 'ufs-hce-qemu-profile',
                        'ufs-hce-bypass', 'ufs-hce-bypass-qemu', 'ufs-hce-bypass-qemu-live',
                        'ufs-hce-bypass-qemu-profile', 'ufs-link', 'ufs-link-qemu',
                        'ufs-link-qemu-live','ufs-link-qemu-bad-get',
                        'ufs-link-reset','ufs-link-reset-qemu','ufs-link-reset-qemu-live',
                        'ufs-link-reset-qemu-bad-get','ufs-link-reset-read',
                        'ufs-link-reset-read-qemu','ufs-link-reset-read-qemu-live',
                        'ufs-link-reset-read-m1a','ufs-link-reset-read-m1a-qemu',
                        'ufs-link-reset-read-m1a-qemu-live',
                        'ufs-link-reset-read-m1b','ufs-link-reset-read-m1b-qemu'], default='record',
                        help='reloc: copy and enter LOS; record: also record entry state; '
                             'ufs-ro: fixed TB375FC read-only UFS probe; '
                             'ufs-hce: no-DMA host-enable probe; '
                             'ufs-hce-bypass: temporarily set and restore MTK XOUFS bit 7; '
                             'ufs-link: MTK local preparation and bounded link probe, no DMA; '
                             '*-qemu*: host-only PCI test adapters, never flash')
    parser.add_argument("--xnu-checkpoint", type=int, default=1, help="XNU return checkpoint (0: timed return)")
    parser.add_argument('--wdt', type=int, default=0, metavar='SECONDS',
                        help='arm the MT6897 TOPRGU watchdog before entering XNU (2..31 s); a hang resets back to LOS')
    parser.add_argument('--touch', action='store_true', help='with --wdt: download the touch firmware (payload entry touchfw) and hand the touch IC to XNU (/chosen/tb375fc-touch)')
    parser.add_argument('--touch-probe', action='store_true', help='with --wdt: read-only SPI2/touch clock+pin state at the handoff')
    parser.add_argument('--smp', type=int, default=0, metavar='N', help='with --wdt: N cores (2..8: MPIDR i<<8, 0-3 A510, 4-7 A715), XNU cpus=N')
    parser.add_argument('--ufs-root', type=Path, metavar='IMAGE',
                        help='with --xnu-ufs-ro: put this APFS image inside the boot_a candidate and root XNU on it (rd=tbufs0)')
    parser.add_argument('--ufs-root-mrdump', type=Path, metavar='IMAGE',
                        help='with --xnu-ufs-ro: root XNU on this APFS image, which must already be in mrdump '
                             '(bin/tb375fc-mrdump-root.py writes it); the window is its size, at most 256 MiB')
    parser.add_argument('--ufs-root-super', type=Path, metavar='IMAGE',
                        help='with --xnu-ufs-ro: root XNU on this APFS image, already in the tail of super '
                             '(bin/tb375fc-mrdump-root.py --super); at most 5 GiB')
    parser.add_argument('--display-video', action='store_true',
                        help='with --display-console: hand the layer over as boot_args.video (graphics mode) for the '
                             'window server (HakiOS MiniIOMobileFramebuffer) instead of the scaled text console')
    parser.add_argument('--xnu-memory-high', action='store_true',
                        help='give XNU 4 GiB at 0x130000000 instead of 256 MiB at 0x4c000000')
    parser.add_argument('--ramdisk1', action='store_true',
                        help='with a UFS root: hand the payload ramdisk over as RAMDisk1 (/dev/md1), as HakiOS userland expects')
    parser.add_argument('--display-console', action='store_true', help='with --wdt: hand OVL0 L1 to the XNU text console (boot_args.video)')
    parser.add_argument('--display-test', action='store_true', help='with --wdt: draw white blocks into OVL0 L0/L1 before XNU')
    parser.add_argument('--hang-test', action='store_true', help='with --wdt: hang on purpose instead of entering XNU')
    parser.add_argument('--xnu-key', action='store_true', help='M2b single physical key and SPI170 pending restoration')
    parser.add_argument('--xnu-ufs-ro', action='store_true', help='M2a fixed read-only XNU BSD block device handoff')
    parser.add_argument('--xnu-rtclock', action='store_true',
                        help='explicit isolated single-CPU rtclock/hello return contract (checkpoint 0 only)')
    parser.add_argument('--display-snapshot', action='store_true',
                        help='passive, power/clock-guarded OVL configuration log; never writes display state')
    parser.add_argument('--display-readprobe', action='store_true',
                        help='opt-in fixed display format/SMI/status reads; no pixel access or display writes')
    parser.add_argument('--next-hook', action='store_true',
                        help='compile the STAGE0_NEXT_HOOK debug probe in')
    args = parser.parse_args()
    if not 0 <= args.xnu_checkpoint <= 65535:
        parser.error("XNU checkpoint must be between 0 and 65535")
    if args.xnu_rtclock and (args.xnu_checkpoint != 0 or not args.variant.startswith('ufs-link-reset-read-m1b')):
        parser.error('--xnu-rtclock requires M1b --xnu-checkpoint 0')
    if args.display_snapshot and args.display_readprobe:
        parser.error('choose --display-snapshot or --display-readprobe, not both')
    if (args.display_snapshot or args.display_readprobe) and (not args.xnu_rtclock or args.next_hook):
        parser.error('display reads require --xnu-rtclock and forbid --next-hook')
    if args.xnu_ufs_ro and (not args.xnu_rtclock or args.next_hook or args.display_snapshot or args.display_readprobe):
        parser.error('--xnu-ufs-ro requires isolated --xnu-rtclock')
    if args.xnu_key and (not args.xnu_rtclock or args.next_hook or args.xnu_ufs_ro or args.display_snapshot or args.display_readprobe):
        parser.error('--xnu-key requires isolated --xnu-rtclock')
    if sum(bool(x) for x in (args.ufs_root, args.ufs_root_mrdump, args.ufs_root_super)) > 1:
        parser.error('choose one of --ufs-root, --ufs-root-mrdump, --ufs-root-super')
    window = None
    if args.ufs_root_super:
        size = args.ufs_root_super.stat().st_size
        if not 0 < size <= SUPER_ROOT_BLOCKS * 4096 or size % 4096:
            parser.error('--ufs-root-super: the image must be 4 KiB blocks, at most 5 GiB')
        window = (SUPER_ROOT_LBA, size // 4096)
    if args.ufs_root_mrdump:
        size = args.ufs_root_mrdump.stat().st_size
        if not 0 < size <= MRDUMP_BLOCKS * 4096 or size % 4096:
            parser.error('--ufs-root-mrdump: the image must be 4 KiB blocks, at most 256 MiB')
        window = (MRDUMP_LBA, size // 4096)
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)

    stage0, stage0_footprint = build_stage0(out, args.variant, args.xnu_checkpoint, next_hook=args.next_hook, xnu_rtclock=args.xnu_rtclock, display_snapshot=args.display_snapshot, display_readprobe=args.display_readprobe, xnu_ufs_ro=args.xnu_ufs_ro, xnu_key=args.xnu_key, wdt=args.wdt, hang_test=args.hang_test, display_test=args.display_test, display_console=args.display_console, ufs_root=bool(args.ufs_root or args.ufs_root_mrdump or args.ufs_root_super), ufs_root_window=window, memory_high=args.xnu_memory_high, ramdisk1=args.ramdisk1, display_video=args.display_video, smp=args.smp, touch_probe=args.touch_probe, touch=args.touch)
    host = host_fdt_test(out, args.fdt.resolve())
    if args.display_snapshot or args.display_readprobe:
        vendor = ROOT.parent / '.local/postinstall/root-gapps/post-root-backup/vendor_boot_a.img'
        expected_vendor = 'e1693860bb893176b8fa1701ae4519e2e03019a8d81cda2fcba672dc6f6a7098'
        if sha(vendor.read_bytes()) != expected_vendor:
            raise ValueError('display snapshot vendor_boot differs from the exact module audit')
        exe = out / 'display_snapshot_host_test'
        run(['clang', '-O2', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
             SRC / 'display_snapshot.c', SRC / 'display_snapshot_host_test.c', '-o', exe])
        p = run([exe, args.fdt.resolve()])
        (out / 'display-snapshot-host-test.log').write_bytes(p.stdout + p.stderr)
        host['display_real_fdt_and_readonly_policy'] = True
        host['display_paired_vendor_boot'] = True
    if args.display_readprobe:
        fixture = WORK / 'evidence/ufs-m1b-display-device-20261106-1/display-snapshot.json'
        if sha(fixture.read_bytes()) != 'd1d7bd336cdcc5df25bf1477698eab9ecf3f12496188215ca06c90065f97a7cb':
            raise ValueError('readprobe recorded configuration fixture changed')
        recorded = out / 'display-recorded-words.bin'
        words = json.loads(fixture.read_text())['raw_registers']
        recorded.write_bytes(b''.join(struct.pack('<II', int(a, 16), int(v, 16)) for a, v in words.items()))
        exe = out / 'display_readprobe_host_test'
        run(['clang', '-O2', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
             '-DSTAGE0_DISPLAY_READPROBE', SRC / 'display_snapshot.c', SRC / 'display_readprobe.c',
             SRC / 'display_readprobe_host_test.c', '-o', exe])
        p = run([exe, args.fdt.resolve(), recorded])
        (out / 'display-readprobe-host-test.log').write_bytes(p.stdout + p.stderr)
        host['display_readprobe_real_graph_fingerprint_guards_and_capacity'] = True
    if args.variant.startswith(('ufs-hce-bypass','ufs-link')) and not os.environ.get('HAKIOS_SKIP_HCE_FIXTURE'):
        recorded = WORK / 'evidence/ufs-hce-device-20261105T123931Z/hce-property.bin'
        if sha(recorded.read_bytes()) != 'fbbca5edf7b6bc3d434fab0d2d941539ebf93552ec6f8a47ef570e57add0f20b':
            raise ValueError('recorded HCE entry fixture changed')
        exe = out / 'hce_policy_host_test'
        run(['clang', '-O2', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
             SRC / 'ufs_hce_policy_host_test.c', '-o', exe])
        p = run([exe, recorded])
        (out / 'hce-policy-host-test.log').write_bytes(p.stdout + p.stderr)
        host['bypass_policy_accepts_real_raw_entry_refuses_changed_profile'] = True
    if args.variant.startswith('ufs-link'):
        if args.variant.startswith('ufs-link-reset') and not os.environ.get('HAKIOS_SKIP_RESET_EVIDENCE'):
            run([WORK/'analysis-venv/bin/python',ROOT/'bin/ipados-ufs-reset-evidence.py',
                 '--out',out/'reset-firmware-evidence.json'])
        exe=out/'link_fdt_host_test'
        run(['clang','-O2','-Wall','-Wextra','-Werror','-fsanitize=address,undefined',
             SRC/'stage0.c',SRC/'ufs_ro.c',SRC/'ufs_ro_host_test.c','-o',exe])
        edited=out/'host-link-edited.dtb'
        read=args.variant.startswith('ufs-link-reset-read')
        link_bytes='592' if read else '564' if args.variant.startswith('ufs-link-reset') else '580'
        property_name='tb375fc,ufs-read' if read else 'tb375fc,ufs-link'
        p=run([exe,args.fdt.resolve(),edited,property_name,link_bytes])
        (out/'link-fdt-host-test.log').write_bytes(p.stdout+p.stderr)
        a=run(['dtc','-q','-I','dtb','-O','dts',args.fdt.resolve()]).stdout.decode().splitlines()
        b=run(['dtc','-q','-I','dtb','-O','dts',edited]).stdout.decode().splitlines()
        added=[line for line in b if line not in a]
        host['only_link_property_added_in_original_last_page']=len(b)==len(a)+1 and len(added)==1 and property_name+' = ' in added[0]
    if args.variant.startswith('ufs-ro'):
        exe = out / 'ufs_ro_host_test'
        run(['clang', '-O2', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
             SRC / 'stage0.c', SRC / 'ufs_ro.c', SRC / 'ufs_ro_host_test.c', '-o', exe])
        edited = out / 'host-ufs-edited.dtb'
        result = run([exe, args.fdt.resolve(), edited])
        (out / 'host-ufs-test.log').write_bytes(result.stdout + result.stderr)
        a = run(['dtc', '-q', '-I', 'dtb', '-O', 'dts', args.fdt.resolve()]).stdout.decode().splitlines()
        b = run(['dtc', '-q', '-I', 'dtb', '-O', 'dts', edited]).stdout.decode().splitlines()
        added = [line for line in b if line not in a]
        host['ufs_policy_and_fdt_sanitizers'] = True
        host['only_ufs_property_added'] = len(b) == len(a) + 1 and len(added) == 1 and 'tb375fc,ufs-ro = ' in added[0]
    if not all(host.values()):
        raise ValueError(f'host FDT test failed: {host}')

    run([sys.executable, TOOLS / 'unpack_bootimg.py', '--boot_img', args.source.resolve(),
         '--out', out / 'source'])
    packed = (out / 'source/kernel').read_bytes()
    linux = gzip.decompress(packed) if packed[:2] == b'\x1f\x8b' else packed
    text_offset, linux_size, flags = image_header(linux)
    if text_offset != 0 or not flags & 0x8 or (flags >> 1) & 3 != 1 or flags & 1:
        raise ValueError('LOS Image must be LE, 4K, text_offset 0 and placeable anywhere')
    if len(linux) % 16:
        raise ValueError('LOS Image size must be a multiple of 16 for the copy loop')
    # stage0 lives after the embedded Image so the downward copy never reaches it.
    stage0_off = (LINUX_OFFSET + len(linux) + 0xfff) & ~0xfff
    patched = bytearray(stage0)
    params = patched.index(PARAM_MAGIC) - 24
    struct.pack_into('<qqQ', patched, params, -stage0_off, LINUX_OFFSET - stage0_off, len(linux))
    xnu = b''
    xnu_off = 0
    if args.variant.startswith('ufs-link-reset-read-m1b'):
        xnu_path = Path(os.environ.get('IPADOS_XNU_PAYLOAD', WORK / 'sources/hakios-xnu-kernel/qemu/payload.bin'))
        xnu = xnu_path.read_bytes()
        if xnu[:4] != b'XNUP':
            raise ValueError('XNUP payload magic mismatch')
        xnu_off = (stage0_off + max(len(patched), stage0_footprint) + 15) & ~15
        magic_at = patched.index(PARAM_MAGIC)
        struct.pack_into('<qQ', patched, magic_at + 8, xnu_off - stage0_off, len(xnu))
    footprint = (max(stage0_off + stage0_footprint, xnu_off + len(xnu)) + 0xfff) & ~0xfff
    if footprint >= DTB_DISTANCE or linux_size >= DTB_DISTANCE:
        raise ValueError('Footprint would overlap the DTB address LK used')
    head = bytearray(64)
    branch = stage0_off >> 2
    if branch >= 1 << 25:
        raise ValueError('stage0 out of branch range')
    struct.pack_into('<IIQQQ', head, 0, 0x14000000 | branch, 0, 0, footprint, 0xa)
    head[56:60] = b'ARM\x64'
    payload = (bytes(head).ljust(LINUX_OFFSET, b'\0') + linux).ljust(stage0_off, b'\0') + bytes(patched)
    if xnu:
        payload = payload.ljust(xnu_off, b'\0') + xnu
    if len(payload) > footprint:
        raise ValueError('payload exceeds declared footprint')
    (out / 'stage0-payload.Image').write_bytes(payload)
    gz = gzip.compress(payload, compresslevel=9, mtime=0)
    (out / 'stage0-payload.Image.gz').write_bytes(gz)

    boot_dir = out / 'boot-candidate'
    p = subprocess.run([sys.executable, ROOT / 'bin/ipados-boot-v4-check.py',
                        '--source', args.source.resolve(), '--kernel', out / 'stage0-payload.Image.gz',
                        '--out', boot_dir], capture_output=True)
    (out / 'boot-v4-check.log').write_bytes(p.stdout + p.stderr)
    boot = json.loads((boot_dir / 'result.json').read_text()) if (boot_dir / 'result.json').exists() else {}

    ufs_root_info = None
    if args.ufs_root and p.returncode == 0 and boot.get('passed') is True:
        # The APFS root lives in boot_a's zero padding, past the boot image and its vbmeta and
        # before the AVB footer (last 64 bytes): LUN2 LBA UFS_ROOT_LBA.. on the device.
        img_path = boot_dir / 'boot-v4-UNSIGNED-OFFLINE.img'
        img = bytearray(img_path.read_bytes())
        root_img = args.ufs_root.read_bytes()
        off = UFS_ROOT_OFFSET
        if len(img) != 64 << 20 or len(root_img) > UFS_ROOT_BLOCKS * 4096 or any(img[off:off + UFS_ROOT_BLOCKS * 4096]):
            raise ValueError('boot_a has no free zero padding for the UFS root image')
        img[off:off + len(root_img)] = root_img
        img_path.write_bytes(img)
        boot['candidate_sha256'] = sha(bytes(img))
        ufs_root_info = {'image': str(args.ufs_root), 'image_sha256': sha(root_img), 'boot_a_offset': hex(off),
                         'lun': 2, 'lba': UFS_ROOT_LBA, 'blocks': UFS_ROOT_BLOCKS}
    if args.ufs_root_mrdump or args.ufs_root_super:
        image = args.ufs_root_mrdump or args.ufs_root_super
        h = hashlib.sha256()
        with image.open('rb') as f:
            for chunk in iter(lambda: f.read(1 << 24), b''):
                h.update(chunk)
        ufs_root_info = {'image': str(image), 'image_sha256': h.hexdigest(),
                         'partition': 'mrdump' if args.ufs_root_mrdump else 'super+4GiB',
                         'lun': 2, 'lba': window[0], 'blocks': window[1]}
    checks = {
        **{'host_' + k: v for k, v in host.items()},
        'linux_embedded_unchanged': payload[LINUX_OFFSET:LINUX_OFFSET + len(linux)] == linux,
        'stage0_after_copy_range': stage0_off >= LINUX_OFFSET + len(linux),
        'head_branches_to_stage0': struct.unpack_from('<I', payload, 0)[0] == 0x14000000 | branch,
        'payload_header_valid': image_header(payload) == (0, footprint, 0xa),
        'footprint_below_dtb': footprint < DTB_DISTANCE,
        'boot_candidate_checks_passed': p.returncode == 0 and boot.get('passed') is True,
    }
    result = {
        'scope': 'Host build and offline checks only; not booted on TB375FC, not flashed',
        'variant': args.variant,
        'xnu_checkpoint': args.xnu_checkpoint if args.variant.startswith('ufs-link-reset-read-m1b') else None,
        'xnu_rtclock_return': args.xnu_rtclock,
        'xnu_ufs_ro': args.xnu_ufs_ro,
        'xnu_key': args.xnu_key,
        'wdt_seconds': args.wdt,
        'hang_test': args.hang_test,
        'display_test': args.display_test,
        'display_console': args.display_console,
        'ufs_root': ufs_root_info,
        'smp': args.smp,
        'keypad_writes': 0,
        'key_spi_pending_write_whitelist': 'GICD_ICPENDR5 bit10 only' if args.xnu_key else None,
        'display_snapshot_readonly': args.display_snapshot or args.display_readprobe,
        'display_snapshot_max_mmio_reads': 191 if args.display_snapshot or args.display_readprobe else 0,
        'display_readprobe_readonly': args.display_readprobe,
        'display_max_mmio_reads': 244 if args.display_readprobe else 191 if args.display_snapshot else 0,
        'display_unique_mmio_addresses': 207 if args.display_readprobe else 191 if args.display_snapshot else 0,
        'display_readprobe_log_bound': 9464 if args.display_readprobe else None,
        'source_boot_sha256': sha(args.source.resolve().read_bytes()),
        'stage0_bytes': len(stage0), 'stage0_sha256': sha(stage0),
        'linux_image_sha256': sha(linux), 'linux_image_size': hex(linux_size),
        'embedded_linux_offset': hex(LINUX_OFFSET), 'linux_runs_at_offset': '0x0 (copied back)',
        'stage0_offset': hex(stage0_off), 'payload_footprint': hex(footprint),
        'payload_sha256': sha(payload), 'payload_gz_sha256': sha(gz),
        'boot_candidate': str(boot_dir / 'boot-v4-UNSIGNED-OFFLINE.img'),
        'boot_candidate_sha256': boot.get('candidate_sha256'),
        'candidate_deployment_approved': False,
        'hardware_candidate': args.variant in ('record', 'reloc', 'ufs-ro', 'ufs-hce', 'ufs-hce-bypass','ufs-link','ufs-link-reset','ufs-link-reset-read','ufs-link-reset-read-m1a','ufs-link-reset-read-m1b'),
        'qemu_only': 'qemu' in args.variant,
        'checks': checks, 'passed': all(checks.values()),
    }
    (out / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))
    if not result['passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    os.umask(0o077)
    main()
