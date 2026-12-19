#!/usr/bin/env python3
"""M3: Darwin userland (iOS 16.5 20F66) on TB375FC, the HakiOS way.

HakiOS's own recipe makes the images, unchanged (PREBUILT=1 userland/build.sh, after
sysimage/unpack.sh has unpacked the IPSW): system.apfs, the root filesystem, and root.apfs,
the small image its /sbin/launchd (userland/src/stage0.c) mounts from /dev/md1 on /redwood.
Here only the TB375FC side differs from HakiOS's RAM boot:
  - system.apfs is not in RAM but in super's unallocated tail (bin/tb375fc-mrdump-root.py --super),
    read through the UFS window (tbroot=ufs, m3-darwin-root.patch);
  - root.apfs travels in the payload as RAMDisk1 = /dev/md1 (stage0 --ramdisk1);
  - rd=md0 stays in the boot-args, which is what launchd needs to see;
  - stage0 passes a contiguous 4 GiB window at 0x130000000 (--xnu-memory-high).
    the iPad7,3 profile adds verified RAM ranges after bootstrap (tbextramem=0 opts out);
    XNU pets the watchdog (TB375FC_WDT) for the duration of the run;
  - --touch adds the NT36532 firmware and driver, posting physical samples to the existing
    HakiOS backboardd bridge (tbtouch_bridge=1; tbtouch_rotate=0..3 selects quarter turns).
    The default rotation 3 matches landscape with the USB port on the right; tbfb_fit=1 keeps
    the portrait UI's aspect ratio and the driver maps touches through the same viewport.

    python3 bin/ipados-tb375fc-m3-darwin-build.py --out work/artifacts/<new> [--return-after 90]
    python3 bin/tb375fc-mrdump-root.py --super <out>/system.apfs
    python3 bin/devloop.py <out>/offline-stage0 --wait 300
"""
import argparse, json, os, shlex, shutil, subprocess, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TREE = ROOT / 'work/sources/hakios-xnu-kernel'
XNU = TREE / 'xnu-src/xnu-8796.121.2'
DEVICE = ROOT / 'devices/tb375fc'
HOOK_AFTER = '\t\thakios_audio_init();           /* /dev/hakios-audio */\n'
HOOK = ('#if HAKIOS_TB375FC_WDT\n\t\textern void tb375fc_wdt_init(void);\n'
        '\t\ttb375fc_wdt_init();            /* pet stage0\'s watchdog: runs longer than its 31 s */\n#endif\n')
TOUCH_HOOK = ('#if HAKIOS_TB375FC_TOUCH\n\t\textern void tb375fc_touch_init(void);\n'
              '\t\ttb375fc_touch_init();          /* NT36532 physical input, stage0 firmware handoff */\n#endif\n')
FW = ROOT / 'work/evidence/touch-fw/novatek_ts_fw_boe.bin'

# Accepted 16.5 runtime baseline (touchirq-20261110T144207Z). These must accompany
# every new feature candidate, not be lost when --args contains only that feature.
# fb_hz=144: the panel's real rate (DSI EOF every 6.94 ms). At the old 60 CoreAnimation's
# ticks landed on 2/3-vsync intervals, 54.9 fps; at 144, 85.4 fps (work/evidence/fbhz-20261114).
RUNTIME_ARGS = 'tbdata=2 var_hfs=tbdata0 tbusb=6 tbusb_at=10 tbdvfs=1 tbbl=2 fb_hz=144'
# Network selection and credentials belong to Settings / the system wifid.
NETWORK_ARGS = 'tbwifi=9 tbwifi_at=100 tbwifi_mac=083f21059d76'


def merge_boot_args(*groups):
    """One occurrence per key; explicit --args overrides the runtime/profile defaults."""
    args = {}
    for group in groups:
        for token in shlex.split(group):
            args[token.split('=', 1)[0]] = token
    return ' '.join(args.values())


def wants_metal(*groups):
    return 'metal=1' in shlex.split(merge_boot_args(*groups))


def hakios_metal_present(userland_tree):
    """True if the redwood plugin path is a dir or a symlink (target may live only on device Data)."""
    bundle = userland_tree / 'userland/root/lib/HakiosMetal.bundle'
    return bundle.is_symlink() or bundle.is_dir()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--jobs', type=int, default=16)
    lifetime = ap.add_mutually_exclusive_group()
    lifetime.add_argument('--return-after', type=int, default=90, help='loader_return_after seconds (0 = resident mode)')
    lifetime.add_argument('--resident', action='store_true', help='run without timed return; USB command returns to LOS')
    ap.add_argument('--smp', type=int, default=8)
    ap.add_argument('--args', default='', help='more boot-args for this run (e.g. fbtrace=1000)')
    ap.add_argument('--userland-tree', type=Path, default=TREE,
                    help='independent userland/profile tree; kernel source remains on the current baseline')
    ap.add_argument('--skip-userland', action='store_true', help='reuse the selected tree\'s system.apfs and root.apfs')
    ap.add_argument('--network', action='store_true', help='include Darwin DHCP, DNS and TLS services (HakiOS MT6768 Wi-Fi recipe)')
    ap.add_argument('--touch', action='store_true', help='download NT36532 firmware and bridge physical touches to backboardd')
    a = ap.parse_args()
    a.resident = a.resident or a.return_after == 0
    if a.resident:
        a.return_after = 0
    if a.return_after < 0:
        ap.error('--return-after must be nonnegative')
    # 20261109T174037Z: a umask 077 shell made /redwood 0700, so uid-501 SpringBoard could not load
    # /redwood/lib/libhakios.sb.dylib and the screen stayed on the boot logo. Images get 022 modes.
    os.umask(0o022)
    if a.touch and not FW.is_file():
        sys.exit(f'touch firmware missing: {FW}')
    out = a.out.resolve(); out.mkdir(parents=True, exist_ok=False)

    def run(name, cmd, cwd=ROOT, env=None, drop=()):
        environ = {k: v for k, v in os.environ.items() if k not in drop}
        with (out / (name + '.log')).open('w') as log:
            p = subprocess.run([str(x) for x in cmd], cwd=cwd, stdout=log, stderr=subprocess.STDOUT,
                               env={**environ, **(env or {})})
        if p.returncode:
            if os.environ.get('HAKIOS_SOFT_PATCH') and name.startswith(('patch-', 'm2a-patch')):
                print(f'WARN soft-skip {name} failed ({p.returncode}); see {out / (name + ".log")}', flush=True)
                return
            sys.exit(f'{name} failed ({p.returncode}); see {out / (name + ".log")}')

    userland_tree = a.userland_tree.resolve()
    profile_path = userland_tree / 'profile.json'
    profile = json.loads(profile_path.read_text()) if profile_path.is_file() else {}
    if profile and (profile.get('build') != '20F66' or profile.get('version') != '16.5'):
        sys.exit('Only 16.5 / 20F66 userland profiles are supported by this kernel recipe')
    sysimage = userland_tree / 'sysimage'
    cache = sysimage / profile.get('cache_dir', '20F66__iPhone10,3_6')
    if not (sysimage / 'system.manifest').is_file() or not (cache / 'dyld_shared_cache_arm64').is_file():
        sys.exit(f'sysimage is not unpacked in {userland_tree}; unpack the selected 20F66 IPSW first')
    if profile:
        (out / 'userland-profile.json').write_text(json.dumps(profile, indent=2) + '\n')
    boot_args = merge_boot_args(
        f'loader_return_after={a.return_after} tbresident={int(a.resident)} fb_beam=0',
        profile.get('boot_args', ''), RUNTIME_ARGS, f"tbextramem={int(profile.get('product') == 'iPad7,3')}",
        NETWORK_ARGS if a.network else '',
        'tbtouch_bridge=1 tbtouch_rotate=3' if a.touch else '', a.args)
    boot_tokens = shlex.split(boot_args)
    if not any(token in ('tbextramem=0', 'tbextramem=1') for token in boot_tokens):
        ap.error('tbextramem must be 0 or 1')
    if wants_metal(profile.get('boot_args', ''), a.args):
        os.environ['TB375FC_METAL_DATA'] = '1'
        # Data plugin links live in root.apfs. Rebuilding/flashing system.apfs
        # remains explicit (SYSTEM=1), so a kernel rebuild reuses the installed volume.
    if not a.skip_userland:
        # build.sh reads JOBS as the list of launchd jobs; work/env.sh exports JOBS as a make -j count
        userland_env = {'PREBUILT': '1'}
        # Rebuild device helpers as part of this recipe, including the display bridge
        # on non-network/timed builds (brightness must not depend on Wi-Fi).
        prefix = ('set -eu; . ' + shlex.quote(str(ROOT / 'work/env.sh')) + '; . ' +
                  shlex.quote(str(userland_tree / 'xnu-env.sh')) + '; ')
        compiler = 'xnu-clang -arch arm64 -isysroot "$THEOS/sdks/iPhoneOS16.5.sdk" -O1 '
        signer = ROOT / 'work/toolchains/theos/toolchain/linux/iphone/bin/ldid'
        # Port hakios-xnu-mtk-new 229d8934 rwtouch flick before rebuilding rwtouch from source.
        rwtouch_src = userland_tree / 'userland/src/rwtouch.c'
        if 'flick(' not in rwtouch_src.read_text():
            run('rwtouch-flick-patch', ['patch', '--fuzz=0', '-p1', '-i',
                DEVICE / 'patches/m4-rwtouch-flick.patch'], userland_tree / 'userland')
        # Rebuild rwtouch from source: upstream prebuilt/userland/rwtouch predates SAMPLE_MS=4 (hardcodes 8 ms / 125 Hz).
        probes = [
            ('tb375fc-display', DEVICE / 'tests/tb375fc-display.c', ['-framework', 'CoreFoundation'], ''),
            ('rwtouch', userland_tree / 'userland/src/rwtouch.c', [], ''),
        ]
        if a.network:
            probes += [
                ('tb375fc-wifid', DEVICE / 'tests/tb375fc-wifid.c', ['-framework', 'CoreFoundation'],
                 str(DEVICE / 'tests/tb375fc-wifid.entitlements')),
                ('app-launch', DEVICE / 'tests/app-launch.c', ['-framework', 'CoreFoundation'],
                 str(DEVICE / 'tests/app-launch.entitlements')),
                ('net_test', userland_tree / 'userland/src/net_test.m',
                 ['-fobjc-arc', '-fblocks', '-framework', 'Foundation', '-framework', 'SystemConfiguration',
                  '-include', str(DEVICE / 'tests/tb375fc_netlog.h')], ''),
            ]
        for name, source, flags, entitlements in probes:
            obj = userland_tree / 'userland/obj' / name
            obj.parent.mkdir(exist_ok=True)
            command = compiler + shlex.join(['-o', str(obj), str(source), *flags])
            command += '; ' + shlex.join([str(signer), '-S' + entitlements, str(obj)])
            run('helper-' + name, ['bash', '-c', prefix + command], userland_tree)
            prebuilt = userland_tree / 'prebuilt/userland' / name
            if prebuilt.is_symlink():
                sys.exit(f'Refusing to overwrite a prebuilt symlink: {prebuilt}')
            shutil.copy2(obj, prebuilt)
        # Rebuild libhakios.dylib with TB375FC bootlogo + orientation HID services
        hakios_obj = userland_tree / 'userland/obj/libhakios.dylib'
        hakios_sources = [
            userland_tree / 'userland/src/inject.c',
            DEVICE / 'userland/tb375fc_bootlogo.c',
            DEVICE / 'userland/tb375fc_orientation.c',
            DEVICE / 'userland/tb375fc_bluetool.c',
            DEVICE / 'userland/tb375fc_hid_client.c',
            DEVICE / 'userland/tb375fc_fp_shim.c',
        ]
        hakios_cmd = (compiler + '-dynamiclib -install_name /redwood/lib/libhakios.dylib '
                      '-framework CoreFoundation -framework IOKit -lobjc '
                      '-o ' + shlex.quote(str(hakios_obj)) + ' ' + shlex.join(map(str, hakios_sources)) +
                      ' && ' + shlex.quote(str(signer)) + ' -S ' + shlex.quote(str(hakios_obj)))
        run('libhakios-dylib', ['bash', '-c', prefix + hakios_cmd], userland_tree)
        hakios_prebuilt = userland_tree / 'prebuilt/userland/libhakios.dylib'
        if hakios_prebuilt.is_symlink():
            sys.exit(f'Refusing to overwrite a prebuilt symlink: {hakios_prebuilt}')
        shutil.copy2(hakios_obj, hakios_prebuilt)
        # Rebuild libhakios.sb.dylib with hakios-xnu-mtk-new 229d8934 SpringBoard card clip hold
        sb_clip_src = DEVICE / 'userland/tb375fc_sb_clip_hold.c'
        if sb_clip_src.is_file():
            sb_obj = userland_tree / 'userland/obj/libhakios.sb.dylib'
            sb_sources = [userland_tree / 'userland/src/inject_sb.c', sb_clip_src]
            sb_cmd = (compiler + '-dynamiclib -install_name /redwood/lib/libhakios.sb.dylib '
                      '-framework CoreFoundation -framework CoreGraphics -framework IOKit -framework IOSurface -lobjc '
                      '-o ' + shlex.quote(str(sb_obj)) + ' ' + shlex.join(map(str, sb_sources)) +
                      ' && ' + shlex.quote(str(signer)) + ' -S ' + shlex.quote(str(sb_obj)))
            run('libhakios-sb-dylib', ['bash', '-c', prefix + sb_cmd], userland_tree)
            sb_prebuilt = userland_tree / 'prebuilt/userland/libhakios.sb.dylib'
            if sb_prebuilt.is_symlink():
                sys.exit(f'Refusing to overwrite a prebuilt symlink: {sb_prebuilt}')
            shutil.copy2(sb_obj, sb_prebuilt)
        kbd_src = DEVICE / 'userland/tb375fc_kbd_shim.c'
        if kbd_src.is_file():
            kbd_obj = userland_tree / 'userland/obj/libhakios.kbd.dylib'
            kbd_cmd = (compiler + '-dynamiclib -install_name /redwood/lib/libhakios.kbd.dylib '
                       '-framework CoreGraphics -lobjc '
                       '-o ' + shlex.quote(str(kbd_obj)) + ' ' + shlex.quote(str(kbd_src)) +
                       ' && ' + shlex.quote(str(signer)) + ' -S ' + shlex.quote(str(kbd_obj)))
            run('kbd-shim-dylib', ['bash', '-c', prefix + kbd_cmd], userland_tree)
            shutil.copy2(kbd_obj, userland_tree / 'prebuilt/userland/libhakios.kbd.dylib')
        mescal_src = DEVICE / 'userland/sapd/inject_mescal.m'
        if mescal_src.is_file():
            mescal_obj = userland_tree / 'userland/obj/libhakios.mescal.dylib'
            mescal_cmd = (compiler + '-dynamiclib -fobjc-arc -install_name /redwood/lib/libhakios.mescal.dylib '
                          '-framework Foundation -lobjc '
                          '-o ' + shlex.quote(str(mescal_obj)) + ' ' + shlex.quote(str(mescal_src)) +
                          ' && ' + shlex.quote(str(signer)) + ' -S ' + shlex.quote(str(mescal_obj)))
            run('mescal-shim-dylib', ['bash', '-c', prefix + mescal_cmd], userland_tree)
            shutil.copy2(mescal_obj, userland_tree / 'prebuilt/userland/libhakios.mescal.dylib')
        if a.network:
            # Upstream MT6768 Wi-Fi runs 450-453: configd supplies DHCP, mDNSResponder DNS, trustd/securityd TLS.
            recipe = userland_tree / 'userland/build.sh'
            source = recipe.read_text()
            if '${EXTRA_JOBS-}' not in source:
                anchor = '[ "${WIFID-1}" != 0 ] && DARWIN_JOBS="$DARWIN_JOBS com.apple.wifid"\n'
                if source.count(anchor) != 1:
                    sys.exit('userland/build.sh: Wi-Fi job anchor not found')
                recipe.write_text(source.replace(anchor, anchor + 'DARWIN_JOBS="$DARWIN_JOBS ${EXTRA_JOBS-}"\n'))
            # MT6768 Wi-Fi run 460: WebKit.GPU needs the same CoreAnimation shader hook as backboardd.
            source = recipe.read_text()
            anchor = '/redwood/lib/libhakios.dylib backboardd containermanagerd containermanagerd_system\n'
            if 'com.apple.WebKit.GPU' not in source:
                if source.count(anchor) != 1:
                    sys.exit('userland/build.sh: default injection anchor not found')
                recipe.write_text(source.replace(anchor, anchor.rstrip('\n') + ' com.apple.WebKit.GPU\n'))
            source = recipe.read_text()
            if 'BlueTool' not in source:
                anchor2 = '/redwood/lib/libhakios.dylib backboardd containermanagerd containermanagerd_system com.apple.WebKit.GPU\n'
                if source.count(anchor2) == 1:
                    recipe.write_text(source.replace(anchor2, anchor2.rstrip('\n') + ' BlueTool\n'))
            source = recipe.read_text()
            if 'fileproviderd' not in source:
                anchor2b = '/redwood/lib/libhakios.dylib backboardd containermanagerd containermanagerd_system com.apple.WebKit.GPU BlueTool\n'
                if source.count(anchor2b) == 1:
                    recipe.write_text(source.replace(anchor2b, anchor2b.rstrip('\n') + ' fileproviderd\n'))
            source = recipe.read_text()
            if 'libhakios.vt.dylib' not in source:
                anchor3 = '/redwood/lib/libhakios.tweaks.dylib Preferences"}'
                if source.count(anchor3) == 1:
                    vt_line = '/redwood/lib/libhakios.vt.dylib Camera MobileSlideShow MobileSafari com.apple.WebKit.GPU com.apple.WebKit.WebContent replayd assetsd com.apple.photos.VideoConversionService vt-venc-test'
                    source = source.replace(anchor3, '/redwood/lib/libhakios.tweaks.dylib Preferences\n' + vt_line + '"}')
                anchor4 = '\t[ -f obj/libhakios.media.dylib ] && cp obj/libhakios.media.dylib root/lib/'
                if anchor4 in source and 'cp obj/libhakios.vt.dylib root/lib/' not in source:
                    source = source.replace(anchor4, anchor4 + '\n\t[ -f obj/libhakios.vt.dylib ] && cp obj/libhakios.vt.dylib root/lib/', 1)
                recipe.write_text(source)
            source = recipe.read_text()
            anchor6 = '\t[ -f obj/libhakios.vt.dylib ] && cp obj/libhakios.vt.dylib root/lib/'
            if anchor6 in source and 'cp obj/libhakios.fp.dylib root/lib/' not in source:
                source = source.replace(anchor6, anchor6 + '\n\t[ -f obj/libhakios.fp.dylib ] && cp obj/libhakios.fp.dylib root/lib/', 1)
                recipe.write_text(source)
            source = recipe.read_text()
            if 'libhakios.kbd.dylib' not in source:
                kbd_line = '/redwood/lib/libhakios.kbd.dylib MobileNotes MobileSafari DocumentsApp Maps Freeform Weather Preferences MobileSlideShow Sileo'
                anchor_vt = '/redwood/lib/libhakios.vt.dylib Camera MobileSlideShow MobileSafari com.apple.WebKit.GPU com.apple.WebKit.WebContent replayd assetsd com.apple.photos.VideoConversionService'
                if anchor_vt in source:
                    source = source.replace(anchor_vt + '"}', anchor_vt + '\n' + kbd_line + '"}', 1)
                    source = source.replace(anchor_vt + ' vt-venc-test"}', anchor_vt + ' vt-venc-test\n' + kbd_line + '"}', 1)
                anchor_cp = '\t[ -f obj/libhakios.fp.dylib ] && cp obj/libhakios.fp.dylib root/lib/'
                if anchor_cp in source and 'cp obj/libhakios.kbd.dylib root/lib/' not in source:
                    source = source.replace(anchor_cp, anchor_cp + '\n\t[ -f obj/libhakios.kbd.dylib ] && cp obj/libhakios.kbd.dylib root/lib/', 1)
                recipe.write_text(source)
            source = recipe.read_text()
            # Ensure Files/AppStore/Stocks/Books/Podcasts are in libhakios.kbd.dylib
            kbd_old = '/redwood/lib/libhakios.kbd.dylib MobileNotes MobileSafari DocumentsApp Files Maps Freeform Weather Preferences MobileSlideShow Sileo AppStore'
            kbd_older = '/redwood/lib/libhakios.kbd.dylib MobileNotes MobileSafari DocumentsApp Maps Freeform Weather Preferences MobileSlideShow Sileo'
            kbd_new = '/redwood/lib/libhakios.kbd.dylib MobileNotes MobileSafari DocumentsApp Files Maps Freeform Weather Preferences MobileSlideShow Sileo AppStore Stocks Books Podcasts'
            if kbd_old in source:
                source = source.replace(kbd_old, kbd_new, 1)
            elif kbd_older in source:
                source = source.replace(kbd_older, kbd_new, 1)
            # Ensure Weather has libhakios.vt.dylib (HEIC Mica sky assets) and libhakios.mescal.dylib (sapd Weather/Store/Media signing)
            vt_base = '/redwood/lib/libhakios.vt.dylib Camera MobileSlideShow MobileSafari com.apple.WebKit.GPU com.apple.WebKit.WebContent replayd assetsd com.apple.photos.VideoConversionService'
            if vt_base + '\n' in source:
                source = source.replace(vt_base + '\n', vt_base + ' Weather\n', 1)
            elif vt_base + ' vt-venc-test\n' in source:
                source = source.replace(vt_base + ' vt-venc-test\n', vt_base + ' vt-venc-test Weather\n', 1)
            mescal_line = '/redwood/lib/libhakios.mescal.dylib Weather WeatherWidget weatherd com.apple.weatherkit.authservice AppStore appstored amsaccountsd itunesstored Stocks Books Podcasts Music News bookassetd bookdatastored'
            mescal_old = '/redwood/lib/libhakios.mescal.dylib Weather WeatherWidget weatherd com.apple.weatherkit.authservice AppStore appstored amsaccountsd itunesstored'
            mescal_older = '/redwood/lib/libhakios.mescal.dylib Weather WeatherWidget weatherd com.apple.weatherkit.authservice AppStore appstored itunesstored'
            if mescal_old in source:
                source = source.replace(mescal_old, mescal_line, 1)
            elif mescal_older in source:
                source = source.replace(mescal_older, mescal_line, 1)
            elif 'libhakios.mescal.dylib' not in source:
                if kbd_new + '"}' in source:
                    source = source.replace(kbd_new + '"}', kbd_new + '\n' + mescal_line + '"}', 1)
                cp_kbd = '\t[ -f obj/libhakios.fp.dylib ] && cp obj/libhakios.fp.dylib root/lib/'
                if cp_kbd in source and 'cp obj/libhakios.mescal.dylib root/lib/' not in source:
                    source = source.replace(cp_kbd, cp_kbd + '\n\t[ -f obj/libhakios.mescal.dylib ] && cp obj/libhakios.mescal.dylib root/lib/', 1)
            recipe.write_text(source)
            userland_env.update(WIFID='1', EXTRA_JOBS='com.apple.configd com.apple.mDNSResponder '
                'com.apple.mDNSResponderHelper com.apple.trustd com.apple.securityd '
                'com.apple.nsurlsessiond com.apple.cfnetwork.cfnetworkagent com.apple.mediaparserd '
                'com.apple.assetsd com.apple.assetsd.nebulad '
                'com.apple.photos.ImageConversionService com.apple.photos.VideoConversionService '
                'com.apple.pasteboard.pasted com.apple.TextInput.kbd com.apple.replayd '
                'com.apple.FileProvider com.apple.FileCoordination com.apple.mobile.installd com.apple.geod com.apple.weatherd '
                'com.apple.managedconfiguration.profiled com.apple.revisiond com.apple.apsd '
                'com.apple.accountsd com.apple.amsaccountsd com.apple.appstored com.apple.itunesstored com.apple.cache_delete')
            if os.environ.get('OSLOG'):
                userland_env['OSLOG'] = os.environ['OSLOG']
            if os.environ.get('TB375FC_FP_LOG'):
                userland_env['TB375FC_FP_LOG'] = '1'
            if os.environ.get('TB375FC_BT', '1') != '0':
                userland_env['EXTRA_JOBS'] += ' com.apple.bluetoothd com.apple.BlueTool com.apple.tccd com.apple.mobile.keybagd'
                if os.environ.get('TB375FC_BT_LOG'):
                    userland_env['TB375FC_BT_LOG'] = '1'
                    userland_env['OSLOG'] = 'com.apple.backboardd com.apple.bluetoothd com.apple.BlueTool'
        want_camera = a.network and os.environ.get('TB375FC_CAMERA', '1') != '0'
        want_audio = bool(os.environ.get('TB375FC_AUDIO_ACF'))
        if want_audio or want_camera:
            if profile.get('product', '').startswith('iPad'):
                if want_audio:
                    # The iPhone-only Actuator makes iPad VirtualAudio throw Invalid Product Type.
                    audio_source = userland_tree / 'userland/src/audio_plugin.c'
                    if 'TB375FC_IPAD_AUDIO' not in audio_source.read_text():
                        run('audio-ipad-plugin-patch', ['patch', '--fuzz=0', '-p1', '-i',
                            DEVICE / 'patches/m4-audio-ipad-plugin.patch'], userland_tree / 'userland')
                    if 'TB375FC_IPAD_AUDIO_OUTPUT_ONLY' not in audio_source.read_text():
                        run('audio-ipad-output-only-patch', ['patch', '--fuzz=0', '-p1', '-i',
                            DEVICE / 'patches/m4-audio-ipad-output-only.patch'], userland_tree / 'userland')
                    if 'TB375FC_GENERIC_AUDIO' not in audio_source.read_text():
                        run('audio-generic-output-patch', ['patch', '--fuzz=0', '-p1', '-i',
                            DEVICE / 'patches/m4-audio-generic-output.patch'], userland_tree / 'userland')
                    audio_obj = userland_tree / 'userland/obj/HakiosAudio'
                    audio_flags = '-DTB375FC_IPAD_AUDIO=1 ' if os.environ.get('TB375FC_AUDIO_NO_COMPANIONS') else ''
                    if os.environ.get('TB375FC_AUDIO_GENERIC'):
                        audio_flags += '-DTB375FC_GENERIC_AUDIO=1 '
                    command = (compiler + audio_flags + '-bundle -framework CoreFoundation -o ' +
                               shlex.quote(str(audio_obj)) + ' ' + shlex.quote(str(audio_source)) +
                               ' && ' + shlex.quote(str(signer)) + ' -S ' + shlex.quote(str(audio_obj)))
                    run('audio-ipad-plugin', ['bash', '-c', prefix + command], userland_tree)
                    shutil.copy2(audio_obj, userland_tree / 'prebuilt/userland/HakiosAudio')
                media_obj = userland_tree / 'userland/obj/libhakios.media.dylib'
                media_sources = [userland_tree / 'userland/src' / name for name in
                                 ('inject_media.c', 'camera_device.c', 'camera_isp.c')]
                media_sources.append(DEVICE / 'userland/tb375fc_audio_compat.c')
                media_sources.append(DEVICE / 'userland/tb375fc_vt_vdec.c')
                media_sources.append(DEVICE / 'userland/tb375fc_vt_venc.c')
                command = (compiler + '-dynamiclib -install_name /redwood/lib/libhakios.media.dylib '
                           '-lobjc -framework CoreFoundation -framework CoreMedia -framework CoreVideo -framework IOSurface '
                           '-o ' + shlex.quote(str(media_obj)) + ' ' + shlex.join(map(str, media_sources)) +
                           ' && ' + shlex.quote(str(signer)) + ' -S ' + shlex.quote(str(media_obj)))
                run('audio-media-compat', ['bash', '-c', prefix + command], userland_tree)
                shutil.copy2(media_obj, userland_tree / 'prebuilt/userland/libhakios.media.dylib')
                # Standalone in-process VideoToolbox HW codec plugin for AVAssetWriter / Camera / Photos / Safari
                vt_obj = userland_tree / 'userland/obj/libhakios.vt.dylib'
                vt_sources = [DEVICE / 'userland/tb375fc_vt_vdec.c', DEVICE / 'userland/tb375fc_vt_venc.c']
                vt_cmd = (compiler + '-DTB375FC_VT_ANY_PROC -dynamiclib -install_name /redwood/lib/libhakios.vt.dylib '
                          '-framework CoreFoundation -framework CoreMedia -framework CoreVideo '
                          '-o ' + shlex.quote(str(vt_obj)) + ' ' + shlex.join(map(str, vt_sources)) +
                          ' && ' + shlex.quote(str(signer)) + ' -S ' + shlex.quote(str(vt_obj)))
                run('vt-codec-dylib', ['bash', '-c', prefix + vt_cmd], userland_tree)
                shutil.copy2(vt_obj, userland_tree / 'prebuilt/userland/libhakios.vt.dylib')
            cam_tuning_dir = ROOT / 'work/evidence/cam-tuning'
            if cam_tuning_dir.is_dir():
                fw_dir = userland_tree / 'fw-gpu'
                fw_dir.mkdir(parents=True, exist_ok=True)
                for isp_file in sorted(cam_tuning_dir.glob('camera-*.isp')):
                    shutil.copy2(isp_file, fw_dir / isp_file.name)
            # Camera capture (CMCapture) and AudioSession live in mediaserverd (20F66).
            # mediaremoted: without it SpringBoard's MediaRemote reconnects in a loop (~245% CPU, thermal downshift).
            userland_env['EXTRA_JOBS'] = userland_env.get('EXTRA_JOBS', '') + ' com.apple.mediaserverd com.apple.mediaremoted'
            if os.environ.get('TB375FC_AUDIO_LOG'):
                jobs_recipe = userland_tree / 'userland/mkjobs.py'
                if 'TB375FC_AUDIO_LOG' not in jobs_recipe.read_text():
                    run('audio-daemon-log', ['patch', '--fuzz=0', '-p1', '-i',
                        DEVICE / 'patches/m4-audio-daemon-log.patch'], userland_tree / 'userland')
                userland_env['TB375FC_AUDIO_LOG'] = '1'
        online = a.network and a.resident
        default_jobs = DEVICE / 'tests/ipad-ssh-resident.jobs' if online else userland_tree / 'userland/rc.jobs'
        jobs = Path(os.environ.get('RC_JOBS', str(default_jobs))).resolve()
        runtime_jobs = out / ('resident.jobs' if online else 'runtime.jobs')
        runtime_jobs.write_text(('/redwood/bin/tb375fc-wifid &\n/private/var/tb375fc-metal/sapd/sapd-ios >> /var/sapd.log &\n' if online else '') +
                                '/redwood/bin/tb375fc-display bridge &\n' + jobs.read_text())
        extra = os.environ.get('EXTRA', '') + ' ' + str(userland_tree / 'userland/obj/tb375fc-display')
        if online:
            extra += ' ' + str(userland_tree / 'userland/obj/tb375fc-wifid')
        userland_env.update(RC_JOBS=str(runtime_jobs), EXTRA=extra.strip())
        if os.environ.get('TB375FC_METAL_DATA'):
            recipe = userland_tree / 'userland/build.sh'
            if 'TB375FC_METAL_DATA' not in recipe.read_text():
                run('patch-m4-malimetal-userland', ['patch', '-p1', '-i',
                    DEVICE / 'patches/m4-malimetal-userland.patch'], userland_tree)
        run('userland-build', ['bash', userland_tree / 'userland/build.sh'], userland_tree,
            userland_env, drop=('JOBS',))
    for name in ('system.apfs', 'root.apfs'):
        src = userland_tree / 'userland' / name
        if not src.is_file():
            sys.exit(f'userland/{name} was not made; see userland-build.log')
        os.link(src, out / name) if src.stat().st_dev == out.stat().st_dev else shutil.copy2(src, out / name)
    if wants_metal(profile.get('boot_args', ''), a.args) and not hakios_metal_present(userland_tree):
        sys.exit('metal=1 is set but userland/root/lib/HakiosMetal.bundle is not a directory or symlink; refuse to pack')

    # Kernel tree hooks, idempotent; never git checkout in this tree (uncommitted HakiOS overlay).
    if 'tb375fc_ufs_ro_init' not in (XNU / 'bsd/kern/bsd_init.c').read_text():
        run('m2a-patch', ['git', 'apply', DEVICE / 'patches/m2a-bsd-init.patch'], XNU)
    # Applied or not, by what each patch adds (a later patch to the same file, m3-darwin-root, makes a
    # reverse dry run of the earlier one fail although it is in).
    for m3, path, mark in (('m3-ufs-root.patch', 'iokit/bsddev/IOKitBSDInit.cpp', 'tb375fc_ufs_ro_rootdev'),
                           ('m3-unsealed-root.patch', 'bsd/kern/bsd_init.c', 'continuing unsealed')):
        if mark not in (XNU / path).read_text():
            run('patch-' + Path(m3).stem, ['patch', '-p1', '-i', DEVICE / 'patches' / m3], XNU)
    if 'tbroot' not in (XNU / 'iokit/bsddev/IOKitBSDInit.cpp').read_text():
        run('patch-m3-darwin-root', ['patch', '-p1', '-i', DEVICE / 'patches/m3-darwin-root.patch'], XNU)
    framebuffer = XNU / 'iokit/Kernel/MiniIOMobileFramebuffer.cpp'
    if 'TB375FC late framebuffer map' not in framebuffer.read_text():
        run('patch-m3-framebuffer-late-map', ['patch', '-p1', '-i',
            DEVICE / 'patches/m3-framebuffer-late-map.patch'], XNU)
    if 'tb375fc_framebuffer_map_touch' not in framebuffer.read_text():
        run('patch-m3-framebuffer-viewport', ['patch', '-p1', '-i',
            DEVICE / 'patches/m3-framebuffer-viewport.patch'], XNU)
    if 'tb375fc_display_power' not in framebuffer.read_text():
        run('patch-m4-backlight-power', ['patch', '-p1', '-i',
            DEVICE / 'patches/m4-backlight-power.patch'], XNU)
    if 'tbfb_portrait' not in framebuffer.read_text():
        run('patch-m4-framebuffer-portrait-fit', ['patch', '-p1', '-i',
            DEVICE / 'patches/m4-framebuffer-portrait-fit.patch'], XNU)
    if 'loader_log_panic_text' not in (XNU / 'osfmk/arm64/loader_return.c').read_text():
        run('patch-m4-panic-text', ['patch', '-p1', '-i', DEVICE / 'patches/m4-panic-text.patch'], XNU)
    if 'loader_return_early' not in (XNU / 'osfmk/arm64/loader_return.c').read_text():
        run('patch-m4-early-return', ['patch', '-p1', '-i', DEVICE / 'patches/m4-early-return.patch'], XNU)
    if '__ARM_AMP__                    1' not in (XNU / 'pexpert/pexpert/arm64/board_config.h').read_text():
        run('patch-m4-amp-topology', ['patch', '-p1', '-i', DEVICE / 'patches/m4-amp-topology.patch'], XNU)
    if 'gic_v3_spi_attach_allowed' not in (XNU / 'osfmk/arm64/gic_v3_irq.c').read_text():
        run('patch-m4-gic-attach-allowed', ['patch', '-p1', '-i', DEVICE / 'patches/m4-gic-attach-allowed.patch'], XNU)
    for patch, source, mark in (
        ('m4-resident-gic.patch', 'osfmk/arm64/gic_v3_irq.c', 'tbresident'),
        ('m4-gic-detach-restore.patch', 'osfmk/arm64/gic_v3_irq.c', 'Keep the slot reserved until'),
        ('m4-resident-return.patch', 'osfmk/arm64/loader_return.c', 'tb375fc_prepare_return'),
        ('m4-mali-sandbox-grant.patch', 'iokit/Kernel/IOUserClient.cpp', 'native_sandbox_grant'),
        ('m4-mali-wc-diagnostics.patch', 'iokit/Kernel/IOMemoryDescriptor.cpp', 'maliWCManagedReports'),
        ('m4-mali-display-fence.patch', 'iokit/Kernel/MiniIOMobileFramebuffer.cpp', 'tbMaliFenceWait'),
        ('m4-mali-frame-timing.patch', 'iokit/Kernel/MiniIOMobileFramebuffer.cpp', 'gTBFrameTimeline'),
        ('m4-mali-fence-wait.patch', 'iokit/Kernel/MiniIOMobileFramebuffer.cpp', 'if (mali_fence_wait)'),
        ('m4-ovl-scanout.patch', 'iokit/Kernel/MiniIOMobileFramebuffer.cpp', 'tbScanoutProbe'),
        ('m4-ovl-direct.patch', 'iokit/Kernel/MiniIOMobileFramebuffer.cpp', '#include "tb375fc_scanout.h"'),
        ('m4-ovl-contiguous-surfaces.patch', 'iokit/Kernel/MiniIOSurface.cpp', 'gSurfaceScanoutBytes'),
        ('m4-ovl-surface-use.patch', 'iokit/Kernel/MiniIOMobileFramebuffer.cpp', 'Publish scanout use-count'),
        ('m4-ovl-protected-pool.patch', 'iokit/Kernel/MiniIOSurface.cpp', 'gScanoutPool'),
        ('m4-ovl-host-retain.patch', 'iokit/Kernel/MiniIOSurface.cpp', 'MiniIOSurfaceRetainHostMemory'),
        ('m4-rg8-host-trace.patch', 'iokit/Kernel/MiniIOSurface.cpp', 'gRG8HostTrace'),
        # Mali does not snoop the CPU's caches: surface memory is cleaned/invalidated to PoC after clears and at lock/unlock.
        ('m4-surface-cache-poc.patch', 'iokit/Kernel/MiniIOSurface.cpp', 'surfacePoC'),
        ('m4-frame-pipeline.patch', 'iokit/Kernel/MiniIOMobileFramebuffer.cpp', 'struct TBFrameTrace'),
        ('m4-dsi-frame-pacing.patch', 'iokit/Kernel/MiniIOMobileFramebuffer.cpp', 'DSI EOF already paced this frame'),
        ('m4-dsi-vsync-phase.patch', 'iokit/Kernel/MiniIOMobileFramebuffer.cpp', 'tbDsiVSyncDue(now, fVSyncTime, hz)'),
        ('m4-fb-swap-inuse.patch', 'iokit/Kernel/MiniIOMobileFramebuffer.cpp', 'gSwapInUse'),
        ('m4-fb-swapwait.patch', 'iokit/Kernel/MiniIOMobileFramebuffer.cpp', 'gSwapWait'),
        # Net VFS + UBC patch: no transient VNOP_MMAP hook to undo later.
        ('m4-host-file-events.patch', 'bsd/kern/ubc_subr.c', 'tb375fc_host_writable_unmap'),
        # APFS 'J' fsctl compatibility on HFSX /private/var for LocalStorageFileProvider (Files.app).
        ('m4-hfs-fp-ioctl.patch', 'bsd/hfs/hfs_readwrite.c', 'APFSIOC_GET_PARENT_SYNCROOT'),
        # Match userland init.c's 4096-byte buffer for /etc/inject.conf (504 B already approached 512 B).
        ('m4-exec-inject-size.patch', 'bsd/kern/kern_exec.c', 'exec_inject_conf[4096]'),
        # Touch-input DVFS boost: jump P clusters to thermal cap on touch down/move without raising idle power.
        ('m4-touch-dvfs-boost.patch', 'bsd/dev/hakios.input.c', 'tb375fc_dvfs_input_boost'),
        # PSCI CPU_SUSPEND deep idle with a boot-processor keeper (kern.tbidle, default off; buntOS 0193-0195)
        ('m4-deep-idle.patch', 'osfmk/arm64/psci_smp.c', 'psci_deep_idle_set'),
    ):
        if mark not in (XNU / source).read_text():
            run('patch-' + Path(patch).stem, ['patch', '-p1', '-i', DEVICE / 'patches' / patch], XNU)
    # patches the per-feature script did not call: miss nothing the author's tree has (console ring = postmortem log).
    for extra in ('m0-user-exception-report.patch', 'm2-fbcon-scaled-console.patch', 'm3-user-exc-backtrace.patch'):
        run('patch-' + Path(extra).stem, ['patch', '-p1', '-i', DEVICE / 'patches' / extra], XNU)
    # the device driver copy is the source of truth; keep the kernel tree's copy identical
    ufs_src, ufs_dst = DEVICE / 'drivers/storage/hakios.tb375fc_ufs_ro.c', XNU / 'bsd/dev/hakios.tb375fc_ufs_ro.c'
    if ufs_src.read_bytes() != ufs_dst.read_bytes():
        shutil.copy2(ufs_src, ufs_dst)
    # Private Awinic data is generated from the device's vendor ACF (+ optional factory aw_cali.bin), never checked into source.
    amp_data = XNU / 'bsd/dev/tb375fc_amp_data.inc'
    if os.environ.get('TB375FC_AUDIO_ACF'):
        acf_path = Path(os.environ['TB375FC_AUDIO_ACF'])
        acf_cmd = ['python3', ROOT / 'bin/tb375fc-audio-acf.py', str(acf_path), '--out', amp_data]
        cali_env = os.environ.get('TB375FC_AUDIO_CALI', '').strip()
        if cali_env and cali_env.lower() != 'none':
            acf_cmd += ['--cali', cali_env]
        elif cali_env.lower() != 'none' and acf_path.with_name('aw_cali.bin').is_file():
            acf_cmd += ['--cali', str(acf_path.with_name('aw_cali.bin'))]
        run('audio-acf', acf_cmd)
    else:
        amp_data.write_text('#define TBA_PROFILE_AVAILABLE 0\n')
    # the watchdog driver (and the read-only SSUSB probe it includes) likewise
    for src, dst in ((DEVICE / 'drivers/watchdog/hakios.tb375fc_wdt.c', XNU / 'bsd/dev/hakios.tb375fc_wdt.c'),
                     (DEVICE / 'drivers/usb/tb375fc_usb_probe.h', XNU / 'bsd/dev/tb375fc_usb_probe.h'),
                     (DEVICE / 'drivers/power/tb375fc_batt.h', XNU / 'bsd/dev/tb375fc_batt.h'),
                     (DEVICE / 'drivers/display/tb375fc_backlight.h', XNU / 'bsd/dev/tb375fc_backlight.h'),
                     (DEVICE / 'drivers/display/tb375fc_scanout.h', XNU / 'iokit/Kernel/tb375fc_scanout.h'),
                     (DEVICE / 'drivers/input/tb375fc_keys.h', XNU / 'bsd/dev/tb375fc_keys.h'),
                     (DEVICE / 'drivers/rtc/tb375fc_rtc.h', XNU / 'bsd/dev/tb375fc_rtc.h'),
                     (DEVICE / 'drivers/audio/tb375fc_amp.h', XNU / 'bsd/dev/tb375fc_amp.h'),
                     (DEVICE / 'drivers/audio/tb375fc_afe.h', XNU / 'bsd/dev/tb375fc_afe.h'),
                     (DEVICE / 'drivers/audio/tb375fc_pcm.h', XNU / 'bsd/dev/tb375fc_pcm.h'),
                     (DEVICE / 'drivers/audio/tb375fc_mic.h', XNU / 'bsd/dev/tb375fc_mic.h'),
                     (DEVICE / 'drivers/bt/tb375fc_bt.h', XNU / 'bsd/dev/tb375fc_bt.h'),
                     (DEVICE / 'drivers/bt/tb375fc_bt_hci.h', XNU / 'bsd/dev/tb375fc_bt_hci.h'),
                     (DEVICE / 'drivers/bt/tb375fc_btsk.h', XNU / 'bsd/dev/tb375fc_btsk.h'),
                     (DEVICE / 'drivers/bt/tb375fc_bt_io.cpp', XNU / 'iokit/Kernel/tb375fc_bt_io.cpp'),
                     (DEVICE / 'drivers/bt/tb375fc_hid.h', XNU / 'bsd/dev/tb375fc_hid.h'),
                     (DEVICE / 'drivers/bt/tb375fc_hid_io.cpp', XNU / 'iokit/Kernel/tb375fc_hid_io.cpp'),
                     (DEVICE / 'drivers/iokit/MiniIOReport.cpp', XNU / 'iokit/Kernel/MiniIOReport.cpp'),
                     (DEVICE / 'drivers/camera/tb375fc_cam.h', XNU / 'bsd/dev/tb375fc_cam.h'),
                     (DEVICE / 'drivers/video/tb375fc_vcp.h', XNU / 'bsd/dev/tb375fc_vcp.h'),
                     (DEVICE / 'drivers/video/tb375fc_venc.h', XNU / 'bsd/dev/tb375fc_venc.h'),
                     (DEVICE / 'drivers/video/tb375fc_vdec_sample.h', XNU / 'bsd/dev/tb375fc_vdec_sample.h'),
                     (DEVICE / 'drivers/probe/tb375fc_probe.h', XNU / 'bsd/dev/tb375fc_probe.h'),
                     (DEVICE / 'drivers/wifi/tb375fc_wifi.h', XNU / 'bsd/dev/tb375fc_wifi.h'),
                     (DEVICE / 'drivers/wifi/tb375fc_wifi_nvram.h', XNU / 'bsd/dev/tb375fc_wifi_nvram.h'),
                     (DEVICE / 'drivers/wifi/tb375fc_wifi_join.h', XNU / 'bsd/dev/tb375fc_wifi_join.h'),
                     (DEVICE / 'drivers/wifi/lx_wpa.c', XNU / 'bsd/dev/lx_wpa.c'),
                     (DEVICE / 'drivers/wifi/lx_wpa.h', XNU / 'bsd/dev/lx_wpa.h'),
                     (DEVICE / 'drivers/thermal/tb375fc_therm.h', XNU / 'bsd/dev/tb375fc_therm.h'),
                     (DEVICE / 'drivers/gpu/tb375fc_gpu.h', XNU / 'bsd/dev/tb375fc_gpu.h'),
                     (DEVICE / 'drivers/memory/tb375fc_dvfsrc.h', XNU / 'bsd/dev/tb375fc_dvfsrc.h'),
                     (DEVICE / 'drivers/power/tb375fc_lpm.h', XNU / 'bsd/dev/tb375fc_lpm.h'),
                     (DEVICE / 'drivers/sensor/tb375fc_scp.h', XNU / 'bsd/dev/tb375fc_scp.h'),
                     (DEVICE / 'drivers/gpu/tb375fc_csffw.inc', XNU / 'bsd/dev/tb375fc_csffw.inc'),
                     (DEVICE / 'drivers/gpu/tb375fc_mali.cpp', XNU / 'iokit/Kernel/tb375fc_mali.cpp'),
                     (DEVICE / 'drivers/gpu/tb375fc_host_memory.c', XNU / 'osfmk/kern/tb375fc_host_memory.c'),
                     (DEVICE / 'drivers/gpu/mali_uapi.h', XNU / 'iokit/Kernel/mali_uapi.h'),
                     (DEVICE / 'drivers/gpu/tb375fc_csffw.inc', XNU / 'iokit/Kernel/tb375fc_csffw.inc'),
                     (DEVICE / 'drivers/cpufreq/tb375fc_dvfs.h', XNU / 'bsd/dev/tb375fc_dvfs.h'),
                     (DEVICE / 'drivers/cpufreq/tb375fc_cpuacct.h', XNU / 'bsd/dev/tb375fc_cpuacct.h'),
                     (DEVICE / 'drivers/cpufreq/tb375fc_cpuacct.h', XNU / 'osfmk/kern/tb375fc_cpuacct.h'),
                     (DEVICE / 'drivers/cpufreq/tb375fc_cpuacct.c', XNU / 'osfmk/kern/tb375fc_cpuacct.c'),
                     (DEVICE / 'drivers/touch/hakios.tb375fc_touch.c', XNU / 'bsd/dev/hakios.tb375fc_touch.c')):
        if not dst.exists() or src.read_bytes() != dst.read_bytes():
            shutil.copy2(src, dst)
    # the Mali-G615 IOKit driver (Ken-u/Mali port, docs/gpu.md G4): always compiled; idle unless tb375fc_gpu.h calls mali_start (tbmali=6)
    iofiles = XNU / 'iokit/conf/files'
    iotext = iofiles.read_text()
    maline = 'iokit/Kernel/tb375fc_mali.cpp            optional iokitcpp\n'
    btline = 'iokit/Kernel/tb375fc_bt_io.cpp           optional iokitcpp\n'
    hidline = 'iokit/Kernel/tb375fc_hid_io.cpp          optional iokitcpp\n'
    repline = 'iokit/Kernel/MiniIOReport.cpp            optional iokitcpp\n'
    for line in (maline, btline, hidline, repline):
        if line not in iotext:
            iotext = iotext.rstrip('\n') + '\n' + line
    if iotext != iofiles.read_text():
        iofiles.write_text(iotext)
    osfiles = XNU / 'osfmk/conf/files'
    ostext = osfiles.read_text()
    acctline = 'osfmk/kern/tb375fc_cpuacct.c             standard\n'
    hostline = 'osfmk/kern/tb375fc_host_memory.c         standard\n'
    for line in (acctline, hostline):
        if line not in ostext:
            ostext = ostext.rstrip('\n') + '\n' + line
    if ostext != osfiles.read_text():
        osfiles.write_text(ostext)
    # PanVK (Mesa util/cache_ops_aarch64.c) reads CTR_EL0 at EL0 for the cache line size: SCTLR_EL1.UCT=1, as Linux sets it
    # (Ken-u/UniXNU-evb10 evb10-sctlr-uct.patch). Without it vk-test died with SIGILL at mrs x9, ctr_el0 (d53b0029), g4res2.
    preg = XNU / 'osfmk/arm64/proc_reg.h'
    ptext = preg.read_text()
    sold = '\t SCTLR_ROP_KEYS_DEFAULT | SCTLR_JOP_KEYS_DEFAULT)\n'
    if 'SCTLR_UCT_ENABLED | SCTLR_ROP_KEYS_DEFAULT' not in ptext:
        if ptext.count(sold) != 1:
            sys.exit('proc_reg.h: SCTLR_EL1_DEFAULT anchor not found')
        preg.write_text(ptext.replace(sold, '\t SCTLR_UCT_ENABLED | SCTLR_ROP_KEYS_DEFAULT | SCTLR_JOP_KEYS_DEFAULT)\n'))
    # wifid reads RSSI_BOUNDS (106) into its device's RSSI_MIN/MAX/THRESHOLD; the threshold is the
    # auto-join minimum. Refused, it stays at WiFiDeviceCreate's placeholder 7 dBm and every saved
    # network is "Below minimum RSSI threshold". IO80211 sends 16 bytes {version 1, min, max, threshold}.
    a80211 = TREE / 'drivers/wifi/hakios.apple80211.c'
    atext = a80211.read_text()
    anchor = '\tcase 15:                                /* the mode: a station (APPLE80211_M_STA) */\n'
    if 'case 106:' not in atext:
        if atext.count(anchor) != 1:
            sys.exit('hakios.apple80211.c: RSSI_BOUNDS anchor not found')
        a80211.write_text(atext.replace(anchor,
            '\tcase 106: {                             /* RSSI_BOUNDS: version, min and max for the bars, auto-join minimum (dBm) */\n'
            '\t\tstatic const int32_t bounds[4] = { 1, -90, -50, -80 };\n\n'
            '\t\treturn give(request, bounds, sizeof(bounds));\n\t}\n' + anchor))
    # the data volume's unmount on the way back lives in the UFS driver; the upstream stub becomes weak
    stubs = XNU / 'bsd/dev/hakios.stubs.c'
    stext = stubs.read_text()
    plain = 'void hakios_var_save_on_return(void) {}         /* no flash'
    if plain in stext and '__attribute__((weak)) ' + plain.split(' {}')[0] not in stext:
        stext = stext.replace(plain, '__attribute__((weak)) void hakios_var_save_on_return(void) {}         /* weak: hakios.tb375fc_ufs_ro.c has the real one; no flash')
    quiesce_plain = 'void hakios_ufs_quiesce(void) {}'
    if quiesce_plain in stext and '__attribute__((weak)) ' + quiesce_plain not in stext:
        stext = stext.replace(quiesce_plain, '__attribute__((weak)) ' + quiesce_plain)
    stubs.write_text(stext)
    # with WIFI_STA but no WIFI: no stub for what hakios.apple80211.c / hakios.wlan.cpp define, and a hakios_wifi_tell
    stext = stubs.read_text()
    two = ('errno_t hakios_apple80211_ioctl(__unused u_long command, __unused void *data) { return EOPNOTSUPP; }\n'
           'void HakiosWLANStart(__unused const char *interface, __unused const uint8_t *address) {}\n#endif\n')
    if 'HAKIOS_WIFI_STA' not in stext:
        if stext.count(two) != 1:
            sys.exit('hakios.stubs.c: Wi-Fi stub anchor not found')
        stubs.write_text(stext.replace(two, '#endif\n#ifndef HAKIOS_WIFI_STA\n' + two[:-len('#endif\n')] +
            '#elif !defined(HAKIOS_WIFI)\n#include <stdarg.h>\n#include <sys/systm.h>\nint hakios_wifi_tell(const char *format, ...)\n{\n'
            '\tchar line[400];\n\tva_list list;\n\n\tva_start(list, format);\n\tvsnprintf(line, sizeof(line), format, list);\n'
            '\tva_end(list);\n\tprintf("%s", line);\n\treturn 0;\n}\n#endif\n'))
    bsd_init = XNU / 'bsd/kern/bsd_init.c'
    text = bsd_init.read_text()
    if 'tb375fc_wdt_init' not in text:
        if text.count(HOOK_AFTER) != 1:
            sys.exit('bsd_init.c: hook anchor not found')
        bsd_init.write_text(text.replace(HOOK_AFTER, HOOK_AFTER + HOOK))
    if a.touch:
        text = bsd_init.read_text()
        if 'tb375fc_touch_init' not in text:
            if text.count(HOOK_AFTER) != 1:
                sys.exit('bsd_init.c: touch hook anchor not found')
            bsd_init.write_text(text.replace(HOOK_AFTER, HOOK_AFTER + TOUCH_HOOK))
        for link, target in ((XNU / 'bsd/dev/tb375fc_touch.h', DEVICE / 'drivers/touch/tb375fc_touch.h'),
                             (XNU / 'bsd/dev/NvtProtocol.h', ROOT / 'stage0/nvt/NvtProtocol.h'),
                             (XNU / 'bsd/dev/NvtProtocol.inc', ROOT / 'stage0/nvt/NvtProtocol.c'),
                             (XNU / 'iokit/Kernel/tb375fc_hid', DEVICE / 'drivers/touch/hid')):
            if not (link.exists() or link.is_symlink()):
                link.symlink_to(os.path.relpath(target, link.parent))
    for name, source in {'tb375fc-ufs-ro.inc': ROOT / 'stage0/ufs_ro.c', 'ufs_ro.h': ROOT / 'stage0/ufs_ro.h'}.items():
        link = XNU / 'bsd/dev' / name
        if not (link.exists() or link.is_symlink()):
            link.symlink_to(os.path.relpath(source, link.parent))
    config = out / 'tb375fc-m3-darwin.config'
    run('defconfig', [sys.executable, TREE / 'tools/hakios-config.py', 'defconfig', 'tb375fc_m3_darwin', '-o', config], TREE)
    if a.touch:
        lines = [line for line in config.read_text().splitlines()
                 if not line.startswith('CONFIG_HAKIOS_TB375FC_TOUCH=')]
        config.write_text('\n'.join(lines) + '\nCONFIG_HAKIOS_TB375FC_TOUCH=y\n')
    # the battery's power source (iokit/Kernel/hakios.battery.cpp) for tb375fc_batt.h; its own
    # Qualcomm loader-cache poller stays off without boot-arg battery=1
    lines = [line for line in config.read_text().splitlines() if not line.startswith('CONFIG_HAKIOS_BATTERY=')
             and line != '# CONFIG_HAKIOS_BATTERY is not set']
    config.write_text('\n'.join(lines) + '\nCONFIG_HAKIOS_BATTERY=y\n')
    # the station surface (hakios.sta/apple80211/wlan) for tb375fc_wifi.h's MT6897 scan driver (tbwifi=8), without ath11k
    if 'driver WIFI_STA' in (TREE / 'drivers/wifi/conf').read_text():
        lines = [line for line in config.read_text().splitlines() if not line.startswith('CONFIG_HAKIOS_WIFI_STA=')
                and line != '# CONFIG_HAKIOS_WIFI_STA is not set']
        config.write_text('\n'.join(lines) + '\nCONFIG_HAKIOS_WIFI_STA=y\n')
    shutil.copy2(config, TREE / '.config')
    if 'tbextramem=1' in boot_tokens:
        patch = DEVICE / 'patches/m4-extra-ram.patch'
        # The shared source may already carry this patch from an earlier build.
        base = ['patch', '--batch', '--fuzz=0', '-p1', '-i', patch]
        if 'tb375fc_extra_ram_active' in (XNU / 'osfmk/arm64/arm_vm_init.c').read_text():
            run('check-m4-extra-ram', [*base, '--reverse', '--dry-run'], XNU)
        else:
            run('check-m4-extra-ram', [*base, '--forward', '--dry-run'], XNU)
            run('patch-m4-extra-ram', [*base, '--forward'], XNU)
    dbg_ckpt = os.environ.get('DBG_CHECKPOINT', '')
    if dbg_ckpt == '8':
        sp = XNU / 'osfmk/arm64/start.s'
        s = sp.read_text()
        anchor = '\t// Return to arm_init()\n\tret\n'
        if s.count(anchor) != 1:
            sys.exit('start.s anchor missing for checkpoint 8 insertion')
        if 'tb375fc dbg cp8' not in s:
            s = s.replace(anchor, '\tLOADER_CHECKPOINT 8 /* tb375fc dbg cp8 */\n' + anchor, 1)
            sp.write_text(s)
    if dbg_ckpt in ('6', '7'):
        ai = XNU / 'osfmk/arm/arm_init.c'
        s = ai.read_text()
        if dbg_ckpt == '6':
            anchor = '\tarm_setup_pre_sign();\n'
            if s.count(anchor) != 1:
                sys.exit('arm_init anchor missing for checkpoint 6 insertion')
            if 'tb375fc dbg cp6' not in s:
                s = s.replace(anchor, '\tloader_checkpoint(6); /* tb375fc dbg cp6 */\n' + anchor, 1)
                ai.write_text(s)
            lr = XNU / 'osfmk/arm64/loader_return.c'
            t = lr.read_text()
            T9 = chr(9); N10 = chr(10)
            old1 = T9 + 'return (uint64_t)va + loader_stub_slot[3];' + N10 + '}'
            new1 = (T9 + 'uint64_t v = (uint64_t)va;' + N10 + N10 +
                    T9 + '/* tb375fc vp-phase: in the V=P phase (start.s .. arm_vm_init) a kernel pointer is' + N10 +
                    T9 + ' * already a physical address; only the KVA range needs loader_stub_slot[3] added. */' + N10 +
                    T9 + 'if (v < 0xffff000000000000ULL) {' + N10 + T9 + T9 + 'return v;' + N10 + T9 + '}' + N10 +
                    T9 + 'return v + loader_stub_slot[3];' + N10 + '}')
            if 'tb375fc vp-phase' not in t:
                if t.count(old1) != 1:
                    sys.exit('loader_return static_kvtophys anchor missing: %d' % t.count(old1))
                t = t.replace(old1, new1, 1)
            old2 = T9 + 'if (PE_parse_boot_argn("bootcpu", &own_core, sizeof(own_core))) {'
            new2 = T9 + 'if (PE_state.bootArgs != NULL && PE_parse_boot_argn("bootcpu", &own_core, sizeof(own_core))) {'
            if 'PE_state.bootArgs != NULL' not in t:
                if t.count(old2) != 1:
                    sys.exit('loader_return bootcpu anchor missing: %d' % t.count(old2))
                t = t.replace(old2, new2, 1)
            lr.write_text(t)
        else:
            anchor = '\tarm_slide_rebase_and_sign_image();\n'
            if s.count(anchor) != 1:
                sys.exit('arm_init anchor missing for checkpoint 7 insertion')
            if 'tb375fc dbg cp7' not in s:
                s = s.replace(anchor, anchor + '\tloader_checkpoint(7); /* tb375fc dbg cp7 */\n', 1)
                ai.write_text(s)
    # Do not inherit a userland tree's XNU_SRC; xnu-build.sh would cd there and skip the real compile.
    run('kernel-build', ['make', 'SHELL=/bin/bash', 'kernel', f'JOBS={a.jobs}'], TREE,
        env={'XNU_SRC': str(XNU)}, drop=('XNU_SRC',))
    shutil.copy2(TREE / 'hakios-kernel', out / 'hakios-kernel')
    (out / 'boot-args.txt').write_text(boot_args + '\n')
    run('payload', [sys.executable, TREE / 'xnuloader/mkpayload.py', '-o', out / 'payload.bin',
                    'kernel=' + str(out / 'hakios-kernel'), 'ramdisk=' + str(out / 'root.apfs'),
                    *(['touchfw=' + str(FW)] if a.touch else []),
                    '--cmdline', boot_args], TREE)
    os.environ['IPADOS_XNU_PAYLOAD'] = str(out / 'payload.bin')
    # Use the selected userland's own identity, never reuse the iPhone identity for an iPad profile.
    identity = userland_tree / 'xnuloader/identity.h'
    if not identity.is_file():
        dt = ([sysimage / Path(profile['members']['DeviceTree']).name] if profile else [])
        run('mkidentity', ['bash', userland_tree / 'xnuloader/mkidentity.sh', *dt], userland_tree)
    run('identity-header', [sys.executable, ROOT / 'bin/tb375fc-identity-header.py', identity,
                            out / 'identity-stage0.h', *(['--profile', profile_path] if profile else [])])
    os.environ['STAGE0_IDENTITY'] = str(out / 'identity-stage0.h')
    dbg_ckpt = os.environ.get('DBG_CHECKPOINT', '')
    stage0_args = [sys.executable, ROOT / 'bin/ipados-stage0-build.py', '--variant', 'ufs-link-reset-read-m1b',
                   '--xnu-checkpoint', dbg_ckpt or '0']
    if not dbg_ckpt:
        stage0_args += ['--xnu-rtclock', '--xnu-ufs-ro', '--ufs-root-super', out / 'system.apfs', '--ramdisk1']
    stage0_args += ['--xnu-memory-high', '--wdt', '30', '--smp', str(a.smp), '--display-console',
                    *(['--touch'] if a.touch else []), '--out', out / 'offline-stage0']
    run('offline-stage0', stage0_args)
    r = json.loads((out / 'offline-stage0/result.json').read_text())
    print(json.dumps({'passed': r['passed'], 'candidate': r['boot_candidate'], 'ufs_root': r.get('ufs_root'),
                      'userland_tree': str(userland_tree), 'product': profile.get('product', 'iPhone10,3')}, indent=2))


if __name__ == '__main__':
    main()
