#!/usr/bin/env python3
import hashlib, json, plistlib, shutil, subprocess, zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SDK = ROOT / 'MacKernelSDK'
LILU = ROOT / 'Lilu.kext' / 'Contents' / 'Resources'
SRC = ROOT / 'drr_companion' / 'kern_drr_companion.cpp'
OUT = ROOT / 'build' / 'RELEASE'
DIST = ROOT / 'build' / 'dist'
DIST.mkdir(parents=True, exist_ok=True)

name = 'DRRCompanion'
version = '1.0.0'
bundle = OUT / f'{name}.kext' / 'Contents'
(bundle / 'MacOS').mkdir(parents=True, exist_ok=True)
objdir = OUT / f'{name}_obj'
objdir.mkdir(parents=True, exist_ok=True)

sources = [SRC, LILU / 'Library' / 'plugin_start.cpp']
base = [
    'xcrun', 'clang++', '-arch', 'x86_64', '-std=c++17', '-O2', '-g',
    '-fapple-kext', '-fno-exceptions', '-fno-rtti', '-fno-stack-protector',
    '-fno-builtin', '-fno-asynchronous-unwind-tables', '-mno-red-zone',
    '-nostdinc', '-mmacosx-version-min=10.6', '-DAPPLE_KEXT_ASSERTIONS=1',
    '-DKERNEL', '-DKERNEL_PRIVATE', '-DDRIVER_PRIVATE', '-D__APPLE__', '-D__MACH__',
    '-DAPPLE', '-DNeXT', '-fno-common', '-fasm-blocks', '-mmmx', '-msse', '-msse2',
    '-msse3', '-mssse3', '-mfpmath=sse', '-ftree-vectorize', '-fno-non-call-exceptions',
    '-DPRODUCT_NAME=' + name, '-DMODULE_VERSION=' + version,
    '-I' + str(SDK / 'Headers'), '-I' + str(LILU),
    '-Wall', '-Wno-unused-parameter', '-Wno-deprecated-declarations', '-Wno-unused-function',
    '-Wno-unused-variable', '-Wno-ossharedptr-misuse',
]
objs = []
for s in sources:
    o = objdir / (s.stem + '.o')
    subprocess.run(base + ['-c', str(s), '-o', str(o)], check=True)
    objs.append(str(o))

exe = bundle / 'MacOS' / name
subprocess.run([
    'xcrun', 'ld', '-arch', 'x86_64', '-kext', '-undefined', 'dynamic_lookup',
    '-no_fixup_chains', '-macos_version_min', '10.6',
    '-o', str(exe), *objs, str(SDK / 'Library' / 'x86_64' / 'libkmod.a')
], check=True)

libs = {x: '10.0.0' for x in [
    'com.apple.kpi.bsd', 'com.apple.kpi.dsep', 'com.apple.kpi.iokit',
    'com.apple.kpi.libkern', 'com.apple.kpi.mach', 'com.apple.kpi.unsupported'
]}
libs['com.apple.iokit.IOPCIFamily'] = '1.1'
libs['as.vit9696.Lilu'] = '1.2.0'
ident = 'com.huawei.DRRCompanion'
info = {
    'CFBundleIdentifier': ident,
    'CFBundleExecutable': name,
    'CFBundleName': name,
    'CFBundlePackageType': 'KEXT',
    'CFBundleVersion': version,
    'CFBundleShortVersionString': version,
    'OSBundleCompatibleVersion': version,
    'OSBundleRequired': 'Root',
    'OSBundleLibraries': libs,
    'IOKitPersonalities': {
        ident: {
            'CFBundleIdentifier': ident,
            'IOClass': name,
            'IOMatchCategory': name,
            'IOProviderClass': 'IOResources',
            'IOResourceMatch': 'IOKit',
        }
    },
}
(bundle / 'Info.plist').write_bytes(plistlib.dumps(info))
subprocess.run(['xcrun', 'strip', '-S', str(exe)], check=True)

symbols = subprocess.check_output(['xcrun', 'nm', str(exe)], text=True)
if ' _kmod_info' not in symbols:
    raise RuntimeError('Missing required _kmod_info symbol in DRRCompanion!')
unresolved = subprocess.check_output(['xcrun', 'nm', '-u', str(exe)], text=True)
if 'cxa_atexit' in unresolved.lower():
    raise RuntimeError('Found forbidden __cxa_atexit symbol:\n' + unresolved)
print('CLEAN: _kmod_info PRESENT AND ZERO CXA SYMBOLS IN DRRCompanion!')

zip_path = DIST / 'DRRCompanion-RELEASE.zip'
with zipfile.ZipFile(zip_path, 'w', zipfile.ZIP_DEFLATED) as zf:
    for p in (OUT / f'{name}.kext').rglob('*'):
        if p.is_file():
            zf.write(p, p.relative_to(OUT))
print(f'Packaged {zip_path} ({zip_path.stat().st_size} bytes)')
