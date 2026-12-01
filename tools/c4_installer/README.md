# KovaPilot C4 initial-installer candidate

**Experimental prerelease — no successful C4 installation or boot has been verified.**
This is a native initial-setup installer, not an APK or an openpilot update package.
Do not execute it over an existing installation. Initial installation replaces
`/data/openpilot`; recovery and backup must be arranged before a deliberate device test.

## Target and scope

- Repository: https://github.com/janpoo6427/kovapilot.git
- Branch: `release` (rolling branch, NOT pinned by this installer).
- Observed remote release head on 2026-12-01:
  `d30d3f9c966fe48aed79a312dd6a7257994d37d4`.
- This does NOT install `master-jh` and does not guarantee that newer features on
  that branch are present. Publishing this installer does not merge those branches.
- Existing `/data/continue.sh` causes the template installer to skip cloning;
  running it on an already configured device is not a clean-install test.

## Reproduce without executing the installer

Run in an isolated directory with Python 3 and HTTPS access:

```
python3 fetch_template.py
python3 test_direct_installer.py
python3 build_direct_installer.py official-template.elf kovapilot-c4-candidate.elf
```

The fetcher uses the C4-style device header and verifies the exact template digest.
The generator refuses unknown templates, then replaces only two reserved strings.
It does not compile or execute the ELF. Both output filename and companion JSON
must be unused; preserve existing artifacts rather than overwrite a published file.

## Provenance and validation limits

Template: https://installer.comma.ai/commaai/release-mici
Headers: `User-Agent: AGNOSSetup-20.6`, `X-openpilot-device-type: mici`.
Template SHA256:
`bb7a3a760371754e92755a0d3e7f525dd99219df8c248a95dc4cf8ced629cf55`.
Candidate SHA256:
`cda9a7639010846f385f8aaf0ff1d0be0e893f9cdde362e7f92f01b2b6bde4f7`.
Size: 2,051,392 bytes, ELF64 little-endian AArch64. 31 bytes differ, all within
reserved repository/branch string slots; program headers and size unchanged.
The inherited Build ID is NOT provenance for the modified binary. The exact
upstream build commit/toolchain has not been established.

Related source (not attested exact source of binary):
https://github.com/commaai/openpilot/blob/dc87154266d3d8bb2b68671c16b40a7e254c1118/openpilot/selfdrive/ui/installer/installer.cc

Earlier worker test: recursive shallow clone of the target release succeeded;
245 LFS objects across seven repositories matched sizes/hashes. This worker had
Git LFS configured; it does NOT prove fresh AGNOS dependency/filter behavior.
The x86_64 worker cannot validate the ARM64 graphical installer, its Adreno/GBM
libraries, or C4 boot. ELF download success is not execution/boot success.

## Publication and URL checks

Publish immutable versioned assets as a prerelease, with this README, manifest,
checksums and applicable license notices. Do not label the artifact stable.
Use the binary asset download URL, not the GitHub Release HTML URL. Verify the
published file using the same UA/device headers, HTTPS redirect chain, size and
SHA256. No actual device serial is required for this network-only verification.
Keep a versioned URL for rollback; do not overwrite existing assets.

Device installation/boot validation is a separate authorized operation, performed
stationary with recovery available. No CAN, safety, driving-control, model or
application code is changed by this packaging work.

## Runtime and redistribution notices

The target declares AGNOS 20.6; its launcher may update AGNOS and reboot.
Native symbol requirements include GLIBC_2.38 and GLIBCXX_3.4.30. This is
not a compatibility guarantee for older OS versions. Include THIRD_PARTY_NOTICES.md
and all licenses/ texts with every binary distribution.
