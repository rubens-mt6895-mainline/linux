# Rubens Microtrust ISEE

This kernel module is derived from the GPL-2.0 MT6895 Android driver in `android_kernel_xiaomi_mt6895-lineage-23.0/drivers/tee/teei/400`. File headers retain the original copyrights and license identifiers. The Rubens configuration sets `CONFIG_MICROTRUST_TEE_SUPPORT=m`. A normal kernel modules build produces `drivers/tee/teei/isee.ko`, which sysmod installs under the matching kernel release.

The board needs the Microtrust UTOS device, GIC SPI 189 and the firmware's no-map shared-memory reservation. The Rubens kernel replaces the loader DTB with its embedded DTB. Rebuild **Image and the external board DTB** when bringing the recorded [Rubens kernel change](https://github.com/rubens-mt6895-mainline/linux/commit/de2e4339e4c00348cae989ef08c74d07debdd83a) into a fresh kernel checkout. The module verifies the firmware-reported address and size against the live tree and checks that every page is outside the kernel linear map before registering the transport.

On the tested 8 GiB Rubens, the firmware reports a 12 MiB pool at 0x23f000000. Linux 7.3 applies default kthread affinity after the first wakeup. The original pre-wakeup scheduling call left the switch thread allowed on CPUs 0–7. The port now uses `kthread_bind()` and the stock CPU7 selection. With firmware boot enabled and CPU7 online, it issues the stock secure-context migration request before waking the bound thread.

On kernel `7.3.6-g5b9dd33cc1fe-dirty`, the live worker mask was CPU7 alone. Stage one ran on CPU7 with the 512 KiB VFS buffer at 0x40100000 and the 256 KiB log at 0x40080000. The first SMC returned 0x45. The factory daemon reached `TEEI BOOT All Completed` and its initialization ioctl returned zero after the test supplied the storage-ready notification for its mounted private tmpfs. The test used no Android property service.

The `bta_loader` client opened and closed a session to factory TA `08030000000000000000000000000000` and returned `0xffff0008` (item not found) for an absent UUID. The daemon read the matching TA file from the read-only vendor mount. In the same test the `tta` path returned zero status and session zero for both UUIDs, so its response alone cannot confirm a working TA.

The module defaults to discovery mode (`allow_stage1=N`) and stays resident until reboot because firmware can retain shared queue addresses. The Bionic launcher's `tee teei_daemon` mode provides private ISEE nodes and temporary data storage. The Rubens distro fingerprint service opts into firmware startup when the reader is requested.
