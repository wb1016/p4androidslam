# ESP-IDF patches

The firmware builds on ESP-IDF v6.1 or newer. Most cards work without local
changes. Apply a patch only when the corresponding symptom appears.

## exFAT cards are rejected

If an exFAT-formatted SDXC card fails to mount with `FR_NO_FILESYSTEM`, the
FatFs build still has exFAT disabled. From the ESP-IDF checkout:

```bash
git apply /path/to/p4androidslam/firmware/patches/ffconf-exfat.patch
```

This sets `FF_FS_EXFAT=1`. The firmware configuration already enables long
file names and volume labels, which the exFAT code path requires.

## SD example build breaks after the exFAT patch

The stock `examples/storage/sd_card/sdmmc` project expands the volume-label
symbol even though its default is off. Add `CONFIG_FATFS_USE_LABEL=y` to that
example's `sdkconfig.defaults` if you build it in the same tree.
