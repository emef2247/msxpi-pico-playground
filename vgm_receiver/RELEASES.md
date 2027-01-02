# Receiver versions / 受信側のバージョン対応表

| PC application version | MSX receiver ROM | RP2040 firmware | Source tag |
| --- | --- | --- | --- |
| DeskTop Orchestra v0.1.31 / [VGMStation v0.2.24](https://github.com/emef2247/VGMStation/releases/tag/v0.2.24) | `VGMSCCK3.ROM` | `VGMSCCK2.UF2` | [`receiver-vgmscck3-vgmscck2`](https://github.com/emef2247/msxpi-pico-playground/tree/receiver-vgmscck3-vgmscck2/vgm_receiver) |

The same two binaries were shipped with both applications. The binary names are independent because the ROM and Pico firmware can change separately. See [build instructions](https://github.com/emef2247/msxpi-pico-playground/blob/receiver-vgmscck3-vgmscck2/vgm_receiver/BUILD.md) and [SHA-256 checksums](https://github.com/emef2247/msxpi-pico-playground/blob/receiver-vgmscck3-vgmscck2/vgm_receiver/SHA256SUMS).

## Recording a new pair / 更新時の記録

For each distributed pair, tag the source commit as `receiver-<rom-name>-<uf2-name>` using the lowercase base filenames. If a new build retains both filenames, give its tag a new revision suffix. Record both binary filenames and SHA-256 hashes, pinned dependencies and tool versions, build parameters, and the applications that ship the pair. Verify the hashes against the files **inside the final application ZIPs**. Record the comparison result in the version table and include the source tag with the receiver binaries in future packages. Keep existing tags and their checksum files available for previous releases.
