# Build VGMSCCK3.ROM and VGMSCCK2.UF2

This source snapshot is the receiver component from the DeskTop Orchestra v0.1.31 third-party source archive. It was prepared from the MSXpi receiver working tree based on commit `2f99bf0e7e2397fa373955713a6376a863cab388`. Use the source tag below for the distributed versions. That earlier commit is the base of the snapshot.

| File | Build inputs |
| --- | --- |
| `VGMSCCK3.ROM` | [Z80 source](z80/psg_batch.s), [Makefile](z80/Makefile), SDCC 4.0.0 (`sdasz80`, `sdldz80`, `makebin`) |
| `VGMSCCK2.UF2` | [CMake project](CMakeLists.txt), [C and PIO source](src/), Raspberry Pi Pico (RP2040), CMake 3.22.1, arm-none-eabi GCC 10.3.1, Pico SDK 2.2.0, TinyUSB 0.18.0 and picotool 2.2.0 |

Verified on WSL / Ubuntu 22.04. The documented builds reproduce both binary files byte for byte against the DeskTop Orchestra v0.1.31 and VGMStation v0.2.24 Windows ZIPs.

## Build and verify

Install the host tools. The versions above are the versions used for the comparison.

```sh
sudo apt install git make sdcc cmake gcc-arm-none-eabi build-essential \
  libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib python3

git clone --branch receiver-vgmscck3-vgmscck2 https://github.com/emef2247/msxpi-pico-playground.git
cd msxpi-pico-playground

git clone https://github.com/raspberrypi/pico-sdk.git ../pico-sdk-2.2.0
git -C ../pico-sdk-2.2.0 checkout a1438dff1d38bd9c65dbd693f0e5db4b9ae91779
git -C ../pico-sdk-2.2.0 submodule update --init --recursive
git -C ../pico-sdk-2.2.0/lib/tinyusb rev-parse HEAD
# Expected TinyUSB commit: 86ad6e56c1700e85f1c5678607a762cfe3aa2f47

make -C vgm_receiver/z80

# Release date embedded by the Pico SDK: Jan 1, 2027 UTC.
# Set it before configuring and building in a fresh directory.
export SOURCE_DATE_EPOCH=1798761600
cmake -S vgm_receiver -B build/receiver-k3-k2 \
  -DPICO_SDK_PATH="$(cd ../pico-sdk-2.2.0 && pwd)" \
  -DPICO_BOARD=pico -DCMAKE_BUILD_TYPE=Release
cmake --build build/receiver-k3-k2 --parallel

mkdir -p build/receiver-check
cp vgm_receiver/z80/build/vgmscck3.rom build/receiver-check/VGMSCCK3.ROM
cp build/receiver-k3-k2/psg_batch.uf2 build/receiver-check/VGMSCCK2.UF2
(cd build/receiver-check && sha256sum -c ../../vgm_receiver/SHA256SUMS)
```

The SDK selects picotool 2.2.0 (`a7eb3988f0645239185fadb4e25d8279478c2dbb`) when it builds picotool from source. A current-date build in the verified environment differed from the distributed UF2 only in the SDK's embedded build date. Using the recorded `SOURCE_DATE_EPOCH` in a clean build produced an exact match.

## License

The receiver source is distributed under the repository's [MIT license](../LICENSE). The firmware build also uses [Pico SDK](licenses/LICENSE.Pico-SDK.txt) and [TinyUSB](licenses/LICENSE.TinyUSB.txt). These dependencies retain their own copyright and license notices.
