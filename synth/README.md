# Local synthesis / area / STA

Quick area and timing feedback against the real IHP SG13CMOS5L library, with no
LibreLane/Docker needed. Use the GitHub `gds` workflow (or a local LibreLane run) for the real P&R numbers.

## Setup (macOS arm64, as used on 2026-12-24)

```sh
# 1. PDK (sparse checkout of IHP-Open-PDK at the revision LibreLane 3.1.0 / ttihp27a CI pins)
mkdir -p ~/pdk && cd ~/pdk && git init -q ihp-open-pdk && cd ihp-open-pdk
git remote add origin https://github.com/IHP-GmbH/IHP-Open-PDK.git
git sparse-checkout init --no-cone
git sparse-checkout set '/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/' \
  '/ihp-sg13cmos5l/libs.ref/*/lib/' '/ihp-sg13cmos5l/libs.ref/*/lef/' '/ihp-sg13cmos5l/libs.ref/*/verilog/' \
  '/ihp-sg13cmos5l/libs.tech/librelane/' '/ihp-sg13cmos5l/libs.ref/sg13cmos5l_sram' \
  '/ihp-sg13g2/libs.ref/sg13g2_sram/'
git fetch --depth 1 --filter=blob:none origin e73adb4045731ddec21634146d536380057f6a26
git checkout FETCH_HEAD
# (alternative, untested here: full PDK via ciel, which is what LibreLane itself uses)
export PDK_ROOT=~/pdk/ihp-open-pdk        # scripts default to this

# 2. Yosys + SymbiYosys + solvers: YosysHQ oss-cad-suite (see formal/README.md)
#    synth.sh uses ~/tools/oss-cad-suite/bin/yosys if present, else `yosys` on PATH.

# 3. OpenSTA (optional, for sta.sh): built from source
brew install cmake bison flex eigen swig tcl-tk
git clone --depth 1 https://github.com/ivmai/cudd.git ~/tools/src/cudd
git clone --depth 1 https://github.com/The-OpenROAD-Project/OpenSTA.git ~/tools/src/OpenSTA
# The CommandLineTools MacOSX27.0 SDK on this machine has .tbd files that ld rejects
# ("unknown architecture arm64e.x1"); building against the 26.5 SDK works:
export SDKROOT=/Library/Developer/CommandLineTools/SDKs/MacOSX26.5.sdk
(cd ~/tools/src/cudd && ./configure --prefix=$HOME/tools/cudd && make -j8 && make install)
mkdir ~/tools/src/OpenSTA/build && cd ~/tools/src/OpenSTA/build
cmake .. -DBUILD_TESTS=OFF -DCMAKE_BUILD_TYPE=Release -DCUDD_DIR=$HOME/tools/cudd \
  -DCMAKE_INSTALL_PREFIX=$HOME/tools/opensta \
  -DBISON_EXECUTABLE=/opt/homebrew/opt/bison/bin/bison \
  -DFLEX_EXECUTABLE=/opt/homebrew/opt/flex/bin/flex -DFLEX_INCLUDE_DIR=/opt/homebrew/opt/flex/include \
  -DTCL_LIBRARY=/opt/homebrew/opt/tcl-tk/lib/libtcl9.1.dylib \
  -DTCL_INCLUDE_PATH=/opt/homebrew/opt/tcl-tk/include/tcl-tk
make -j8 && make install      # -> ~/tools/opensta/bin/sta (OpenSTA 3.2.0)
```

## Usage

```sh
synth/synth.sh                         # top_module + source_files from info.yaml
synth/synth.sh -t mytop a.v b.v        # explicit
synth/synth.sh -c slow -p 20 -D FOO    # corner, period (ns), defines
synth/synth.sh -k                      # keep hierarchy: per-module areas in out/stat.txt
synth/synth.sh -m $PDK_ROOT/ihp-sg13cmos5l/libs.ref/sg13cmos5l_sram/lib/RM_IHPSG13_1P_64x16_c2_typ_1p20V_25C.lib  # count SRAM macro area
synth/sta.sh                           # OpenSTA on out/<top>.netlist.v, slow corner
synth/sta.sh -c typ
```

Outputs are in `synth/out/`: `summary.txt` (cells, area, % of the 8x4 core),
`stat.txt`, `<top>.netlist.v`, `yosys.log`, `sta_<corner>.rpt`.

The flow mirrors LibreLane's Yosys step: flatten, the PDK latch map, dfflibmap, `abc -D
<period>`, tie cells, and the PDK `synth_exclude.cells` as dont_use.
The 8x4 core area is 1,208,173 µm² (186 rows × 3580 sites of 0.48 × 3.78 µm).
The template's `PL_TARGET_DENSITY_PCT` of 60 % gives about 725k µm² of cells.

`memtest/` holds the 64×16 DFF / latch / SRAM area experiments behind
`docs/memory_options.md`. `dummy/` is a small module for checking the scripts.
