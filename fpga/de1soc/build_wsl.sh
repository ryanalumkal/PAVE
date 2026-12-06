#!/usr/bin/env bash
# Build and program the DE1-SoC rig from WSL with Quartus Prime Lite installed on Windows.
#
#   fpga/de1soc/build_wsl.sh            compile; the .sof lands in fpga/de1soc/output_files/
#   fpga/de1soc/build_wsl.sh program    program the last build over the board's USB-Blaster
#   fpga/de1soc/build_wsl.sh jtag       list the JTAG chain (is the board connected?)
#
# Quartus on Windows doesn't work reliably on \\wsl$ paths, so the sources are copied to
# %TEMP%\pioemu_fpga and built there. Windows programs are started through cmd.exe via
# /init, which also works when WSL's .exe interop is not registered (e.g. with systemd).
#
# QUARTUS overrides the install (default C:\intelFPGA_lite\20.1\quartus). The Lite edition
# needs no license; Standard needs one. JTAG_DEVICE is the FPGA's position in the chain
# (default 2: the HPS comes first on a DE1-SoC).
set -euo pipefail

QUARTUS=${QUARTUS:-'C:\intelFPGA_lite\20.1\quartus'}
JTAG_DEVICE=${JTAG_DEVICE:-2}
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)

win() {  # run a Windows command line through cmd.exe
  (cd /mnt/c && /init /mnt/c/Windows/System32/cmd.exe /c "$@" 2>&1 | tr -d '\r')
}

wintemp=$(win 'echo %TEMP%' | tail -1)
build_win="$wintemp\\pioemu_fpga"
build=$(wslpath -u "$build_win")
proj_win="$build_win\\fpga\\de1soc"

run_bat() {  # write a batch file into the build dir and run it there
  printf '@echo off\r\ncd /d %s\r\n%s\r\nexit /b %%ERRORLEVEL%%\r\n' "$proj_win" "$1" > "$build/fpga/de1soc/run.bat"
  win "$proj_win\\run.bat"
}

case "${1:-build}" in
  build)
    rm -rf "$build"
    mkdir -p "$build/src" "$build/fpga/de1soc"
    cp "$repo/src/project.v" "$build/src/"
    cp "$repo/fpga/pio_pair.v" "$build/fpga/"
    cp "$here"/de1soc.{qpf,qsf,sdc} "$here/de1soc_top.v" "$build/fpga/de1soc/"
    echo "Compiling in $build_win ..."
    if ! run_bat "\"$QUARTUS\\bin64\\quartus_sh.exe\" --flow compile de1soc > build.log 2>&1"; then
      grep -E "^Error|Error \(" "$build/fpga/de1soc/build.log" | head -20
      exit 1
    fi
    rm -rf "$here/output_files"
    cp -r "$build/fpga/de1soc/output_files" "$here/"
    grep -E "Logic utilization|Total registers|Total pins" "$here/output_files/de1soc.fit.summary"
    if grep -q "Slack : -" "$here/output_files/de1soc.sta.summary"; then
      echo "TIMING FAILED: see output_files/de1soc.sta.summary"; exit 1
    fi
    echo "Timing met. Bitstream: fpga/de1soc/output_files/de1soc.sof"
    ;;
  program)
    [ -f "$build/fpga/de1soc/output_files/de1soc.sof" ] || { echo "Build first"; exit 1; }
    run_bat "\"$QUARTUS\\bin64\\quartus_pgm.exe\" -m jtag -o \"p;output_files\\de1soc.sof@$JTAG_DEVICE\""
    ;;
  jtag)
    run_bat "\"$QUARTUS\\bin64\\jtagconfig.exe\""
    ;;
  *)
    echo "usage: $0 [build|program|jtag]"; exit 2
    ;;
esac
