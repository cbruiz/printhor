#!/bin/sh
# Flashes an RP2040 board with picotool, without a debug probe: the cargo runner of the RP2040
# boards (see .cargo/config.toml), or by hand:
#
#   hwi-boards/printhor-hwi_rp_2040/flash-picotool.sh <firmware.elf>
#
# 1. A board running printhor is rebooted in BOOTSEL mode through the reset interface of its USB
#    device (VID:PID c0de:cafe). `picotool load -f` can not do it in one step: it waits for a
#    BOOTSEL device with the serial number of the application, and the RP2040 ROM has its own.
# 2. The ELF is written, verified and started.
#
# The first time (a board running another firmware), put it in BOOTSEL mode by hand: hold BOOT,
# press and release RESET, then release BOOT.
set -e

ELF="$1"
VID="${PRINTHOR_USB_VID:-0xc0de}"
PID="${PRINTHOR_USB_PID:-0xcafe}"

if [ -z "$ELF" ]; then
    echo "usage: $0 <firmware.elf>" >&2
    exit 2
fi

# `picotool info` only succeeds with a board in BOOTSEL mode
if ! picotool info >/dev/null 2>&1; then
    echo "Rebooting the board in BOOTSEL mode..."
    # Bounded: a picotool that does not return (libusb on macOS, with a firmware that reboots
    # before completing the request) is stopped after 5 s
    picotool reboot -u -f --vid "$VID" --pid "$PID" >/dev/null 2>&1 &
    reboot_pid=$!
    waited=0
    while kill -0 "$reboot_pid" 2>/dev/null; do
        waited=$((waited + 1))
        if [ "$waited" -gt 10 ]; then
            echo "picotool reboot did not return: stopped" >&2
            kill "$reboot_pid" 2>/dev/null || true
            break
        fi
        sleep 0.5
    done
    wait "$reboot_pid" 2>/dev/null || true
    tries=0
    until picotool info >/dev/null 2>&1; do
        tries=$((tries + 1))
        if [ "$tries" -gt 20 ]; then
            echo "No RP2040 in BOOTSEL mode: hold BOOT, press and release RESET, release BOOT" >&2
            exit 1
        fi
        sleep 0.5
    done
fi

picotool load -v -x -t elf "$ELF"
