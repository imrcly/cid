#pragma once
#include <stdint.h>
#include <stddef.h>
/*
 * Persistence layer for CID -- a tiny blob/settings store on the Adafruit nRF52
 * core's InternalFileSystem (LittleFS on internal flash). This is the on-device
 * durable memory the survey pipeline (join-spec P4/P5) and calibration build on.
 *
 * Flash region (cited from the installed core, NOT guessed) -----------------
 *   InternalFileSytem/src/InternalFileSystem.cpp:29  LFS_FLASH_ADDR = 0xED000 (nRF52840)
 *   InternalFileSytem/src/InternalFileSystem.cpp:34  size = 7 * FLASH_NRF52_PAGE_SIZE
 *   InternalFileSytem/src/flash/flash_nrf5x.h:30     FLASH_NRF52_PAGE_SIZE = 4096
 *     => region = 7 * 4096 = 28672 B (28 KB), spanning 0xED000 .. 0xF4000.
 *   InternalFileSystem.cpp:35  LFS_BLOCK_SIZE = 128  => 224 blocks.
 *   LittleFS is v1.6 (Adafruit_LittleFS/src/littlefs/lfs.h:24 LFS_VERSION 0x00010006):
 *     dynamic wear-levelling across all 224 blocks, power-loss-resilient metadata
 *     (each metadata-pair commit is CRC'd and atomic), copy-on-write data blocks.
 *
 * No collision with the app or SoftDevice -----------------------------------
 *   Linker cores/nRF5/linker/nrf52840_s140_v6.ld:8
 *     FLASH (rx): ORIGIN = 0x26000, LENGTH = 0xED000 - 0x26000  (= 0xC7000 = 815104,
 *     exactly boards/cid_mainboard.json "maximum_size"). The app image occupies
 *     [0x26000, 0xED000); the S140 v6.1.1 SoftDevice sits below 0x26000; the LFS
 *     region begins precisely at 0xED000 where the app region ends, and ends at
 *     0xF4000 below the bootloader. App and filesystem are ADJACENT, never overlap.
 *
 * Atomicity ------------------------------------------------------------------
 *   saveBlob() is write-to-temp + rename. LittleFS lfs_rename is atomic (an
 *   in-place metadata commit when the destination exists, lfs.c lfs_rename), so a
 *   power cut during a save leaves the PREVIOUS blob fully intact -- the new bytes
 *   either replace it completely or not at all.
 *
 * Threading ------------------------------------------------------------------
 *   All storage calls run in loop context (same single context as the shot ring
 *   and err ring). No other task touches InternalFS, so no locking is needed here.
 *
 * begin() ORDER (integration note) -------------------------------------------
 *   storage::begin() MUST run before sap6/shot bring-up: it establishes bootId(),
 *   which the shot log keys every row on (join-spec P5). Bring it up right after
 *   Serial/err, before Sap6Link::begin() and any shot::capture().
 */
namespace storage {

// Mount InternalFS (formats on first use), then load-and-increment the persistent
// boot_id. Returns false only if the flash filesystem cannot be brought up at all
// (reported as a FAULT). Safe to call once; the first call does the work.
bool begin();

// This power cycle's boot_id: persistent and STRICTLY INCREASING across power
// cycles (join-spec P5), so (boot_id, device_seq) is globally unique. Starts at 1
// on a virgin device; 0 is never a live boot_id. Valid only after begin().
uint32_t bootId();

// Store a named blob atomically (temp + rename). name is a short key
// ("cal", "mode", "units", ...); it becomes "/name" in the filesystem. Returns
// false on any write/rename failure (reported). Overwrites any previous value.
bool saveBlob(const char* name, const void* data, size_t len);

// Load a named blob into buf (up to maxlen bytes). Returns the number of bytes
// read, or -1 if the blob does not exist. If the stored blob is larger than
// maxlen, only maxlen bytes are copied and maxlen is returned.
int loadBlob(const char* name, void* buf, size_t maxlen);

}  // namespace storage

// ---- Self-test entry points (call from TEST mode; NEVER run automatically) ----
// Pure logic only: shot-record pack/unpack round-trip against hand-computed byte
// vectors + capacity arithmetic asserts. Touches no hardware and no filesystem.
bool storage_selfcheck();

// Runtime smoke test: exercises the real flash (blob save/load/delete + a shot
// record round-trip on a throwaway file), reporting plain sentences via err. Does
// NOT touch any real survey session file. Returns true iff every step passed.
bool storage_smoketest();
