#include "storage.h"

#include <InternalFileSystem.h>  // InternalFS + raw LittleFS v1 API (via _getFS())
#include <Arduino.h>
#include <assert.h>
#include <stdio.h>               // snprintf
#include <string.h>

#include "../errors.h"           // err::report
#include "shotlog.h"             // record self-check + smoke test

namespace storage {
namespace {

bool     s_begun  = false;
uint32_t s_bootId = 0;

const char* BOOT_KEY = "boot";      // the persistent boot counter blob
const char* TMP_PATH = "/blob.tmp"; // scratch for atomic write-then-rename

const char* MSG_MOUNT_FAIL = "Flash storage failed to mount - settings and shot log are unavailable";
const char* MSG_BOOT_FAIL  = "Flash storage could not save the boot id - shot log keys may repeat";
const char* MSG_FRESH      = "Flash storage initialized on first use (formatted fresh)";
const char* MSG_SAVE_FAIL  = "Flash storage could not save a setting";

// "/name" -> out. Returns false if it would not fit.
bool makePath(const char* name, char* out, size_t n) {
  int w = snprintf(out, n, "/%s", name);
  return w > 0 && (size_t)w < n;
}

// Atomic blob write: fresh temp -> write -> close(sync) -> rename over the target.
// LittleFS rename is atomic, so the previous value is never left half-overwritten.
bool writeFileAtomic(const char* path, const void* data, size_t len) {
  lfs_t* fs = InternalFS._getFS();
  lfs_remove(fs, TMP_PATH);  // discard any orphan from an interrupted prior save

  lfs_file_t f;
  if (lfs_file_open(fs, &f, TMP_PATH, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC) < 0) {
    err::report("storage", MSG_SAVE_FAIL, err::Severity::WARN);
    return false;
  }
  lfs_ssize_t w  = (len == 0) ? 0 : lfs_file_write(fs, &f, data, len);
  int         cc = lfs_file_close(fs, &f);   // close syncs -> durable temp
  if (w < 0 || (size_t)w != len || cc < 0) {
    lfs_remove(fs, TMP_PATH);
    err::report("storage", MSG_SAVE_FAIL, err::Severity::WARN);
    return false;
  }
  if (lfs_rename(fs, TMP_PATH, path) < 0) {  // atomic replace
    lfs_remove(fs, TMP_PATH);
    err::report("storage", MSG_SAVE_FAIL, err::Severity::WARN);
    return false;
  }
  return true;
}

// Read a whole file into buf (<= maxlen). Returns bytes read, or -1 if absent.
int readFile(const char* path, void* buf, size_t maxlen) {
  lfs_t* fs = InternalFS._getFS();
  lfs_file_t f;
  if (lfs_file_open(fs, &f, path, LFS_O_RDONLY) < 0) return -1;  // NOENT -> absent
  lfs_ssize_t n = lfs_file_read(fs, &f, buf, maxlen);
  lfs_file_close(fs, &f);
  return (n < 0) ? -1 : (int)n;
}

}  // namespace

bool begin() {
  if (s_begun) return true;

  // Mount; the core's InternalFS::begin() erases + formats + remounts on first use
  // (InternalFileSystem.cpp:133-152).
  if (!InternalFS.begin()) {
    err::report("storage", MSG_MOUNT_FAIL, err::Severity::FAULT);
    return false;
  }

  // Load-and-increment the persistent boot counter (join-spec P5): strictly
  // increasing across power cycles so (boot_id, device_seq) is globally unique.
  uint32_t old = 0;
  int n = loadBlob(BOOT_KEY, &old, sizeof(old));
  bool fresh = (n < 0);                                    // no boot key yet = first use
  uint32_t next = (n == (int)sizeof(old)) ? old + 1 : 1;   // virgin device starts at 1

  // Persist the new value BEFORE handing it out, so a shot can never be logged
  // under a boot_id that did not survive the power cycle.
  if (!saveBlob(BOOT_KEY, &next, sizeof(next))) {
    err::report("storage", MSG_BOOT_FAIL, err::Severity::FAULT);
    return false;
  }
  s_bootId = next;
  s_begun  = true;

  if (fresh) err::report("storage", MSG_FRESH, err::Severity::INFO);
  return true;
}

uint32_t bootId() { return s_bootId; }

bool saveBlob(const char* name, const void* data, size_t len) {
  char path[40];
  if (!makePath(name, path, sizeof(path))) return false;
  return writeFileAtomic(path, data, len);
}

int loadBlob(const char* name, void* buf, size_t maxlen) {
  char path[40];
  if (!makePath(name, path, sizeof(path))) return -1;
  return readFile(path, buf, maxlen);
}

}  // namespace storage

// ---- self-test entry points (declared in storage.h; call from TEST mode) -----
// Pure logic lives in the shot-log module (record pack/unpack + capacity asserts).
bool storage_selfcheck() {
  bool ok = shotlog::selfcheck();
  assert(ok);
  return ok;
}

bool storage_smoketest() {
  const char* OK_MSG   = "Flash blob store OK (save, load, verify, delete)";
  const char* FAIL_MSG = "Flash blob store smoke test failed - save/verify mismatch";
  bool ok = true;

  // Blob round-trip on a throwaway key.
  const uint8_t pat[8] = {0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x23, 0x45, 0x67};
  uint8_t rd[8] = {0};
  if (!storage::saveBlob("_smoke", pat, sizeof(pat))) {
    err::report("storage", FAIL_MSG, err::Severity::WARN);
    ok = false;
  } else {
    int n = storage::loadBlob("_smoke", rd, sizeof(rd));
    bool match = (n == (int)sizeof(pat)) && (memcmp(pat, rd, sizeof(pat)) == 0);
    lfs_remove(InternalFS._getFS(), "/_smoke");  // clean up the test blob
    err::report("storage", match ? OK_MSG : FAIL_MSG,
                match ? err::Severity::INFO : err::Severity::WARN);
    ok &= match;
  }

  // Shot record round-trip (throwaway file; never a real session).
  ok &= shotlog::smoketest();
  return ok;
}
