#pragma once
// Host driver for the OMD-C core: configuration through the AXI4-Lite
// registers (omdc_regs.hpp) and the reader of the snapshot record ring
// (snapshot_record.hpp).
//
// `Bus` is anything with
//     std::uint32_t read32(std::uint32_t offset);
//     void write32(std::uint32_t offset, std::uint32_t value);
//     void wait();            // called between polls (sleep, or advance a simulation)
// On the card it is the PCIe BAR (mmap of the resource file); in
// hw/tb/tb_omdc_system.cpp it is an AXI4-Lite master driving the RTL, so this
// code is tested against the RTL before there is a board.
//
// Bring-up order: probe() -> wait_ready() (the book engine clears its
// memories after reset) -> clock, hold time, channel table, recovery pairs ->
// pause() -> book depth, spread tables, securities -> resume() ->
// start_ring() -> traffic. Securities can be changed later the same way
// (pause, write, resume): events queue in the event FIFO meanwhile.

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string_view>
#include <vector>

#include "obl/hwmodel/book_engine.hpp"
#include "obl/hwmodel/omdc_regs.hpp"
#include "obl/hwmodel/snapshot_record.hpp"

namespace obl::hwmodel {

template <class Bus>
class OmdcDriver {
 public:
  struct Params {
    int ch_w = 0, slot_w = 0, dmax = 0, nrec = 0, ntab = 0, evq_aw = 0, tick_bits = 0, ncnt = 0;
  };

  explicit OmdcDriver(Bus& bus) : bus_(bus) {}

  // Checks the ID and version and reads the build parameters.
  bool probe() {
    if (bus_.read32(regs::ID) != regs::kId) return false;
    if ((bus_.read32(regs::VERSION) >> 16) != (regs::kVersion >> 16)) return false;
    const std::uint32_t p0 = bus_.read32(regs::PARAMS0), p1 = bus_.read32(regs::PARAMS1);
    p_.ch_w = static_cast<int>(p0 & 0xFF);
    p_.slot_w = static_cast<int>((p0 >> 8) & 0xFF);
    p_.dmax = static_cast<int>((p0 >> 16) & 0xFF);
    p_.nrec = static_cast<int>(p0 >> 24);
    p_.ntab = static_cast<int>(p1 & 0xFF);
    p_.evq_aw = static_cast<int>((p1 >> 8) & 0xFF);
    p_.tick_bits = static_cast<int>((p1 >> 16) & 0xFF);
    p_.ncnt = static_cast<int>(p1 >> 24);
    ctrl_ = bus_.read32(regs::CTRL);
    return true;
  }
  const Params& params() const { return p_; }

  std::uint32_t status() { return bus_.read32(regs::STATUS); }
  // Polls STATUS until all bits of `mask` are set (false after `polls` tries).
  bool wait_status(std::uint32_t mask, std::uint64_t polls = 1'000'000) {
    for (std::uint64_t i = 0; i < polls; ++i) {
      if ((status() & mask) == mask) return true;
      bus_.wait();
    }
    return false;
  }
  // After reset the book engine clears its memories (about 2^17 cycles).
  bool wait_ready(std::uint64_t polls = 1'000'000) { return wait_status(regs::kStEngineIdle, polls); }

  // ---------------------------------------------------------------- time and arbitration
  void set_clock_mhz(double mhz) {
    bus_.write32(regs::TIME_INC, static_cast<std::uint32_t>(std::llround(1000.0 / mhz * (1 << 24))));
  }
  void set_time_inc(std::uint32_t fixed_8_24) { bus_.write32(regs::TIME_INC, fixed_8_24); }
  void load_time(std::uint64_t ns) {
    bus_.write32(regs::TIME_LOAD_LO, static_cast<std::uint32_t>(ns));
    bus_.write32(regs::TIME_LOAD_HI, static_cast<std::uint32_t>(ns >> 32));
    bus_.write32(regs::TIME_CMD, 1);
  }
  std::uint64_t time() {
    const std::uint32_t lo = bus_.read32(regs::TIME_LO);  // latches the upper half
    return (static_cast<std::uint64_t>(bus_.read32(regs::TIME_HI)) << 32) | lo;
  }
  void set_hold_ns(std::uint64_t ns) { write64(regs::HOLD_NS_LO, ns); }
  void set_dedup_ns(std::uint64_t ns) { write64(regs::DEDUP_NS_LO, ns); }
  void set_late_join(bool on) { set_ctrl(regs::kCtrlLateJoin, on); }
  void flush(bool on) { set_ctrl(regs::kCtrlFlush, on); }

  // Channel table entry: (destination IP, UDP port) -> (channel, line).
  void set_channel(int entry, std::uint32_t ip, std::uint16_t port, std::uint32_t channel, bool line_b,
                   bool valid = true) {
    bus_.write32(regs::TAB_IP, ip);
    bus_.write32(regs::TAB_PORT, port);
    bus_.write32(regs::TAB_COMMIT, (static_cast<std::uint32_t>(entry) & 0xFF) | ((channel & 0xFF) << 8) |
                                       (line_b ? 1u << 16 : 0u) | (valid ? 1u << 31 : 0u));
  }
  // Recovery pair: the refresh channel that restores the real-time channel.
  void set_recovery_pair(int pair, std::uint32_t refresh_ch, std::uint32_t rt_ch, bool valid = true) {
    bus_.write32(regs::REC_COMMIT, (static_cast<std::uint32_t>(pair) & 0xFF) | ((refresh_ch & 0xFF) << 8) |
                                       ((rt_ch & 0xFF) << 16) | (valid ? 1u << 31 : 0u));
  }

  // ---------------------------------------------------------------- book engine tables (while paused)
  // Holds the book engine and waits until it has finished the event in hand.
  bool pause(std::uint64_t polls = 1'000'000) {
    set_ctrl(regs::kCtrlPause, true);
    return wait_status(regs::kStEngineIdle, polls);
  }
  void resume() { set_ctrl(regs::kCtrlPause, false); }

  // The price ladder's memory region (HBM / DDR, byte address, 8-byte
  // aligned, ladder_bytes() long). Set while paused, before the first event.
  void set_ladder_base(std::uint64_t base) { write64(regs::LAD_BASE_LO, base); }
  // One word per book side and tick plus the L0 bitmap words; book sides =
  // 2^(SLOT_W + 2) ({slot, generation, side}).
  static constexpr std::uint64_t ladder_bytes(int slot_w, int tick_bits) {
    const int x = slot_w + 2 + tick_bits;
    return ((1ull << x) + (1ull << (x - 6))) * 8;
  }
  std::uint64_t ladder_bytes() const { return ladder_bytes(p_.slot_w, p_.tick_bits); }
  void set_book(int depth, int bucket_bits) {
    bus_.write32(regs::BOOK_CFG, (static_cast<std::uint32_t>(depth) & 0xF) |
                                     ((static_cast<std::uint32_t>(bucket_bits) & 0x1F) << 8));
  }
  void set_spread_table(int table, const HwSpread& h) {
    for (int b = 0; b < kMaxBands; ++b) {
      const auto& d = h.band[static_cast<std::size_t>(b)];
      bus_.write32(regs::BAND_LO, static_cast<std::uint32_t>(b == 0 ? h.min : d.lo));
      bus_.write32(regs::BAND_UPPER, static_cast<std::uint32_t>(d.upper));
      bus_.write32(regs::BAND_STEP, static_cast<std::uint32_t>(d.step));
      bus_.write32(regs::BAND_BASE, d.base);
      bus_.write32(regs::BAND_RECIP_LO, static_cast<std::uint32_t>(d.recip));
      bus_.write32(regs::BAND_RECIP_HI, static_cast<std::uint32_t>(d.recip >> 32));
      bus_.write32(regs::BAND_COMMIT, (static_cast<std::uint32_t>(b) & 0xF) |
                                          ((static_cast<std::uint32_t>(table) & 7) << 8) |
                                          (b < h.nbands ? 1u << 31 : 0u));
    }
  }
  // Subscribes SecurityCode `sec` in book slot `slot` (both the security
  // table entry and the slot's own entry).
  void set_security(std::uint32_t slot, std::uint32_t sec, int spread_table, std::uint32_t channel,
                    bool valid = true) {
    bus_.write32(regs::SEC_COMMIT, (sec & 0x1FFFF) | ((slot & 0xFFF) << 17) | (valid ? 1u << 31 : 0u));
    bus_.write32(regs::SLOT_CFG, (sec & 0x1FFFF) | ((static_cast<std::uint32_t>(spread_table) & 7) << 20) |
                                     ((channel & 0xFF) << 24));
    bus_.write32(regs::SLOT_COMMIT, (slot & 0xFFF) | (valid ? 1u << 31 : 0u));
  }

  // ---------------------------------------------------------------- counters
  std::uint32_t counter(int index) { return bus_.read32(regs::COUNTERS + 4u * static_cast<std::uint32_t>(index)); }
  std::uint32_t counter(std::string_view name) { return counter(regs::counter_index(name)); }
  std::vector<std::uint32_t> counters() {
    std::vector<std::uint32_t> v(regs::kCounterNames.size());
    for (std::size_t i = 0; i < v.size(); ++i) v[i] = counter(static_cast<int>(i));
    return v;
  }

  // ---------------------------------------------------------------- frame injector
  // Test frames into the core's MAC inputs without a network (frame_inject.sv).
  // set_inject_mode(mask): bit 0 port A, bit 1 port B take frames from the
  // injector (their MAC is ignored); waits until the selection is in effect
  // (it changes only between frames). inject() waits for the previous frame,
  // writes the buffer and plays it into `port`; frames shorter than 60 bytes
  // are not padded (the parser does not need it).
  bool has_injector() { return (bus_.read32(regs::VERSION) & 0xFFFF) >= 1; }
  bool set_inject_mode(std::uint32_t mask, std::uint64_t polls = 1'000'000) {
    bus_.write32(regs::INJ_MODE, mask & 3u);
    for (std::uint64_t i = 0; i < polls; ++i) {
      if (((bus_.read32(regs::INJ_STATUS) >> regs::kInjSelShift) & 3u) == (mask & 3u)) return true;
      bus_.wait();
    }
    return false;
  }
  bool inject_busy() { return (bus_.read32(regs::INJ_STATUS) & regs::kInjBusy) != 0; }
  bool inject_wait(std::uint64_t polls = 1'000'000) {
    for (std::uint64_t i = 0; i < polls; ++i) {
      if (!inject_busy()) return true;
      bus_.wait();
    }
    return false;
  }
  bool inject(int port, const std::uint8_t* frame, std::size_t len, bool mac_err = false,
              std::uint64_t polls = 1'000'000) {
    if (len == 0 || len > regs::kInjBufBytes) return false;
    if (!inject_wait(polls)) return false;
    for (std::size_t i = 0; i < len; i += 4) {
      std::uint32_t w = 0;
      for (std::size_t k = 0; k < 4 && i + k < len; ++k) w |= std::uint32_t{frame[i + k]} << (8 * k);
      bus_.write32(regs::INJ_BUF + static_cast<std::uint32_t>(i), w);
    }
    bus_.write32(regs::INJ_LEN, static_cast<std::uint32_t>(len));
    bus_.write32(regs::INJ_GO, (port ? 1u : 0u) | (mac_err ? 2u : 0u));
    return true;
  }
  std::uint32_t injected() { return bus_.read32(regs::INJ_COUNT); }

  // ---------------------------------------------------------------- snapshot ring
  // (Re)starts the record ring at `base` (64-byte aligned, 2^log2 records of
  // record_lines(depth) * 64 bytes): stops the output, waits until it is idle,
  // resets it (record index 0) and starts it again.
  bool start_ring(std::uint64_t base, int log2, std::uint64_t polls = 1'000'000) {
    if (!stop_ring(polls)) return false;
    write64(regs::RING_BASE_LO, base);
    bus_.write32(regs::RING_LOG2, static_cast<std::uint32_t>(log2));
    bus_.write32(regs::RING_CONSUMED, 0);
    set_ctrl(regs::kCtrlSnapEnable, true);
    return true;
  }
  bool stop_ring(std::uint64_t polls = 1'000'000) {
    set_ctrl(regs::kCtrlSnapEnable, false);
    return wait_status(regs::kStSnapIdle | regs::kStAxiIdle, polls);
  }
  // Tells the card how many records the host has taken (frees ring slots).
  void ack(std::uint32_t consumed) { bus_.write32(regs::RING_CONSUMED, consumed); }
  std::uint32_t records_dropped() { return bus_.read32(regs::SNAP_DROPPED); }
  std::uint32_t records_started() { return bus_.read32(regs::REC_STARTED); }

 private:
  void set_ctrl(std::uint32_t bit, bool on) {
    ctrl_ = on ? (ctrl_ | bit) : (ctrl_ & ~bit);
    bus_.write32(regs::CTRL, ctrl_);
  }
  void write64(std::uint32_t lo_off, std::uint64_t v) {
    bus_.write32(lo_off, static_cast<std::uint32_t>(v));
    bus_.write32(lo_off + 4, static_cast<std::uint32_t>(v >> 32));
  }

  Bus& bus_;
  Params p_;
  std::uint32_t ctrl_ = 0;
};

// Reads records from the ring in host memory in order. next() returns None
// until the next record is completely written (its last line carries the
// expected index), then Ok with the record (Bad if it does not decode; it is
// skipped). The caller passes consumed() to OmdcDriver::ack() now and then
// (every few records is enough; the card only stops when the ring is full).
// The ring must be 64-byte aligned; the host is little endian.
class RingReader {
 public:
  enum class Poll { None, Ok, Bad };

  RingReader(const volatile std::uint8_t* base, int log2, int depth)
      : base_(base), n_(1u << log2), lines_(record_lines(depth)) {}

  Poll next(Record& r) {
    const std::size_t slot = consumed_ & (n_ - 1);
    const volatile std::uint8_t* rec = base_ + slot * static_cast<std::size_t>(lines_) * 64;
    if (*reinterpret_cast<const volatile std::uint32_t*>(rec + (lines_ - 1) * 64 + 60) != consumed_) return Poll::None;
    std::atomic_thread_fence(std::memory_order_acquire);  // the lines before the last one are in place
    std::vector<Line> v(static_cast<std::size_t>(lines_));
    for (int l = 0; l < lines_; ++l)
      for (int b = 0; b < 64; ++b) v[static_cast<std::size_t>(l)][static_cast<std::size_t>(b)] = rec[l * 64 + b];
    const bool ok = unpack_record(v, r);
    ++consumed_;
    if (!ok) ++bad_;
    return ok ? Poll::Ok : Poll::Bad;
  }
  std::uint32_t consumed() const { return consumed_; }
  std::uint64_t bad_records() const { return bad_; }

 private:
  const volatile std::uint8_t* base_;
  std::uint32_t n_;
  int lines_;
  std::uint32_t consumed_ = 0;
  std::uint64_t bad_ = 0;
};

}  // namespace obl::hwmodel
