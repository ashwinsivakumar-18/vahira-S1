// Copyright 2026 SS Automation
// SPDX-License-Identifier: Apache-2.0
#include "vahira_hardware/canopen_master.hpp"

#include <chrono>
#include <cstdio>

namespace vahira_hardware
{

bool CanOpenMaster::nmt(NmtCommand cmd, uint8_t node_id)
{
  const uint8_t data[2] = {static_cast<uint8_t>(cmd), node_id};
  return bus_.send(0x000, data, 2);
}

bool CanOpenMaster::sync()
{
  return bus_.send(0x080, nullptr, 0);
}

bool CanOpenMaster::heartbeat(uint8_t own_node_id, uint8_t nmt_state)
{
  const uint8_t data[1] = {nmt_state};
  return bus_.send(0x700 + own_node_id, data, 1);
}

bool CanOpenMaster::sdo_write(
  uint8_t node_id, uint16_t index, uint8_t subindex, uint32_t value, uint8_t size,
  std::string & error, int timeout_ms)
{
  uint8_t cs = 0;
  switch (size) {
    case 1: cs = 0x2F; break;
    case 2: cs = 0x2B; break;
    case 4: cs = 0x23; break;
    default:
      error = "unsupported SDO size";
      return false;
  }
  const uint8_t data[8] = {
    cs,
    static_cast<uint8_t>(index & 0xFF), static_cast<uint8_t>(index >> 8), subindex,
    static_cast<uint8_t>(value & 0xFF), static_cast<uint8_t>((value >> 8) & 0xFF),
    static_cast<uint8_t>((value >> 16) & 0xFF), static_cast<uint8_t>((value >> 24) & 0xFF)};

  if (!bus_.send(0x600 + node_id, data, 8)) {
    error = "CAN send failed";
    return false;
  }

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  const uint32_t reply_id = 0x580 + node_id;
  while (std::chrono::steady_clock::now() < deadline) {
    can_frame f{};
    if (!bus_.receive(f, 5)) {
      continue;
    }
    const bool same_object = f.can_dlc >= 4 && f.data[1] == data[1] && f.data[2] == data[2] &&
      f.data[3] == subindex;
    if (f.can_id != reply_id || !same_object) {
      pending_.push_back(f);   // PDO / EMCY etc. arriving meanwhile
      if (pending_.size() > 256) {pending_.pop_front();}
      continue;
    }
    if (f.data[0] == 0x60) {
      return true;
    }
    if (f.data[0] == 0x80) {
      const uint32_t code = static_cast<uint32_t>(f.data[4]) |
        (static_cast<uint32_t>(f.data[5]) << 8) |
        (static_cast<uint32_t>(f.data[6]) << 16) | (static_cast<uint32_t>(f.data[7]) << 24);
      error = sdo_abort_to_string(code);
      return false;
    }
  }
  error = "SDO timeout (no reply from node)";
  return false;
}

bool CanOpenMaster::poll(can_frame & frame)
{
  if (!pending_.empty()) {
    frame = pending_.front();
    pending_.pop_front();
    return true;
  }
  return bus_.receive(frame, 0);
}

std::string sdo_abort_to_string(uint32_t code)
{
  const char * text = "unknown";
  switch (code) {
    case 0x05040000: text = "SDO protocol timed out"; break;
    case 0x06010000: text = "unsupported access to object"; break;
    case 0x06010002: text = "attempt to write a read-only object"; break;
    case 0x06020000: text = "object does not exist"; break;
    case 0x06040041: text = "object cannot be mapped to PDO"; break;
    case 0x06040042: text = "PDO length exceeded"; break;
    case 0x06070010: text = "data type mismatch"; break;
    case 0x06090011: text = "sub-index does not exist"; break;
    case 0x06090030: text = "value range exceeded"; break;
    case 0x08000020: text = "cannot transfer / store data"; break;
    case 0x08000022: text = "not allowed in current device state"; break;
    default: break;
  }
  char buf[96];
  std::snprintf(buf, sizeof(buf), "SDO abort 0x%08X (%s)", code, text);
  return buf;
}

}  // namespace vahira_hardware
