// Copyright 2026 SS Automation
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <linux/can.h>

#include <cstdint>
#include <deque>
#include <string>

#include "amr100_hardware/socket_can.hpp"

namespace amr100_hardware
{

/// CiA 301 services needed by the AMR: NMT, SYNC, heartbeat producer, expedited SDO download.
class CanOpenMaster
{
public:
  enum NmtCommand : uint8_t
  {
    NMT_START = 0x01,
    NMT_STOP = 0x02,
    NMT_PRE_OPERATIONAL = 0x80,
    NMT_RESET_NODE = 0x81,
    NMT_RESET_COMMUNICATION = 0x82,
  };

  explicit CanOpenMaster(SocketCan & bus)
  : bus_(bus) {}

  bool nmt(NmtCommand cmd, uint8_t node_id);     ///< node_id 0 = all nodes
  bool sync();
  bool heartbeat(uint8_t own_node_id, uint8_t nmt_state = 0x05);

  /// Expedited SDO download (write). size = 1, 2 or 4 bytes. Blocks up to timeout_ms.
  bool sdo_write(
    uint8_t node_id, uint16_t index, uint8_t subindex, uint32_t value, uint8_t size,
    std::string & error, int timeout_ms = 100);

  /// Next received frame (frames buffered while waiting for SDO replies come first).
  bool poll(can_frame & frame);

private:
  SocketCan & bus_;
  std::deque<can_frame> pending_;
};

/// Human readable CiA 301 SDO abort code.
std::string sdo_abort_to_string(uint32_t code);

}  // namespace amr100_hardware
