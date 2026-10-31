#pragma once
#include <cstdint>
#include <vector>
#include <string>
#include <thread>
#include <fstream>
#include "kd_slam/utils/tqueue_.h"

// one chunk received from a device, as it goes to disk
struct Packet {
  uint64_t ts = 0;      // host CLOCK_MONOTONIC [ns]
  int channel = 0;
  std::vector<uint8_t> payload;
};

// writes the packets to <base>.dat (raw bytes back to back) and
// <base>.ts (one line per packet: ts channel offset size).
// push never blocks: if the queue is full the packet is dropped and counted
struct PacketLogger {
  PacketLogger(int capacity=2000);
  ~PacketLogger();
  void open(const std::string& base_filename); // opens the files, starts the writer
  void close();                                // drains the queue, joins the writer
  void push(uint64_t ts, int channel, const uint8_t* data, size_t size);
  int numDrops() const {return _queue.num_drops;}
protected:
  void _writer();
  kd_slam::utils::TQueue_<Packet> _queue;
  std::vector<char> _dat_buf, _ts_buf;
  std::ofstream _dat, _ts;
  std::thread _writer_th;
};
