#!/usr/bin/env python3
# Convert a kd_ouster dump <base>.{json,ts,dat} (written by ouserver) to a
# standard pcap + Ouster metadata json, readable by ouster-ros
# (replay_pcap.launch.xml), ouster-sdk and Ouster Studio.
#
# <base>.json: {"channels": [...], "host": ..., "ouster_metadata": {...}}
# <base>.ts:   one line per packet: host_ts channel offset size
#              channel 0: lidar, 1: imu
# <base>.dat:  the raw udp payloads, back to back
#
# The pcap timestamp of each packet is the sensor clock read from the packet:
#   lidar (LEGACY): timestamp_ns of the first column (bytes 0..7)
#   imu   (LEGACY): gyro_timestamp_ns (bytes 16..23)
#
# usage: dat2pcap.py <base> <out.pcap>
#   writes <out.pcap> and <out>.json (the sensor metadata only)

import json
import os
import socket
import struct
import sys

def ip_checksum(header):
    total = 0
    for i in range(0, len(header), 2):
        total += (header[i] << 8) + header[i + 1]
    while total > 0xffff:
        total = (total & 0xffff) + (total >> 16)
    return (~total) & 0xffff


def make_frame(src_ip, dst_ip, port, payload):
    udp_length = 8 + len(payload)
    udp = struct.pack("!HHHH", port, port, udp_length, 0)

    ip_length = 20 + udp_length
    ip = bytearray(struct.pack("!BBHHHBBH4s4s",
                               0x45, 0, ip_length, 0, 0, 64, 17, 0, src_ip, dst_ip))
    checksum = ip_checksum(ip)
    ip[10] = checksum >> 8
    ip[11] = checksum & 0xff

    # ethernet: dst mac, src mac, ethertype ipv4
    eth = b"\xff" * 6 + b"\x00" * 6 + b"\x08\x00"
    return eth + bytes(ip) + udp + payload


def main():
    if len(sys.argv) != 3:
        print("usage: dat2pcap.py <base> <out.pcap>")
        sys.exit(1)
    base = sys.argv[1]
    pcap_path = sys.argv[2]

    with open(base + ".json") as f:
        log = json.load(f)
    metadata = log["ouster_metadata"]
    params = metadata["config_params"]
    if params["udp_profile_lidar"] != "LEGACY" or params["udp_profile_imu"] != "LEGACY":
        sys.exit("only LEGACY profiles supported (the sensor stamp offsets differ)")
    ports = [params["udp_port_lidar"], params["udp_port_imu"]]
    stamp_offsets = [0, 16]

    metadata_path = os.path.splitext(pcap_path)[0] + ".json"
    with open(metadata_path, "w") as f:
        json.dump(metadata, f, indent=2)

    src_ip = socket.inet_aton(socket.gethostbyname(log["host"]))
    dst_ip = bytes([127, 0, 0, 1])
    counts = [0, 0]
    dat_size = os.path.getsize(base + ".dat")

    with open(base + ".ts") as ts, open(base + ".dat", "rb") as dat, open(pcap_path, "wb") as pcap:
        # pcap global header: magic (ns resolution), v2.4, snaplen, linktype ethernet
        pcap.write(struct.pack("<IHHiIII", 0xa1b23c4d, 2, 4, 0, 0, 262144, 1))

        for line in ts:
            _, channel, offset, size = (int(v) for v in line.split())
            # after a crash the .ts can run past the .dat
            if offset + size > dat_size:
                print("truncated dump, stopping")
                break
            dat.seek(offset)
            payload = dat.read(size)
            stamp_ns = struct.unpack_from("<Q", payload, stamp_offsets[channel])[0]
            counts[channel] += 1

            frame = make_frame(src_ip, dst_ip, ports[channel], payload)
            seconds = stamp_ns // 1000000000
            nanoseconds = stamp_ns % 1000000000
            pcap.write(struct.pack("<IIII", seconds, nanoseconds, len(frame), len(frame)))
            pcap.write(frame)

    print("lidar packets:", counts[0])
    print("imu packets:  ", counts[1])
    print("wrote", pcap_path, "and", metadata_path)


if __name__ == "__main__":
    main()
