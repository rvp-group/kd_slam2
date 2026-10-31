#pragma once
#include <string>
#include <cstdint>
#include <memory>

namespace kd_net {

  struct TCPSocket {
    TCPSocket() = default;

    ~TCPSocket();

    TCPSocket(const TCPSocket&) = delete;
    TCPSocket& operator=(const TCPSocket&) = delete;

    bool connectTo(const std::string& ipAddress, int port);
    int sendData(const uint8_t* src, size_t s);
    int sendData(const std::string& s);
    int receiveData(uint8_t* dest, size_t capacity);
    void closeConnection();

    // Bind + listen, this socket becomes the listening socket
    bool listen(uint16_t port, int backlog = 5);

    // Blocks for one incoming connection, null on error
    std::unique_ptr<TCPSocket> accept();

    int _socket_fd = -1;

  protected:
    TCPSocket(int fd) : _socket_fd(fd) {}
  };
}
