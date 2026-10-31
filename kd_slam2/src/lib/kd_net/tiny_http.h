#pragma once
#include <cstdint>
#include <string>
#include <list>
#include <vector>
#include <map>
#include <functional>
#include "tcp_socket.h"
namespace kd_net {
  struct HTTPRequest{
    std::string version = "HTTP/1.1";
    std::string method;        // "GET"
    std::string path;
    std::list<std::pair<std::string, std::string> > headers;// stuff
    std::vector<char> payload;
    std::vector<char> toByteArray() const;
    std::unique_ptr<TCPSocket> conn;
  };

  struct HTTPResponse{
    std::string version = "HTTP/1.1";
    int status = 0;
    std::string reason;
    std::multimap<std::string, std::string >  headers;// stuff
    std::vector<char> payload;

    std::vector<char> toByteArray(bool write_length=true) const;
  };

  HTTPResponse sendRequest(const HTTPRequest& req, std::string host, uint16_t port);

  // Reads one request off an accepted connection, method empty on error
  HTTPRequest receiveRequest(TCPSocket& sock);

  struct HttpServer {
    volatile bool _run=true;
    bool listen(uint16_t port);
    void spin();  // blocking accept loop, one request per connection
    void stop();
    std::function<HTTPResponse(HTTPRequest&)> on_request;
    TCPSocket socket;
  };
}
