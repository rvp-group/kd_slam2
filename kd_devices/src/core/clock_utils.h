#pragma once
#include <stdint.h>
#include <sys/time.h>

inline struct timespec timeval2timespec(const struct timeval& tv){
  struct timespec ts;
  ts.tv_sec  = tv.tv_sec;
  ts.tv_nsec = tv.tv_usec * 1000;
  return ts;
}

inline struct timeval timespec2timeval(const struct timespec& ts) {
  struct timeval tv;
  tv.tv_sec  = ts.tv_sec;
  tv.tv_usec = ts.tv_nsec / 1000;
  return tv;
}

inline uint64_t timespec2nsec(const struct timespec& ts) {
  return ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

inline struct timespec nsec2timespec(uint64_t t) {
  struct timespec ts;
  ts.tv_sec  = t/1000000000LL;
  ts.tv_nsec = t-(ts.tv_sec*1000000000LL);
  return ts;
}

inline struct timeval msec2timeval(int t) {
    struct timeval tv;
    tv.tv_sec = t/1000;
    tv.tv_usec = (t-1000*tv.tv_sec)*1000;
    return tv;
}

inline uint64_t timeval2nsec(const struct timeval& tv) {
  return tv.tv_sec*1000000000LL+tv.tv_usec*1000LL;
}
