#include "srrg_boss/serializable.h"
#include "core/clock_utils.h"
#include "cam/v4l_cam.h"
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <cstring>

#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <asm/types.h>
#include <linux/videodev2.h>

#include <sys/time.h>
#include <sys/types.h>
#include <unistd.h>
#include <stdexcept>
#include <iostream>
#include <signal.h>
#include <fstream>

using namespace std;

int xioctl(int fd, int request, void* arg){
  for (int i = 0; i < 100; i++) {
    int r = ioctl(fd, request, arg);
    if (r != -1 || errno != EINTR) return r;
  }
  return -1;
}

void V4LCamera::open(){
  device=param_device.constValue();
  width=param_width.constValue();
  height=param_height.constValue();
  pixel_format=param_pixel_format.constValue();
  if (fd>0) {
    throw std::runtime_error ("camera already opened");
  }
  fd = ::open(device.c_str(), O_RDWR | O_NONBLOCK, 0);
  if (fd<0) {
    throw std::runtime_error ("camera error on open");
  }
  if (fd == -1) throw std::runtime_error("open");
  buffer_count = 0;
  buffers = nullptr;
  head.length = 0;
  head.start = nullptr;
  cerr << "device opened\n";
  init();
  _config.reset(new JsonMapItem);
  auto channels=std::make_unique<JsonVectorItem>();
  channels->push_back(std::make_unique<JsonSingleItem>("V4L_CAMERA"));
  (*_config)["channels"]=std::move(channels);
  (*_config)["device"]=std::make_unique<JsonSingleItem>(device);
  (*_config)["width"]=std::make_unique<JsonSingleItem>(width);
  (*_config)["height"]=std::make_unique<JsonSingleItem>(height);
  (*_config)["pixel_format"]=std::make_unique<JsonSingleItem>(pixel_format);
  if (on_config)
    on_config(*_config);
}



void V4LCamera::init() {
  struct v4l2_capability cap;
  if (xioctl(fd, VIDIOC_QUERYCAP, &cap) == -1)
    throw std::runtime_error("VIDIOC_QUERYCAP");
  if (!(cap.capabilities & V4L2_CAP_VIDEO_CAPTURE))
    throw std::runtime_error("no capture");
  if (!(cap.capabilities & V4L2_CAP_STREAMING))
    throw std::runtime_error("no streaming");
  
  cerr << "camera supports capture and streaming\n";

  struct v4l2_cropcap cropcap;
  memset(&cropcap, 0, sizeof cropcap);
  cropcap.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (xioctl(fd, VIDIOC_CROPCAP, &cropcap) == 0) {
    struct v4l2_crop crop;
    crop.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    crop.c = cropcap.defrect;
    if (xioctl(fd, VIDIOC_S_CROP, &crop) == -1) 
      cerr << "cropping unsupported" << endl;
    else 
      cerr << "cropping supported" << endl;
  } 
  
  struct v4l2_format format;
  memset(&format, 0, sizeof format);
  format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  format.fmt.pix.width = width;
  format.fmt.pix.height = height;
  format.fmt.pix.pixelformat=pixel_format;
  //format.fmt.pix.pixelformat=V4L2_PIX_FMT_MJPEG;
  //format.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
  //format.fmt.pix.pixelformat = V4L2_PIX_FMT_SGRBG8;
  format.fmt.pix.field = V4L2_FIELD_NONE;
  if (xioctl(fd, VIDIOC_S_FMT, &format) == -1)
    throw std::runtime_error("VIDIOC_S_FMT");
  cerr << "set format to "<< width << " x " << height << endl;

  struct v4l2_streamparm parm;
  memset(&parm, 0, sizeof parm);
  parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  parm.parm.capture.timeperframe.numerator   = 1;
  parm.parm.capture.timeperframe.denominator = 30;
  if (xioctl(fd, VIDIOC_S_PARM, &parm) == -1)
    throw std::runtime_error("VIDIOC_S_PARM");

  struct v4l2_requestbuffers req;
  memset(&req, 0, sizeof req);
  req.count = 4;
  req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  req.memory = V4L2_MEMORY_MMAP;
  if (xioctl(fd, VIDIOC_REQBUFS, &req) == -1)
    throw std::runtime_error("VIDIOC_REQBUFS");
  buffer_count = req.count;
  buffers = (V4LCamera::buffer_t*) calloc(req.count, sizeof (buffer_t));
  cerr << "allocated " <<  req.count << " buffers\n";

  //here we do a mmap for each individual buffer
  size_t buf_max = 0;
  for (size_t i = 0; i < buffer_count; i++) {
    struct v4l2_buffer buf;
    memset(&buf, 0, sizeof buf);
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = i;
    if (xioctl(fd, VIDIOC_QUERYBUF, &buf) == -1)
      throw std::runtime_error("VIDIOC_QUERYBUF");
    if (buf.length > buf_max) buf_max = buf.length;
    buffers[i].length = buf.length;
    buffers[i].start = (uint8_t*)
      mmap(nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, 
           fd, buf.m.offset);
    if (buffers[i].start == MAP_FAILED)
      throw std::runtime_error("mmap");
    cerr << "mmapping buffer " << i << endl;
  }
  head.start = (uint8_t*)malloc(buf_max);

  for (size_t i = 0; i < buffer_count; i++) {
    struct v4l2_buffer buf;
    memset(&buf, 0, sizeof buf);
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = i;
    if (xioctl(fd, VIDIOC_QBUF, &buf) == -1)
      throw std::runtime_error("VIDIOC_QBUF"); 
  }
}

void V4LCamera::fini() {
  for (size_t i = 0; i < buffer_count; i++) {
    munmap(buffers[i].start, buffers[i].length);
  }
  free(buffers);
  buffer_count = 0;
  buffers = NULL;
  free(head.start);
  head.length = 0;
  head.start = NULL;
}

// thread function
void V4LCamera::_spin(int timeout_ms){
  enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (xioctl(fd, VIDIOC_STREAMON, &type) == -1) 
    throw std::runtime_error("VIDIOC_STREAMON");

  while(spinning) {
    // waits fror a new frame, when camera ready
    struct timeval timeout=msec2timeval(timeout_ms);

    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(fd, &fds);

    int r = select(fd + 1, &fds, 0, 0, &timeout);
    if (r == -1) {
      cerr << "select failed with error: " << strerror(errno) << endl;
      throw std::runtime_error("select");
    }
    if (r == 0) {
      continue;
      // here a timeout passed;
    }

    struct v4l2_buffer buf;
    memset(&buf, 0, sizeof buf);
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd, VIDIOC_DQBUF, &buf) == -1)
      continue; // buffer exchange with the driver - full
    if ((buf.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) != V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC)
      cerr << "warning: camera timestamps not monotonic" << endl;

    memcpy(head.start, buffers[buf.index].start, buf.bytesused);
    head.length = buf.bytesused; 
    uint64_t ts_nsec=timeval2nsec(buf.timestamp);
    if (xioctl(fd, VIDIOC_QBUF, &buf) == -1)
      continue; // buffer exchange with the driver - empty

    if (on_data) {
      on_data(ts_nsec, 0, head.start, head.length);
    }
  }
  if (xioctl(fd, VIDIOC_STREAMOFF, &type) == -1) 
    throw std::runtime_error("VIDIOC_STREAMOFF");
}


// closes the device
void V4LCamera::close()
{
  if (fd<0)
    return;
  stop();
  fini();
  if (::close(fd) == -1)
    throw std::runtime_error("close");
  fd=-1;
}

V4LCamera::~V4LCamera(){
  close();
}

static void __attribute__((constructor)) registerV4LCamera() {
  BOSS_REGISTER_CLASS(V4LCamera);
}
