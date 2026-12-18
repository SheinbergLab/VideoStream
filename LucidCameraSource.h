#ifndef LUCID_CAMERA_SOURCE_H
#define LUCID_CAMERA_SOURCE_H

#include "IFrameSource.h"
#include "CameraControl.h"

#ifdef USE_LUCID
#include <memory>
#include <string>
#include <vector>

// Lucid Vision Labs GigE camera (Arena SDK). Mirrors FlirCameraSource: the
// GenICam node names (ExposureTime, Gain, OffsetX, BinningHorizontal, ...)
// are the same, only the system/device/stream lifecycle differs.
//
// The Arena SDK headers are confined to LucidCameraSource.cpp (pimpl) so
// this header can be included next to the Spinnaker headers without the
// two GenICam distributions colliding.
class LucidCameraSource : public IFrameSource, public ICameraControl {
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;

  int camera_id;
  std::string serial_;   // optional: select device by serial instead of index
  float fps;
  int width, height;
  bool color;
  int offset_x, offset_y;
  int binning_h, binning_v;

  // I/O line whose state stamps each frame's metadata.lineStatus
  // (bit index into ChunkLineStatusAll; -1 = unresolved -> polled fallback)
  int ttl_line_;
  bool chunk_line_status_ok_;  // LineStatusAll chunk enabled on this camera

  unsigned int image_timeout_ms_;
  bool packet_size_negotiated_;  // auto-negotiation done on the first StartStream

  // Cache for pause
  cv::Mat last_frame_;
  FrameMetadata last_metadata_;
  bool has_last_frame_;
  long long incomplete_frames_ = 0;

  // Frames the camera produced that never reached us (gaps in FrameId,
  // e.g. the stream engine ran out of buffers while the loop was busy)
  int64_t last_frame_id_ = -1;
  long long lost_frames_ = 0;

  bool initializeCamera();
  bool configureStreamDefaults();
  bool configureChunkData(bool enable, bool verbose = false);
  void configureAdcBitDepth();
  void resolveTTLLine();
  bool getLineStatus();
  void refreshGeometry();
  void refreshFrameRate();
  size_t bufferCountForRate() const;

public:
  LucidCameraSource(int cameraId = 0, const std::string& serial = "",
                    int width = 0, int height = 0);
  ~LucidCameraSource();

  // IFrameSource
  bool getNextFrame(cv::Mat& frame, FrameMetadata& metadata) override;
  bool isOpen() const override;
  int getWidth() const override { return width; }
  int getHeight() const override { return height; }
  bool isColor() const override { return color; }
  // Cached: the acquisition loop asks every frame, and a node read there
  // can turn into a network round trip to the camera
  float getFrameRate() const override { return fps; }
  long long incompleteFrameCount() const override { return incomplete_frames_; }
  void close() override;
  bool supportsPause() const override { return true; }

  // ICameraControl
  const char* vendorName() const override { return "lucid"; }
  bool startAcquisition() override;
  bool stopAcquisition() override;
  bool isStreaming() const override;

  int getOffsetX() const override { return offset_x; }
  int getOffsetY() const override { return offset_y; }
  int getBinningH() const override { return binning_h; }
  int getBinningV() const override { return binning_v; }
  float getGain() const override { return settings_.gain; }
  float getExposureTime() const override { return settings_.exposure_time; }

  bool getROIConstraints(ROIConstraints& constraints) override;
  bool configureImageOrientation(bool reverseX, bool reverseY) override;
  bool configureExposure(float exposureTime) override;
  bool configureGain(float gain) override;
  bool configureFrameRate(float frameRate, float* actualRate = nullptr) override;
  bool getFrameRateRange(float& min, float& max) override;
  bool configureBinning(int horizontal, int vertical) override;
  bool configureROI(int w, int h, int offsetX, int offsetY) override;
  bool setROIOffset(int offsetX, int offsetY) override;
  bool setTTLLine(int line) override;
  int getTTLLine() const override { return ttl_line_; }
  int64_t getLineStatusAll() override;
  bool getNodeInfo(const std::string& name, NodeInfo& info, std::string& error) override;
  bool setNodeValue(const std::string& name, const std::string& value, std::string& error) override;
  void listNodes(std::vector<std::string>& names) override;
};

// Lucid cameras on the network, for the viewer's camera list. Arena allows
// one ISystem per process, so this shares the live source's system; while a
// camera is open it reports the list from when that camera was opened rather
// than rescanning the network under the running stream.
struct LucidDeviceSummary {
  std::string model;
  std::string serial;
};
std::vector<LucidDeviceSummary> lucidListDevices();

#endif // USE_LUCID
#endif // LUCID_CAMERA_SOURCE_H
