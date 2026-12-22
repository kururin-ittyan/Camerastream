// ESP_Video.h モック (ホスト構文確認用。実ドライバではない)
// CamerastreamEspVideo.h が使う最小の型・メソッドだけを再現する。
// 実物の API 形 (move 専用バッファ、valid/data/size/getWidth/
// getHeight/formatType/end、captureBuffer) に合わせる。
#ifndef MOCK_ESP_VIDEO_H
#define MOCK_ESP_VIDEO_H

#include <stddef.h>
#include <stdint.h>
#include <utility>

typedef enum {
    ESP_VIDEO_FORMAT_UNKNOWN = 0,
    ESP_VIDEO_FORMAT_RAW8,
    ESP_VIDEO_FORMAT_RAW10,
    ESP_VIDEO_FORMAT_RAW12,
    ESP_VIDEO_FORMAT_RGB565,
    ESP_VIDEO_FORMAT_RGB888,
    ESP_VIDEO_FORMAT_YUV420,
    ESP_VIDEO_FORMAT_YUV422_YUYV,
    ESP_VIDEO_FORMAT_YUV422_UYVY,
    ESP_VIDEO_FORMAT_GRAY8,
    ESP_VIDEO_FORMAT_JPEG,
    ESP_VIDEO_FORMAT_MAX
} esp_video_format_t;

class ESPVideoBufferClass {
public:
    ESPVideoBufferClass()
        : ptr_(0), size_(0), width_(0), height_(0),
          format_(ESP_VIDEO_FORMAT_UNKNOWN), end_count_(0) {}
    ESPVideoBufferClass(uint8_t *ptr, size_t size, uint32_t width,
                        uint32_t height, esp_video_format_t format,
                        int *end_counter)
        : ptr_(ptr), size_(size), width_(width), height_(height),
          format_(format), end_count_(end_counter) {}
    ESPVideoBufferClass(ESPVideoBufferClass &&other)
        : ptr_(other.ptr_), size_(other.size_), width_(other.width_),
          height_(other.height_), format_(other.format_),
          end_count_(other.end_count_) {
        other.ptr_ = 0;
        other.size_ = 0;
    }
    ESPVideoBufferClass(const ESPVideoBufferClass &) = delete;
    ESPVideoBufferClass &operator=(const ESPVideoBufferClass &) = delete;
    ESPVideoBufferClass &operator=(ESPVideoBufferClass &&other) {
        ptr_ = other.ptr_;
        size_ = other.size_;
        width_ = other.width_;
        height_ = other.height_;
        format_ = other.format_;
        end_count_ = other.end_count_;
        other.ptr_ = 0;
        other.size_ = 0;
        return *this;
    }

    void end() {
        if (end_count_) ++(*end_count_);
        ptr_ = 0;
        size_ = 0;
    }
    bool valid() const { return ptr_ != 0; }
    uint8_t *data() const { return ptr_; }
    size_t size() const { return size_; }
    uint32_t getWidth() const { return width_; }
    uint32_t getHeight() const { return height_; }
    esp_video_format_t formatType() const { return format_; }

private:
    uint8_t *ptr_;
    size_t size_;
    uint32_t width_;
    uint32_t height_;
    esp_video_format_t format_;
    int *end_count_;
};

class ESPVideoCaptureDevClass {
public:
    ESPVideoCaptureDevClass()
        : ptr_(0), size_(0), width_(0), height_(0),
          format_(ESP_VIDEO_FORMAT_UNKNOWN), end_counter_(0) {}

    // テスト用: 次の captureBuffer() で返すフレームを設定する。
    void set_mock_frame(uint8_t *ptr, size_t size, uint32_t width,
                        uint32_t height, esp_video_format_t format) {
        ptr_ = ptr;
        size_ = size;
        width_ = width;
        height_ = height;
        format_ = format;
    }
    int end_count() const { return end_counter_; }

    ESPVideoBufferClass captureBuffer() {
        return ESPVideoBufferClass(ptr_, size_, width_, height_,
                                   format_, &end_counter_);
    }

private:
    uint8_t *ptr_;
    size_t size_;
    uint32_t width_;
    uint32_t height_;
    esp_video_format_t format_;
    int end_counter_;
};

#endif
