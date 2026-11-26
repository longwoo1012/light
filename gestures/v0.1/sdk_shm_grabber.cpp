// SDK 彩色流 -> POSIX 共享内存递帧（给 Python mediapipe 消费）
// shm 布局: [64B header][<=512KB JPEG]，header 最后原子写 seq 表示新帧已就绪
// 编译: g++ -std=c++17 -O2 -I include tests/sdk_shm_grabber.cpp -L lib -lOrbbecSDK -lpthread -Wl,-rpath,/root/orbbec_sdk/lib -o tests/sdk_shm_grabber
#include <libobsensor/ObSensor.hpp>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>

struct ShmHeader {
    uint32_t magic;       // 0x4643424F 'OBCF'
    uint32_t seq;
    uint64_t ts_ns;
    uint32_t jpeg_size;
    uint32_t width;
    uint32_t height;
    uint32_t fps_x100;
    uint32_t reserved;
};
static const size_t kHeaderSize = 64;
static const size_t kMaxJpeg    = 512 * 1024;
static const size_t kShmSize    = kHeaderSize + kMaxJpeg;

static std::atomic<bool> g_run{true};
static void onSig(int) { g_run = false; }

int main() try {
    std::signal(SIGINT, onSig);
    std::signal(SIGTERM, onSig);

    int fd = shm_open("/orbbec_frame", O_CREAT | O_RDWR, 0666);
    if(fd < 0) { perror("shm_open"); return 1; }
    if(ftruncate(fd, kShmSize) < 0) { perror("ftruncate"); return 1; }
    auto *base = static_cast<uint8_t *>(mmap(nullptr, kShmSize, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));
    if(base == MAP_FAILED) { perror("mmap"); return 1; }
    auto *hdr = reinterpret_cast<ShmHeader *>(base);
    auto *dst = base + kHeaderSize;

    ob::Pipeline pipe;
    auto cfg = std::make_shared<ob::Config>();
    cfg->enableVideoStream(OB_STREAM_COLOR, 1280, 720, OB_FPS_ANY, OB_FORMAT_MJPG);
    pipe.start(cfg);
    std::printf("SDK color stream started (1280x720 MJPG), shm=/orbbec_frame\n");
    std::fflush(stdout);

    uint32_t seq       = 0;
    auto     t0        = std::chrono::steady_clock::now();
    uint64_t n0        = 0;
    uint32_t fps_x100 = 0;

    while(g_run) {
        auto fs = pipe.waitForFrameset(1000);
        if(!fs) continue;
        auto f = fs->getFrame(OB_FRAME_COLOR);
        if(!f) continue;
        auto   cf   = f->as<ob::VideoFrame>();
        if(cf->getFormat() != OB_FORMAT_MJPG) continue;
        const uint8_t *data = reinterpret_cast<const uint8_t *>(cf->getData());
        size_t         size = cf->getDataSize();
        if(size > kMaxJpeg) continue;

        memcpy(dst, data, size);
        uint64_t ts = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          std::chrono::system_clock::now().time_since_epoch()).count();
        hdr->ts_ns    = ts;
        hdr->jpeg_size = (uint32_t)size;
        hdr->width    = (uint32_t)cf->getWidth();
        hdr->height   = (uint32_t)cf->getHeight();
        hdr->fps_x100 = fps_x100;
        __atomic_store_n(&hdr->magic, 0x4643424Fu, __ATOMIC_RELEASE);
        __atomic_store_n(&hdr->seq, ++seq, __ATOMIC_RELEASE);  // 最后提交

        uint64_t n = seq;
        auto     now = std::chrono::steady_clock::now();
        double   sec = std::chrono::duration<double>(now - t0).count();
        if(sec >= 2.0) {
            fps_x100 = (uint32_t)((n - n0) * 100.0 / sec);
            std::printf("grabber fps=%.2f seq=%u size=%u\n", fps_x100 / 100.0, seq, (unsigned)size);
            std::fflush(stdout);
            n0 = n;
            t0 = now;
        }
    }

    pipe.stop();
    std::printf("grabber exit, seq=%u\n", seq);
    return 0;
}
catch(ob::Error &e) {
    std::printf("SDK error: %s %s\n", e.getFunction(), e.what());
    return 1;
}