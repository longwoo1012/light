// 基于 Orbbec SDK 彩色流录制（MJPG 帧落盘，供 ffmpeg 合成 mp4）
// 用法: ./record_color_sdk [秒数]  默认 10 秒
#include <libobsensor/ObSensor.hpp>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <sys/stat.h>

int main(int argc, char **argv) try {
    int seconds = (argc > 1) ? std::atoi(argv[1]) : 10;
    if(seconds < 1) seconds = 10;

    mkdir("/root/sdk_capture", 0755);

    ob::Pipeline pipe;
    auto         cfg = std::make_shared<ob::Config>();
    cfg->enableVideoStream(OB_STREAM_COLOR, 1280, 720, OB_FPS_ANY, OB_FORMAT_MJPG);
    pipe.start(cfg);

    int      n  = 0;
    uint64_t t0 = 0, t1 = 0;
    auto     start = std::chrono::steady_clock::now();

    while(std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() < (double)seconds) {
        auto fs = pipe.waitForFrameset(3000);
        if(!fs) break;
        auto f = fs->getFrame(OB_FRAME_COLOR);
        if(!f) continue;
        auto cf = f->as<ob::VideoFrame>();
        if(cf->getFormat() != OB_FORMAT_MJPG) {
            std::printf("unexpected color format %d (expect MJPG)\n", (int)cf->getFormat());
            break;
        }
        char path[256];
        std::snprintf(path, sizeof(path), "/root/sdk_capture/frame_%05d.jpg", n);
        std::ofstream o(path, std::ios::binary);
        o.write(reinterpret_cast<const char *>(cf->getData()), cf->getDataSize());
        o.close();

        uint64_t ts = cf->getTimeStampUs();
        if(n == 0) t0 = ts;
        t1 = ts;
        ++n;
    }
    pipe.stop();

    double fps = (n > 1 && t1 > t0) ? (double)(n - 1) * 1e6 / (double)(t1 - t0) : 0.0;
    std::printf("frames=%d fps=%.2f duration=%.2fs\n", n, fps, (n > 0 ? (double)seconds : 0.0));
    std::printf("CAPTURE_FPS=%.2f\n", fps);
    return n > 0 ? 0 : 1;
}
catch(ob::Error &e) {
    std::printf("SDK error: %s %s\n", e.getFunction(), e.what());
    return 1;
}