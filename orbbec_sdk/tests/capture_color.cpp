// 用 Orbbec SDK 的彩色流抓一帧，保存为 jpg（MJPG 直接落盘）
#include <libobsensor/ObSensor.hpp>
#include <cstdio>
#include <fstream>

int main() try {
    ob::Pipeline pipe;
    auto         cfg = std::make_shared<ob::Config>();
    cfg->enableVideoStream(OB_STREAM_COLOR);
    pipe.start(cfg);

    for(int i = 0; i < 15; ++i) {
        auto fs = pipe.waitForFrameset(3000);
        if(!fs) continue;
        auto f = fs->getFrame(OB_FRAME_COLOR);
        if(!f) continue;
        auto cf  = f->as<ob::VideoFrame>();
        auto fmt = cf->getFormat();
        std::printf("color frame: %ux%u fmt=%d size=%u\n", cf->getWidth(), cf->getHeight(), (int)fmt, cf->getDataSize());
        if(fmt == OB_FORMAT_MJPG) {
            std::ofstream o("/root/sdk_color.jpg", std::ios::binary);
            o.write(reinterpret_cast<const char *>(cf->getData()), cf->getDataSize());
            o.close();
            std::printf("saved /root/sdk_color.jpg (MJPG)\n");
        }
        else {
            std::ofstream o("/root/sdk_color.raw", std::ios::binary);
            o.write(reinterpret_cast<const char *>(cf->getData()), cf->getDataSize());
            o.close();
            std::printf("saved /root/sdk_color.raw (fmt=%d, %ux%u)\n", (int)fmt, cf->getWidth(), cf->getHeight());
        }
        break;
    }
    pipe.stop();
    return 0;
}
catch(ob::Error &e) {
    std::printf("SDK error: %s %s\n", e.getFunction(), e.what());
    return 1;
}