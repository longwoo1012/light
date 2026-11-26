// Gemini 335 板端 SDK 验收测试（无界面、无 OpenCV 依赖）
// 覆盖：设备枚举 / 设备信息 / 深度取流 / 彩色取流 / 帧数据与时间戳校验
// 用法: ./test_gemini335 [frames_per_stream]   默认 30 帧/流
#include <libobsensor/ObSensor.hpp>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <string>
#include <thread>

static int g_pass = 0;
static int g_fail = 0;

static void check(bool ok, const std::string &name, const std::string &detail = "") {
    std::printf("[%s] %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(),
                detail.empty() ? "" : " -- ", detail.c_str());
    if(ok) ++g_pass;
    else ++g_fail;
}

static std::string fmtName(OBFormat f) {
    switch(f) {
    case OB_FORMAT_Y16: return "Y16";
    case OB_FORMAT_MJPG: return "MJPG";
    case OB_FORMAT_YUYV: return "YUYV";
    case OB_FORMAT_UYVY: return "UYVY";
    case OB_FORMAT_RGB: return "RGB";
    case OB_FORMAT_BGR: return "BGR";
    case OB_FORMAT_NV12: return "NV12";
    case OB_FORMAT_NV21: return "NV21";
    default: return "fmt#" + std::to_string((int)f);
    }
}

static std::string safe(const char *s) { return s ? std::string(s) : std::string("<null>"); }

int main(int argc, char **argv) try {
    int wantFrames = (argc > 1) ? std::atoi(argv[1]) : 30;
    if(wantFrames < 1) wantFrames = 30;

    std::printf("=== Gemini 335 SDK test: %d frames/stream ===\n", wantFrames);

    ob::Context ctx;
    auto        devList = ctx.queryDeviceList();
    check(devList != nullptr, "T1.1 设备列表可用");
    if(!devList) {
        std::printf("\nRESULT: PASS=%d FAIL=%d\n", g_pass, g_fail);
        return 1;
    }

    uint32_t count = devList->getCount();
    check(count >= 1, "T1.2 至少枚举到 1 台设备", "count=" + std::to_string(count));

    int idx = -1;
    for(uint32_t i = 0; i < count; ++i) {
        int  pid  = devList->getPid(i);
        int  vid  = devList->getVid(i);
        auto name = safe(devList->getName(i));
        auto sn   = safe(devList->getSerialNumber(i));
        auto conn = safe(devList->getConnectionType(i));
        std::printf("  device[%u]: %s vid=0x%04x pid=0x%04x sn=%s conn=%s\n", i, name.c_str(), vid, pid, sn.c_str(), conn.c_str());
        if(pid == 0x0800) idx = (int)i;
    }
    check(idx >= 0, "T1.3 存在 Gemini 335 (PID 0x0800)");
    if(idx < 0) {
        std::printf("\nRESULT: PASS=%d FAIL=%d\n", g_pass, g_fail);
        return 1;
    }

    std::string name = safe(devList->getName(idx));
    check(name.find("Gemini 335") != std::string::npos, "T1.4 设备名包含 Gemini 335", name);

    std::string sn = safe(devList->getSerialNumber(idx));
    check(!sn.empty(), "T1.5 序列号非空", sn);

    std::string conn = safe(devList->getConnectionType(idx));
    check(conn.find("USB3") != std::string::npos, "T1.6 USB3 连接", conn);

    auto dev = devList->getDevice(idx);
    check(dev != nullptr, "T2.1 设备句柄可打开");
    if(!dev) {
        std::printf("\nRESULT: PASS=%d FAIL=%d\n", g_pass, g_fail);
        return 1;
    }

    auto        info = dev->getDeviceInfo();
    std::string fw   = safe(info->getFirmwareVersion());
    check(!fw.empty(), "T2.2 固件版本可读", fw);
    std::printf("  device info: name=%s pid=0x%04x vid=0x%04x sn=%s fw=%s conn=%s\n", safe(info->getName()).c_str(), info->getPid(),
                info->getVid(), safe(info->getSerialNumber()).c_str(), fw.c_str(), safe(info->getConnectionType()).c_str());

    // ---------- T3 深度流 ----------
    {
        int    got = 0;
        bool   monotonic = true;
        uint64_t prevTs = 0;
        uint32_t w = 0, h = 0;
        std::string fmt;
        double validSum = 0.0;
        int    validFrames = 0;

        auto t0 = std::chrono::steady_clock::now();
        {
            ob::Pipeline pipe(dev);
            auto         cfg = std::make_shared<ob::Config>();
            cfg->enableVideoStream(OB_STREAM_DEPTH);
            pipe.start(cfg);
            while(got < wantFrames) {
                auto fs = pipe.waitForFrameset(3000);
                if(!fs) break;
                auto raw = fs->getFrame(OB_FRAME_DEPTH);
                if(!raw) continue;
                auto df = raw->as<ob::DepthFrame>();
                w       = df->getWidth();
                h       = df->getHeight();
                fmt     = fmtName(df->getFormat());
                uint64_t ts = df->getTimeStampUs();
                if(got > 0 && ts < prevTs) monotonic = false;
                prevTs = ts;
                if(got == 0) {
                    std::printf("  depth frame0: %ux%u fmt=%s size=%u ts=%llu\n", w, h, fmt.c_str(), df->getDataSize(),
                                (unsigned long long)ts);
                }
                if(df->getFormat() == OB_FORMAT_Y16 && w > 0 && h > 0) {
                    const uint16_t *d = reinterpret_cast<const uint16_t *>(df->getData());
                    size_t          n = (size_t)w * h, nz = 0;
                    for(size_t k = 0; k < n; ++k)
                        if(d[k] != 0) ++nz;
                    validSum += (double)nz / (double)n;
                    ++validFrames;
                }
                ++got;
            }
            pipe.stop();
        }
        double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        double fps  = secs > 0 ? got / secs : 0;
        double ratio = validFrames ? validSum / validFrames : 0.0;

        check(got >= wantFrames, "T3.1 深度帧收取完整", std::to_string(got) + "/" + std::to_string(wantFrames));
        check(w > 0 && h > 0, "T3.2 深度分辨率有效", std::to_string(w) + "x" + std::to_string(h));
        check(fmt == "Y16", "T3.3 深度格式为 Y16", fmt);
        check(monotonic, "T3.4 深度时间戳单调不减");
        check(ratio > 0.05, "T3.5 深度有效像素占比 > 5%", std::to_string(ratio * 100.0).substr(0, 5) + "%");
        std::printf("  depth: %.2f fps, avg_valid_pixels=%.1f%%\n", fps, ratio * 100.0);
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(800));

    // ---------- T4 彩色流 ----------
    {
        int    got = 0;
        bool   monotonic = true;
        uint64_t prevTs = 0;
        uint32_t w = 0, h = 0, dataSize = 0;
        std::string fmt;

        auto t0 = std::chrono::steady_clock::now();
        {
            ob::Pipeline pipe(dev);
            auto         cfg = std::make_shared<ob::Config>();
            cfg->enableVideoStream(OB_STREAM_COLOR);
            pipe.start(cfg);
            while(got < wantFrames) {
                auto fs = pipe.waitForFrameset(3000);
                if(!fs) break;
                auto raw = fs->getFrame(OB_FRAME_COLOR);
                if(!raw) continue;
                auto cf = raw->as<ob::VideoFrame>();
                w        = cf->getWidth();
                h        = cf->getHeight();
                dataSize = cf->getDataSize();
                fmt      = fmtName(cf->getFormat());
                uint64_t ts = cf->getTimeStampUs();
                if(got > 0 && ts < prevTs) monotonic = false;
                prevTs = ts;
                if(got == 0) {
                    std::printf("  color frame0: %ux%u fmt=%s size=%u ts=%llu\n", w, h, fmt.c_str(), dataSize, (unsigned long long)ts);
                }
                ++got;
            }
            pipe.stop();
        }
        double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        double fps  = secs > 0 ? got / secs : 0;

        check(got >= wantFrames, "T4.1 彩色帧收取完整", std::to_string(got) + "/" + std::to_string(wantFrames));
        check(w > 0 && h > 0, "T4.2 彩色分辨率有效", std::to_string(w) + "x" + std::to_string(h));
        check(dataSize > 1000, "T4.3 彩色帧数据非空", "size=" + std::to_string(dataSize));
        check(fmt == "MJPG" || fmt == "YUYV" || fmt == "RGB" || fmt == "BGR" || fmt == "UYVY" || fmt == "NV12" || fmt == "NV21",
              "T4.4 彩色格式受支持", fmt);
        check(monotonic, "T4.5 彩色时间戳单调不减");
        std::printf("  color: %.2f fps\n", fps);
    }

    std::printf("\nRESULT: PASS=%d FAIL=%d\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
catch(ob::Error &e) {
    std::printf("[FAIL] SDK exception: function=%s args=%s message=%s status=%d type=%d\n", safe(e.getFunction()).c_str(),
                safe(e.getArgs()).c_str(), safe(e.what()).c_str(), (int)e.getStatus(), (int)e.getExceptionType());
    std::printf("\nRESULT: PASS=%d FAIL=%d\n", g_pass, g_fail + 1);
    return 1;
}
catch(const std::exception &e) {
    std::printf("[FAIL] std exception: %s\n", e.what());
    return 1;
}