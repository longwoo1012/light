// Gemini 335 实时监控：SDK 彩色流 -> MJPEG over HTTP
// 端点: /  监控页面   /stream  MJPEG 流   /snapshot 单帧 JPEG   /stats 帧率JSON
// 编译: g++ -std=c++17 -O2 -I include mjpeg_server.cpp -L lib -lOrbbecSDK -lpthread -Wl,-rpath,/root/orbbec_sdk/lib -o mjpeg_server
#include <libobsensor/ObSensor.hpp>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

static const int kPort = 8080;

static std::mutex          g_mtx;
static std::vector<int>    g_clients;   // /stream 客户端
static std::vector<uint8_t> g_latest;   // 最新 JPEG
static std::atomic<bool>   g_running{true};
static std::atomic<double> g_fps{0.0};
static std::atomic<uint64_t> g_frames{0};

static void sendAll(int fd, const void *buf, size_t len) {
    const char *p = static_cast<const char *>(buf);
    size_t      left = len;
    while(left > 0 && g_running) {
        ssize_t n = send(fd, p, left, MSG_NOSIGNAL);
        if(n <= 0) return;
        p += n;
        left -= (size_t)n;
    }
}

static void dropClient(size_t i) { close(g_clients[i]); g_clients.erase(g_clients.begin() + i); }

static void handleConnection(int fd) {
    // 读请求行，够用即可
    char req[2048] = {0};
    ssize_t n = recv(fd, req, sizeof(req) - 1, 0);
    if(n <= 0) { close(fd); return; }

    std::string path = "/";
    if(const char *sp = std::strchr(req, ' ')) {
        const char *sp2 = std::strchr(sp + 1, ' ');
        if(sp2) path.assign(sp + 1, sp2);
    }
    // 去掉 query
    if(size_t q = path.find('?'); q != std::string::npos) path = path.substr(0, q);

    if(path == "/stream") {
        const char *hdr = "HTTP/1.1 200 OK\r\n"
                          "Connection: close\r\n"
                          "Cache-Control: no-store, no-cache, must-revalidate\r\n"
                          "Pragma: no-cache\r\n"
                          "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n";
        sendAll(fd, hdr, std::strlen(hdr));
        std::lock_guard<std::mutex> lk(g_mtx);
        g_clients.push_back(fd);
        std::printf("[stream] client connected, total=%zu\n", g_clients.size());
        return; // 交给主循环广播
    }

    if(path == "/snapshot") {
        std::vector<uint8_t> snap;
        {
            std::lock_guard<std::mutex> lk(g_mtx);
            snap = g_latest;
        }
        if(snap.empty()) {
            const char *msg = "HTTP/1.1 503 Service Unavailable\r\nContent-Length: 3\r\n\r\nno ";
            sendAll(fd, msg, std::strlen(msg));
            close(fd);
            return;
        }
        char hdr[256];
        int  hl = std::snprintf(hdr, sizeof(hdr),
                                "HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nContent-Length: %zu\r\n"
                                "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
                                snap.size());
        sendAll(fd, hdr, (size_t)hl);
        sendAll(fd, snap.data(), snap.size());
        close(fd);
        return;
    }

    if(path == "/stats") {
        char body[160];
        int  bl = std::snprintf(body, sizeof(body), "{\"fps\":%.2f,\"frames\":%llu,\"clients\":%zu}",
                                g_fps.load(), (unsigned long long)g_frames.load(), g_clients.size());
        char hdr[256];
        int  hl = std::snprintf(hdr, sizeof(hdr),
                                "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: %d\r\n"
                                "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
                                bl);
        sendAll(fd, hdr, (size_t)hl);
        sendAll(fd, body, (size_t)bl);
        close(fd);
        return;
    }

    if(path == "/" || path == "/index.html") {
        const char *html =
            "<!doctype html><html><head><meta charset=\"utf-8\">"
            "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
            "<title>Gemini 335 实时监控</title>"
            "<style>body{margin:0;background:#0b0d10;height:100vh;display:flex;align-items:center;"
            "justify-content:center;overflow:hidden;font-family:system-ui,sans-serif}"
            "img{max-width:100%;max-height:100vh;display:block}"
            ".hud{position:fixed;top:12px;left:12px;color:#7CFC9A;background:rgba(0,0,0,.55);"
            "padding:6px 10px;border-radius:8px;font:12px/1.4 ui-monospace,monospace}"
            ".dot{display:inline-block;width:7px;height:7px;border-radius:50%;background:#2ecc71;"
            "margin-right:6px;animation:p 1.2s infinite}@keyframes p{50%{opacity:.25}}"
            "</style></head><body><img src=\"/stream\" alt=\"stream\">"
            "<div class=\"hud\"><span class=\"dot\"></span>Gemini 335 · 1280x720 · MJPEG · "
            "<span id=\"f\">--</span> fps</div>"
            "<script>setInterval(async()=>{try{const r=await fetch('/stats');const j=await r.json();"
            "document.getElementById('f').textContent=j.fps.toFixed(1);}catch(e){}},1000);</script>"
            "</body></html>";
        char hdr[256];
        int  hl = std::snprintf(hdr, sizeof(hdr),
                                "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nContent-Length: %zu\r\n"
                                "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
                                std::strlen(html));
        sendAll(fd, hdr, (size_t)hl);
        sendAll(fd, html, std::strlen(html));
        close(fd);
        return;
    }

    const char *nf = "HTTP/1.1 404 Not Found\r\nContent-Length: 4\r\nConnection: close\r\n\r\n404 ";
    sendAll(fd, nf, std::strlen(nf));
    close(fd);
}

int main() try {
    std::signal(SIGPIPE, SIG_IGN);

    // 1) 打开 SDK 彩色流
    ob::Pipeline pipe;
    auto         cfg = std::make_shared<ob::Config>();
    cfg->enableVideoStream(OB_STREAM_COLOR, 1280, 720, OB_FPS_ANY, OB_FORMAT_MJPG);
    pipe.start(cfg);
    std::printf("SDK color stream started (1280x720 MJPG)\n");

    // 2) 监听
    int srv = socket(AF_INET, SOCK_STREAM, 0);
    if(srv < 0) { std::perror("socket"); return 1; }
    int opt = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port        = htons(kPort);
    if(bind(srv, (sockaddr *)&addr, sizeof(addr)) < 0) { std::perror("bind"); return 1; }
    if(listen(srv, 16) < 0) { std::perror("listen"); return 1; }
    std::printf("HTTP server listening on 0.0.0.0:%d\n", kPort);
    std::fflush(stdout);

    // 3) accept 线程
    std::thread([srv]() {
        while(g_running) {
            sockaddr_in ca{};
            socklen_t   cl = sizeof(ca);
            int         fd = accept(srv, (sockaddr *)&ca, &cl);
            if(fd < 0) { if(!g_running) break; continue; }
            int one = 1;
            setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
            std::thread(handleConnection, fd).detach();
        }
        close(srv);
    }).detach();

    // 4) 取帧 + 广播
    auto     t0 = std::chrono::steady_clock::now();
    uint64_t n0 = 0;
    while(g_running) {
        auto fs = pipe.waitForFrameset(1000);
        if(!fs) continue;
        auto f = fs->getFrame(OB_FRAME_COLOR);
        if(!f) continue;
        auto cf = f->as<ob::VideoFrame>();
        if(cf->getFormat() != OB_FORMAT_MJPG) continue;

        const uint8_t *data = reinterpret_cast<const uint8_t *>(cf->getData());
        size_t         size = cf->getDataSize();

        std::lock_guard<std::mutex> lk(g_mtx);
        g_latest.assign(data, data + size);

        char hdr[128];
        int  hl = std::snprintf(hdr, sizeof(hdr),
                                "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %zu\r\n\r\n", size);
        for(size_t i = 0; i < g_clients.size();) {
            if(send(g_clients[i], hdr, (size_t)hl, MSG_NOSIGNAL) <= 0 ||
               send(g_clients[i], data, size, MSG_NOSIGNAL) <= 0 ||
               send(g_clients[i], "\r\n", 2, MSG_NOSIGNAL) <= 0) {
                std::printf("[stream] client disconnected, total=%zu\n", g_clients.size() - 1);
                dropClient(i);
            }
            else {
                ++i;
            }
        }

        uint64_t n = ++g_frames;
        auto     now = std::chrono::steady_clock::now();
        double   sec = std::chrono::duration<double>(now - t0).count();
        if(sec >= 2.0) {
            g_fps.store((double)(n - n0) / sec);
            n0 = n;
            t0 = now;
        }
    }

    pipe.stop();
    return 0;
}
catch(ob::Error &e) {
    std::printf("SDK error: %s %s\n", e.getFunction(), e.what());
    return 1;
}