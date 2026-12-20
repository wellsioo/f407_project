
/**
 * @file
 * @brief Linux 非阻塞串口与本地调试页面的 HTTP 传输。
 */
#pragma once
#include "core.hpp"
#include <termios.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <fcntl.h>
#include <chrono>
#include <stdexcept>
#include <cstring>
#include <cerrno>

namespace gx {

/**
 * @brief 获取单调时钟时间，仅用于计算间隔。
 *
 * @return 秒数
 */
inline double tick() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

/// @brief 持有独占锁的非阻塞串口，析构时释放文件描述符。
struct Serial {
    int fd = -1;

    /// @brief 关闭已打开的设备并恢复未连接状态。
    void reset() {
        if (fd >= 0)
            ::close(fd);
        fd = -1;
    }

    /// @brief 释放串口。
    ~Serial() {
        reset();
    }

    /**
 * @brief 关闭旧连接并按 115200 波特率、8 位数据位配置设备。
 *
 * @param[in]  path  设备路径
 *
 * @throws std::runtime_error 打开、加锁或配置失败
 */
    void start(const std::string &path) {
        reset();
        fd = open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        termios t{};
        if (fd < 0 || flock(fd, LOCK_EX | LOCK_NB) || tcgetattr(fd, &t)) {
            int e = errno;
            reset();
            throw std::runtime_error(path + " " + strerror(e));
        }
        cfmakeraw(&t);
        t.c_cflag = CS8 | CREAD | CLOCAL;
        cfsetspeed(&t, B115200);
        if (tcsetattr(fd, TCSAFLUSH, &t)) {
            reset();
            throw std::runtime_error("TTY config");
        }
    }

    /**
 * @brief 一次写入完整字节序列。
 *
 * @param[in]  b  已编码的帧
 *
 * @throws std::runtime_error 设备关闭、写入失败或短写
 */
    void send(const B &b) {
        if (fd < 0 || write(fd, b.data(), b.size()) != ssize_t(b.size()))
            throw std::runtime_error("UART write");
    }

    /**
 * @brief 非阻塞读取至多 4096 字节，暂时无数据时返回。
 *
 * @tparam     F   可调用对象类型
 * @param[in]  fn  逐字节处理函数
 *
 * @throws std::runtime_error 设备断开或读取失败
 */
    template <class F> void read_some(F fn) {
        uint8_t a[4096];
        auto n = read(fd, a, sizeof a);
        if (n < 0 && (errno == EAGAIN || errno == EINTR))
            return;
        if (n <= 0)
            throw std::runtime_error("UART disconnected");
        for (int i = 0; i < n; i++)
            fn(a[i]);
    }
};

/// @brief 仅监听回环地址的调试服务，通过 SSH 隧道访问。
struct Http {
    int fd;

    struct Client {
        double start;
        std::string data;
    };

    std::map<int, Client> clients;

    /**
 * @brief 绑定 127.0.0.1 的 8788 端口。
 *
 * @throws std::runtime_error 绑定或监听失败
 */
    Http() {
        fd = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK, 0);
        int one = 1;
        setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_port = htons(8788);
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (bind(fd, (sockaddr *)&a, sizeof(a)) || listen(fd, 12))
            throw std::runtime_error("127.0.0.1:8788 unavailable");
    }

    /// @brief 关闭所有客户端及监听套接字。
    ~Http() {
        for (auto &kv : clients)
            close(kv.first);
        close(fd);
    }

    /**
 * @brief 处理待接收的请求，超时或请求过大时关闭连接。
 *
 * @tparam     F        可调用对象类型
 * @param[in]  handler  接收小写请求头和原始正文，空响应表示请求无效
 */
    template <class F> void poll(F handler) {
        if (clients.size() < 16) {
            int c = accept4(fd, nullptr, nullptr, SOCK_NONBLOCK);
            if (c >= 0)
                clients[c] = {tick(), {}};
        }
        for (auto i = clients.begin(); i != clients.end();) {
            int c = i->first;
            auto &buf = i->second.data;
            char b[4096];
            int n = recv(c, b, sizeof b, 0);
            if (n > 0)
                buf.append(b, n);
            if (tick() - i->second.start < 2 && buf.size() < 8192 && n != 0) {
                auto sep = buf.find("\r\n\r\n");
                if (sep == std::string::npos) {
                    ++i;
                    continue;
                }
                auto h = buf.substr(0, sep + 2);
                for (auto &v : h)
                    v = std::tolower((unsigned char)v);
                auto body = buf.substr(sep + 4);
                auto k = h.find("\r\ncontent-length:");
                if (k != std::string::npos &&
                    body.size() < strtoul(h.c_str() + k + 17, nullptr, 10)) {
                    ++i;
                    continue;
                }
                std::string result;
                bool page = h.find("get / ") == 0;
                try {
                    result = handler(h, body);
                } catch (...) {
                    result.clear();
                }
                std::string reply =
                    "HTTP/1.1 " + std::string(result.empty() ? "400 Bad Request" : "200 OK") +
                    "\r\nConnection: close\r\nCache-Control: no-store\r\nContent-Type: " +
                    (page ? "text/html" : "application/json") +
                    "; charset=utf-8\r\nContent-Length: " + std::to_string(result.size()) +
                    "\r\n\r\n" + result;
                send(c, reply.data(), reply.size(), MSG_NOSIGNAL);
            }
            close(c);
            i = clients.erase(i);
        }
    }
};
} // namespace gx
