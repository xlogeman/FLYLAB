/**
 * StatusBoard —— SUPER 终端状态板 (flylab 定制, 非上游代码).
 *
 * 把规划器的高频打印改造成一块"原位刷新"的终端表格 (类似 top/htop):
 * 固定几行状态 + 最近事件环形缓冲, 每 250ms 整帧重画, 不再刷屏.
 *
 * 工作方式:
 *  - stdout 是 TTY 时启用 ANSI 备用屏 (\x1b[?1049h), 表格常驻顶部;
 *    少数未挂钩的低频打印会落在表格下方的自由滚动区.
 *  - stdout 非 TTY (被地面站捕获 / 重定向到文件) 时保持禁用: active()
 *    为 false, 所有挂钩点自动回退为原始打印, 行为与上游一致.
 *  - 配置开关: fsm/status_board_en (yaml), 在 fsm_ros2 init() 里 enable().
 *  - 事件日志 (flylab 定制): fsm/status_board_log 指定文件路径, enable 时清空
 *    重写同一份, 事件全量落盘 (终端上只滚动显示最近 kEventRows 条).
 *
 * 挂钩点清单 (active() 时改调本类, 否则走原始打印):
 *  - ros2_interface.hpp  info/warn/error/fatal (所有经 ros_ptr_ 的消息)
 *  - fsm.cpp             心跳/状态切换/目标接收/PlanFromRest 失败/Traj finish
 *  - super_planner.cpp   A* 降级路径搜索三处
 *  - ciri.cpp            CIRI 走廊膨胀无解警告
 *  - exp_traj_optimizer_s4.cpp  MINCO 优化失败
 */
#ifndef SUPER_STATUS_BOARD_HPP
#define SUPER_STATUS_BOARD_HPP

#include <atomic>
#include <array>
#include <chrono>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <csignal>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <fcntl.h>
#include <unistd.h>
#include <vector>

#include <fmt/format.h>

namespace super_planner {

    class StatusBoard {
    public:
        enum class Level { INFO, OK, WARN, ERROR };

        static StatusBoard &instance() {
            static StatusBoard inst;
            return inst;
        }

        StatusBoard() = default;
        StatusBoard(const StatusBoard &) = delete;
        StatusBoard &operator=(const StatusBoard &) = delete;

        /// 尝试启用 (flylab 定制):
        ///  - tty_path 非空: 直接写该终端设备 (GCS 通过 board_tty:=/dev/pts/N
        ///    传入自己的终端, 绕过 ros2 launch 给节点 stdout 的管道 —— 管道上
        ///    isatty 恒为假, 且 ANSI 原位刷新经 launch 会被打上 [节点-序号] 前缀).
        ///  - 否则回退 stdout, 且 stdout 必须是 TTY.
        ///  两者都不满足时保持禁用: active() 为 false, 各挂钩点回退原始日志.
        void enable(const std::string &tty_path = "",
                    const std::string &log_path = "") {
            std::lock_guard<std::mutex> lk(mtx_);
            if (enabled_) return;
            FILE *out = nullptr;
            if (!tty_path.empty()) {
                int fd = ::open(tty_path.c_str(), O_WRONLY);
                if (fd >= 0) {
                    out = ::fdopen(fd, "w");
                }
            } else if (isatty(fileno(stdout))) {
                out = stdout;
            }
            if (!out) return;
            out_ = out;
            enabled_ = true;
            running_ = true;
            if (!log_path.empty()) openLogFile(log_path);
            // 异常退出兜底: SIGTERM/atexit 恢复终端主屏, 避免终端卡在备用屏
            std::signal(SIGTERM, &StatusBoard::sigHandler);
            std::atexit(&StatusBoard::atExitRestore);
            fmt::print(out_, " -- [StatusBoard] 状态板已启用 (输出终端: {}),"
                             "本终端将只显示状态表格 (节点退出自动恢复)\n",
                       tty_path.empty() ? "stdout" : tty_path);
            fflush(out_);
            renderer_ = std::thread(&StatusBoard::renderLoop, this);
        }

        /// 停止渲染并恢复终端主屏. Fsm 析构时调用.
        void shutdown() {
            {
                std::lock_guard<std::mutex> lk(mtx_);
                if (!enabled_) return;
                enabled_ = false;
                running_ = false;
            }
            if (renderer_.joinable()) renderer_.join();
            if (out_) {
                fmt::print(out_, "\x1b[?1049l");
                fflush(out_);
                if (out_ != stdout) fclose(out_);
                out_ = nullptr;
            }
            if (log_) {
                fclose(log_);
                log_ = nullptr;
            }
            if (!log_path_.empty()) {
                fmt::print(" -- [StatusBoard] 事件日志已保存: {} (共 {} 条)\n",
                           log_path_, log_count_);
            }
        }

        bool active() const { return enabled_ && running_; }

        // ---------- 状态字段 (渲染线程与业务线程共享, mutex 保护) ----------

        void setFsmState(const std::string &s) {
            std::lock_guard<std::mutex> lk(mtx_);
            fsm_state_ = s;
        }

        void setOdomOk(bool ok) {
            std::lock_guard<std::mutex> lk(mtx_);
            odom_ok_ = ok;
        }

        void setRobot(double px, double py, double pz, double vel_norm) {
            std::lock_guard<std::mutex> lk(mtx_);
            p_ = {px, py, pz};
            vel_ = vel_norm;
        }

        void setGoal(double gx, double gy, double gz, double goal_yaw) {
            std::lock_guard<std::mutex> lk(mtx_);
            has_goal_ = true;
            goal_ = {gx, gy, gz};
            goal_yaw_ = goal_yaw;
        }

        /// 一次重规划结束: ok=成功与否, ret=RET_CODE_STR, sfc=走廊段数, ms=总耗时
        void setReplan(bool ok, const std::string &ret, int sfc_pieces, double ms) {
            std::lock_guard<std::mutex> lk(mtx_);
            if (ok) replan_ok_++; else replan_fail_++;
            last_ret_ = ret;
            sfc_pieces_ = sfc_pieces;
            replan_ms_ = ms;
        }

        /// 仅更新返回码显示, 不计入成功/失败统计 (NEW_TRAJ 等中性结果用);
        /// sfc_pieces 传 -2 表示不更新, ms 传负数表示不更新
        void setLastRet(const std::string &ret, int sfc_pieces = -2, double ms = -1) {
            std::lock_guard<std::mutex> lk(mtx_);
            last_ret_ = ret;
            if (sfc_pieces != -2) sfc_pieces_ = sfc_pieces;
            if (ms >= 0) replan_ms_ = ms;
        }

        /// 追加一条事件 (打印行已格式化, 这里只收最终文本)
        void event(Level lvl, const std::string &msg) {
            std::lock_guard<std::mutex> lk(mtx_);
            events_.push_back({nowHms(), lvl, trimMsg(msg)});
            while (events_.size() > kEventRows) events_.pop_front();
            // 事件全量落盘: 终端上只滚动显示最近 kEventRows 条, 文件里不丢
            if (log_) {
                fmt::print(log_, "{} [{}] {}\n", events_.back().hms, lvlName(lvl),
                           events_.back().msg);
                log_count_++;
                fflush(log_);
            }
        }

        /// 带格式化参数的事件
        template <typename... Args>
        void event(Level lvl, fmt::format_string<Args...> f, Args &&...args) {
            event(lvl, fmt::format(f, std::forward<Args>(args)...));
        }

        /// 去掉 SUPER 消息惯用的 " -- [前缀] " 装饰, 便于在事件行紧凑显示
        static std::string trimMsg(const std::string &s) {
            std::string m = s;
            if (m.size() >= 4 && m.compare(0, 4, " -- ") == 0) m = m.substr(4);
            // 去掉开头的 "[SUPER]" 总标签 (模块标签保留), 节省事件行宽度
            if (m.compare(0, 8, "[SUPER] ") == 0) m = m.substr(8);
            // 压缩 "[SUPER] in [X]:" 前缀为 "[X]", 节省事件行宽度
            size_t pos = m.find(" in [");
            if (pos != std::string::npos) {
                size_t close = m.find(']', pos + 5);
                if (close != std::string::npos) {
                    std::string tag = m.substr(pos + 5, close - pos - 5);
                    std::string rest = m.substr(close + 1);
                    if (!rest.empty() && rest[0] == ':') rest = rest.substr(1);
                    m = m.substr(0, pos) + "[" + tag + "]" + rest;
                }
            }
            while (!m.empty() && (m.back() == '\n' || m.back() == ' ')) m.pop_back();
            return m;
        }

    private:
        struct Event {
            std::string hms;
            Level lvl;
            std::string msg;
        };

        static constexpr int kEventRows = 16;

        /// SIGTERM 兜底: 先恢复终端主屏再按默认行为终止 (异步信号安全, 只用 write)
        static void sigHandler(int) {
            FILE *out = instance().out_;
            if (out) {
                static const char seq[] = "\x1b[?1049l";
                ssize_t n = ::write(fileno(out), seq, sizeof(seq) - 1);
                (void) n;
            }
            std::signal(SIGTERM, SIG_DFL);
            raise(SIGTERM);
        }

        /// 正常退出路径兜底 (rclcpp SIGINT → executor 退出 → exit())
        static void atExitRestore() {
            auto &sb = instance();
            if (sb.out_) {
                fmt::print(sb.out_, "\x1b[?1049l");
                fflush(sb.out_);
            }
        }

        static std::string nowHms() {
            auto t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
            struct tm tm_buf;
            localtime_r(&t, &tm_buf);
            char buf[16];
            strftime(buf, sizeof(buf), "%H:%M:%S", &tm_buf);
            return buf;
        }

        // ---- 显示宽度工具: CJK 等宽字符按 2 列计, 其余按 1 列; 跳过 ANSI 颜色码 ----
        static int dispWidth(const std::string &s) {
            int w = 0;
            for (size_t i = 0; i < s.size();) {
                unsigned char c = s[i];
                if (c == 0x1b) {              // ANSI CSI 序列 (颜色码), 不占显示宽度
                    size_t j = i + 1;
                    if (j < s.size() && s[j] == '[') {
                        j++;
                        while (j < s.size() && !isalpha((unsigned char) s[j])) j++;
                        if (j < s.size()) j++;  // 吃掉结尾字母 (m/K/H...)
                        i = j;
                        continue;
                    }
                    i++;
                    continue;
                }
                int len = 1;
                if ((c & 0xE0) == 0xC0) len = 2;
                else if ((c & 0xF0) == 0xE0) len = 3;
                else if ((c & 0xF8) == 0xF0) len = 4;
                if (i + len > s.size()) break;
                if (len == 3) {
                    unsigned cp = ((c & 0x0F) << 12) | ((s[i + 1] & 0x3F) << 6) | (s[i + 2] & 0x3F);
                    // CJK 统一表意文字/全角标点区按 2 列
                    if (cp >= 0x2E80 && cp <= 0xA4CF && !(cp >= 0x303F && cp <= 0x3040)) w += 2;
                    else w += 1;
                } else if (len == 4) {
                    w += 2;
                } else {
                    w += 1;
                }
                i += len;
            }
            return w;
        }

        /// 按显示宽度截断, 尾部加省略号
        static std::string clip(const std::string &s, int max_w) {
            if (dispWidth(s) <= max_w) return s;
            std::string out;
            int w = 0;
            for (size_t i = 0; i < s.size();) {
                int len = 1;
                unsigned char c = s[i];
                if ((c & 0xE0) == 0xC0) len = 2;
                else if ((c & 0xF0) == 0xE0) len = 3;
                else if ((c & 0xF8) == 0xF0) len = 4;
                if (i + len > s.size()) break;
                int cw = (len >= 3) ? 2 : 1;
                if (w + cw > max_w - 1) break;
                out.append(s, i, len);
                w += cw;
                i += len;
            }
            return out + "…";
        }

        /// 补齐/裁剪到指定显示宽度 (超宽裁断, 不足补空格), 供画右边框用
        static std::string padCjk(const std::string &s, int w) {
            int dw = dispWidth(s);
            if (dw > w) return clip(s, w);
            return s + std::string(w - dw, ' ');
        }

        /// 无省略号截断: 取显示宽度 <= w 的前缀
        static std::string cutWidth(const std::string &s, int w) {
            std::string out;
            int cw = 0;
            for (size_t i = 0; i < s.size();) {
                unsigned char c = s[i];
                int len = 1;
                if ((c & 0xE0) == 0xC0) len = 2;
                else if ((c & 0xF0) == 0xE0) len = 3;
                else if ((c & 0xF8) == 0xF0) len = 4;
                if (i + len > s.size()) break;
                int chw = (len >= 3) ? 2 : 1;
                if (cw + chw > w) break;
                out.append(s, i, len);
                cw += chw;
                i += len;
            }
            return out;
        }

        /// 事件消息按显示宽度折行 (首行宽度 first_w, 续行 rest_w, 最多 4 行,
        /// 超长在末尾补省略号)
        static std::vector<std::string> wrapMsg(const std::string &s,
                                                int first_w, int rest_w) {
            std::vector<std::string> out;
            int w = first_w;
            size_t i = 0;
            while (i < s.size() && (int) out.size() < 4) {
                std::string chunk = cutWidth(s.substr(i), w);
                if (chunk.empty()) break;
                out.push_back(chunk);
                i += chunk.size();
                w = rest_w;
                while (i < s.size() && s[i] == ' ') i++;
            }
            if (!out.empty() && !cutWidth(s, 100000).empty()
                && dispWidth(s) > first_w + 3 * rest_w) {
                // 超过 4 行: 末行补省略号提示截断
                out.back() = cutWidth(out.back(), (int) dispWidth(out.back()) - 1) + "…";
            }
            return out;
        }

        static const char *lvlTag(Level l) {
            switch (l) {
                case Level::OK:    return " [OK]  ";
                case Level::WARN:  return " [WARN] ";
                case Level::ERROR: return " [ERR]  ";
                default:           return " [INFO] ";
            }
        }

        static const char *lvlName(Level l) {
            switch (l) {
                case Level::OK:    return "OK";
                case Level::WARN:  return "WARN";
                case Level::ERROR: return "ERR";
                default:           return "INFO";
            }
        }

        static const char *lvlColor(Level l) {
            switch (l) {
                case Level::OK:    return "\x1b[32m";
                case Level::WARN:  return "\x1b[33m";
                case Level::ERROR: return "\x1b[31m";
                default:           return "\x1b[36m";
            }
        }

        /// 打开事件日志文件 (flylab 定制): "w" 方式打开即清空, 每次运行重写同一份
        void openLogFile(const std::string &path) {
            log_ = fopen(path.c_str(), "w");
            if (!log_) {
                fmt::print(out_, " -- [StatusBoard] 事件日志打开失败: {}\n", path);
                return;
            }
            log_path_ = path;
            log_count_ = 0;
            auto t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
            struct tm tm_buf;
            localtime_r(&t, &tm_buf);
            char buf[32];
            strftime(buf, sizeof(buf), "%F %T", &tm_buf);
            fmt::print(log_, "=== SUPER 事件日志 | 本次运行开始 {} ===\n", buf);
            fflush(log_);
        }

        void renderLoop() {
            fmt::print(out_, "\x1b[?1049h\x1b[2J");
            fflush(out_);
            while (running_) {
                writeFrame();
                std::this_thread::sleep_for(std::chrono::milliseconds(250));
            }
        }

        void writeFrame() {
            // 版面: 总宽 87 列, 内部 85 列; 状态区左右两栏 (42/38 列) 用竖线分割
            const int kInnerW = 85;
            std::string f = "\x1b[H";

            auto dashes = [](int n) { return std::string(std::max(0, n), '-'); };

            // 标题行: +---- SUPER 状态板 | hh:mm:ss | 运行 Ns -------+
            std::string title_text = fmt::format("---- SUPER 状态板 | {} | 运行 {:.0f}s ",
                                                 nowHms(), uptimeSec());
            f += fmt::format("\x1b[1m+{}+\x1b[0m\x1b[K\n",
                             title_text + dashes(kInnerW - (int) dispWidth(title_text)));

            // 状态区: 左右两栏, 中间竖线分割
            auto twoCol = [&](const std::string &left, const std::string &right) {
                f += fmt::format("| {} | {} |\x1b[K\n",
                                 padCjk(left, 42), padCjk(right, 38));
            };
            std::vector<std::pair<std::string, std::string>> rows;
            {
                std::lock_guard<std::mutex> lk(mtx_);
                const char *odom = odom_ok_ ? "\x1b[32m正常\x1b[0m" : "\x1b[31m丢失\x1b[0m";
                rows.emplace_back("状态    " + fsm_state_, "链路 ODOM " + std::string(odom));
                rows.emplace_back(
                        fmt::format("位置    [{:8.3f} {:8.3f} {:8.3f}] m", p_[0], p_[1], p_[2]),
                        fmt::format("速度 {:5.2f} m/s", vel_));
                if (has_goal_) {
                    std::string yaw = std::isnan(goal_yaw_)
                                      ? std::string("无")
                                      : fmt::format("{:7.1f}°", goal_yaw_ * 57.2957795);
                    rows.emplace_back(
                            fmt::format("目标    [{:8.3f} {:8.3f} {:8.3f}] m",
                                        goal_[0], goal_[1], goal_[2]),
                            "yaw " + yaw);
                } else {
                    rows.emplace_back("目标    未设置", "");
                }
                std::string sfc = (sfc_pieces_ >= 0)
                                  ? fmt::format("走廊 {} 段", sfc_pieces_) : std::string("走廊 -");
                rows.emplace_back(
                        fmt::format("重规划  成功 {:<4} 失败 {:<4} 上次 {}", replan_ok_, replan_fail_, last_ret_),
                        fmt::format("耗时 {:5.2f} ms  {}", replan_ms_, sfc));
            }
            for (const auto &r: rows) twoCol(r.first, r.second);

            // 事件区分隔线
            std::string ev_title = "---- 最近事件 ";
            f += fmt::format("\x1b[2m+{}+\x1b[0m\x1b[K\n",
                             ev_title + dashes(kInnerW - (int) dispWidth(ev_title)));

            // 事件区: | 内容(83列) |
            std::deque<Event> evs;
            {
                std::lock_guard<std::mutex> lk(mtx_);
                evs = events_;
            }
            // 折行渲染: 长事件占多行 (首行带时间戳/级别, 续行缩进),
            // 事件行总数固定 kEventRows, 装不下的更旧事件丢弃
            const int contentW = kInnerW - 2;
            struct EvLine {
                const Event *e;
                std::string text;
            };
            std::vector<EvLine> drawn;
            for (auto it = evs.rbegin(); it != evs.rend(); ++it) {
                if ((int) drawn.size() >= kEventRows) break;
                std::string head = it->hms + lvlTag(it->lvl);
                auto chunks = wrapMsg(it->msg, contentW - (int) dispWidth(head),
                                      contentW - 5);
                for (size_t ci = 0; ci < chunks.size(); ci++) {
                    if ((int) drawn.size() >= kEventRows) break;
                    drawn.push_back({&*it, ci == 0 ? head + chunks[ci]
                                                   : std::string("  .. ") + chunks[ci]});
                }
            }
            for (int i = 0; i < kEventRows; i++) {
                if (i < (int) drawn.size()) {
                    const auto &dl = drawn[i];
                    f += fmt::format("{}| {} |\x1b[0m\x1b[K\n", lvlColor(dl.e->lvl),
                                     padCjk(dl.text, contentW));
                } else {
                    f += fmt::format("| {} |\x1b[K\n", std::string(contentW, ' '));
                }
            }
            // 底部横线: 与表格以外的自由输出区划界 (未挂钩的零星打印落在这条线以下)
            f += fmt::format("\x1b[2m+{}+\x1b[0m\x1b[K\n", dashes(kInnerW));
            fmt::print(out_, "{}", f);
            fflush(out_);
        }

        double uptimeSec() {
            auto d = std::chrono::steady_clock::now() - start_;
            return std::chrono::duration<double>(d).count();
        }

        std::mutex mtx_;
        std::atomic<bool> enabled_{false};
        std::atomic<bool> running_{false};
        std::thread renderer_;
        FILE *out_{nullptr};
        FILE *log_{nullptr};
        std::string log_path_;
        long log_count_{0};
        std::chrono::steady_clock::time_point start_{std::chrono::steady_clock::now()};

        std::string fsm_state_{"INIT"};
        bool odom_ok_{false};
        bool has_goal_{false};
        std::array<double, 3> p_{0, 0, 0};
        std::array<double, 3> goal_{0, 0, 0};
        double vel_{0}, goal_yaw_{0};
        long replan_ok_{0}, replan_fail_{0};
        int sfc_pieces_{-1};
        double replan_ms_{0};
        std::string last_ret_{"-"};
        std::deque<Event> events_;
    };

} // namespace super_planner

#endif //SUPER_STATUS_BOARD_HPP
