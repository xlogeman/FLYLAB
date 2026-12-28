#pragma once
#include <algorithm>
#include <cstdint>
#include <ctime>
#include <fstream>
#include <sstream>
#include <vector>
#include <unistd.h>

// 采样统计工具:
//   TopicWindow  单话题一个统计窗口内的条数/频率/最大间隔/时间戳回退数/缺时间戳数,
//                以及接收时刻与源时间戳偏差 (ros-stamp) 的 P50/P95/P99 (非纯传输延迟)
//   SystemSample 从 /proc 采整机 CPU 与本进程 CPU/内存, 与上一次采样做差得窗口均值
struct TopicWindow {
  int64_t last = -1, prev = 0, max_gap = -1;   // last=-1 表示窗口内还没收到过
  unsigned count = 0, missing = 0, backwards = 0;
  std::vector<double> offsets;

  void add(int64_t t, int64_t ros, int64_t stamp) {
    if (last >= 0) {
      max_gap = std::max(max_gap, t - last);
      backwards += stamp < prev;               // 源时间戳回退 (仿真重置/时钟同步问题)
    }
    ++count;
    if (stamp > 0 && ros > 0) offsets.push_back((ros - stamp) / 1e6);
    else ++missing;
    last = t;
    prev = stamp;
  }

  // 输出一行 timing.csv 并把窗口计数清零 (累计字段仅 last/prev 保留)
  std::string finish(int64_t t, int64_t duration, const std::string &topic) {
    std::ostringstream out;
    out << t << ',' << topic << ',' << duration << ',' << count << ','
        << count * 1e9 / duration << ',';
    if (last >= 0) out << (t - last) / 1e6;
    out << ',';
    if (max_gap >= 0) out << max_gap / 1e6;
    out << ',' << backwards << ',' << missing;
    std::sort(offsets.begin(), offsets.end());
    // 最近邻分位数; 空窗口输出空字段, 摘要端按缺失处理
    for (auto p : {50, 95, 99}) {
      out << ',';
      if (!offsets.empty()) out << offsets[(offsets.size()*p - 1)/100];
    }
    offsets.clear();
    count = missing = backwards = 0;
    max_gap = -1;
    return out.str();
  }
};

struct SystemSample {
  uint64_t total = 0, idle = 0;
  std::clock_t process = std::clock();
  SystemSample() {
    std::ifstream stat("/proc/stat");
    std::string label;
    uint64_t user, nice, kernel, wait, irq, soft, steal;
    if (stat >> label >> user >> nice >> kernel >> idle >> wait >> irq >> soft >> steal) {
      idle += wait;   // iowait 计入空闲, 与常见 CPU 占用口径一致
      total = user + nice + kernel + idle + irq + soft + steal;
    }
  }
  void append(std::ostream &out, const SystemSample &before, int64_t dt) const {
    if (before.total && total > before.total && idle >= before.idle)
      out << 100.0 * (1.0 - double(idle-before.idle)/(total-before.total));
    out << ',';
    if (before.process >= 0 && process >= before.process)
      out << 100.0 * (process-before.process) / CLOCKS_PER_SEC * 1e9 / dt;
    out << ',';
    std::ifstream mem("/proc/meminfo");
    std::string line;
    while (std::getline(mem, line)) {
      if (line.find("MemAvailable:") == 0) {
        std::istringstream(line.substr(13)) >> line;
        out << line;
        break;
      }
    }
    out << ',';
    uint64_t pages, rss;
    if (std::ifstream("/proc/self/statm") >> pages >> rss)
      out << rss * sysconf(_SC_PAGESIZE) / 1024;
  }
};
