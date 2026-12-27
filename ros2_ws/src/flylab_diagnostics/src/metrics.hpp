#pragma once
#include <algorithm>
#include <cstdint>
#include <ctime>
#include <fstream>
#include <sstream>
#include <vector>
#include <unistd.h>

struct TopicWindow {
  int64_t last = -1, prev = 0, max_gap = -1;
  unsigned count = 0, missing = 0, backwards = 0;
  std::vector<double> offsets;

  void add(int64_t t, int64_t ros, int64_t stamp) {
    if (last >= 0) {
      max_gap = std::max(max_gap, t - last);
      backwards += stamp < prev;
    }
    ++count;
    if (stamp > 0 && ros > 0) offsets.push_back((ros - stamp) / 1e6);
    else ++missing;
    last = t;
    prev = stamp;
  }

  std::string finish(int64_t t, int64_t duration, const std::string &topic) {
    std::ostringstream out;
    out << t << ',' << topic << ',' << duration << ',' << count << ','
        << count * 1e9 / duration << ',';
    if (last >= 0) out << (t - last) / 1e6;
    out << ',';
    if (max_gap >= 0) out << max_gap / 1e6;
    out << ',' << backwards << ',' << missing;
    std::sort(offsets.begin(), offsets.end());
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
      idle += wait;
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
