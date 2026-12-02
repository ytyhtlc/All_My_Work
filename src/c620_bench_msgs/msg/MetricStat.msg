# Distribution of one timing metric over BenchMetrics.window_s (nearest-rank percentiles).
string name
string unit
string semantics      # which timestamps the value is the difference of
uint32 count
float64 mean
float64 p50
float64 p95
float64 p99
float64 max
float64 threshold     # 0 = no alert
string threshold_stat # statistic compared with threshold (p99 or max)
bool alert
