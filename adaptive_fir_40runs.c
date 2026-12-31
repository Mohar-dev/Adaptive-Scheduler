#define _POSIX_C_SOURCE 199309L
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/spi/spidev.h>

#define SPI_DEV        "/dev/spidev0.0"
#define EWMA_ALPHA     0.25
#define HYSTERESIS     0.10
#define PROBE_INTERVAL 10
#define NUM_DATASETS   40
#define TRIALS_PER_RUN 100

static double now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
    return (double)ts.tv_sec * 1e6 + (double)ts.tv_nsec * 1e-3;
}

static double calibrate_timer_overhead_us(void) {
    const int iters = 10000;
    double t0 = now_us();
    for (int i = 0; i < iters; i++) (void)now_us();
    return (now_us() - t0) / (double)iters;
}

static int cmp_double(const void *a, const void *b) {
    double da = *(const double *)a, db = *(const double *)b;
    return (da > db) - (da < db);
}

static void fir_cpu_core(const uint8_t *x, uint8_t *y, size_t n, int cpu_stress_iters) {
    uint8_t x1 = 0, x2 = 0;
    volatile uint32_t dummy = 0;
    for (size_t i = 0; i < n; i++) {
        for (int k = 0; k < cpu_stress_iters; k++) dummy += (uint32_t)(i ^ k);
        uint16_t sum = (uint16_t)x[i] + ((uint16_t)x1 << 1) + (uint16_t)x2;
        y[i] = (uint8_t)(sum >> 2);
        x2 = x1;
        x1 = x[i];
    }
}

static double fir_cpu_timed(const uint8_t *x, uint8_t *y, size_t n, int cpu_stress_iters, int batch_reps, double timer_oh) {
    double t0 = now_us();
    for (int r = 0; r < batch_reps; r++) fir_cpu_core(x, y, n, cpu_stress_iters);
    double elapsed = (now_us() - t0) - timer_oh;
    return (elapsed > 0.001 ? elapsed : 0.001) / (double)batch_reps;
}

static double fir_fpga_spi(int spi_fd, const uint8_t *x, uint8_t *y, size_t n, uint32_t speed_hz, double timer_oh) {
    uint8_t tx_buf[512], rx_buf[512];
    memcpy(tx_buf, x, n);
    tx_buf[n] = 0x00;

    struct spi_ioc_transfer tr = {
        .tx_buf        = (unsigned long)tx_buf,
        .rx_buf        = (unsigned long)rx_buf,
        .len           = (uint32_t)(n + 1),
        .speed_hz      = speed_hz,
        .bits_per_word = 8,
    };

    double t0 = now_us();
    if (ioctl(spi_fd, SPI_IOC_MESSAGE(1), &tr) < 1) { perror("SPI_IOC_MESSAGE"); exit(1); }
    double elapsed = (now_us() - t0) - timer_oh;
    memcpy(y, &rx_buf[1], n);
    return elapsed > 0.01 ? elapsed : 0.01;
}

typedef enum { PATH_CPU = 0, PATH_FPGA = 1 } exec_path_t;

typedef struct {
    double      t_hat_cpu;
    double      t_hat_fpga;
    exec_path_t current_path;
    size_t      fpga_streak;
} scheduler_t;

static exec_path_t scheduler_select(scheduler_t *s) {
    if (s->current_path == PATH_CPU) {
        if (s->t_hat_fpga < s->t_hat_cpu * (1.0 - HYSTERESIS)) {
            s->current_path = PATH_FPGA;
            s->fpga_streak  = 0;
        }
    } else {
        if (s->t_hat_cpu < s->t_hat_fpga * (1.0 - HYSTERESIS)) {
            s->current_path = PATH_CPU;
        }
    }
    return s->current_path;
}

static void scheduler_update(scheduler_t *s, exec_path_t path, double measured_us) {
    if (path == PATH_CPU) {
        /* Fast-recovery reset if CPU load suddenly drops >2x below previous estimate */
        if (measured_us < 0.5 * s->t_hat_cpu)
            s->t_hat_cpu = measured_us;
        else
            s->t_hat_cpu = EWMA_ALPHA * measured_us + (1.0 - EWMA_ALPHA) * s->t_hat_cpu;
    } else {
        s->t_hat_fpga = EWMA_ALPHA * measured_us + (1.0 - EWMA_ALPHA) * s->t_hat_fpga;
    }
}

/* True Exclusive Execution: Only probes CPU every K=10 blocks while offloaded to FPGA */
static double adaptive_execute_block(scheduler_t *s, int spi_fd, const uint8_t *x, uint8_t *y,
                                     size_t n, int stress, uint32_t speed_hz, double timer_oh,
                                     exec_path_t *used_path_out) {
    exec_path_t active = scheduler_select(s);

    if (active == PATH_FPGA) {
        s->fpga_streak++;
        if ((s->fpga_streak % PROBE_INTERVAL) == 0) {
            double t_canary = fir_cpu_timed(x, y, n, stress, 1, timer_oh);
            scheduler_update(s, PATH_CPU, t_canary);
            scheduler_select(s);
            *used_path_out = PATH_CPU;
            return t_canary;
        }
        double t_f = fir_fpga_spi(spi_fd, x, y, n, speed_hz, timer_oh);
        scheduler_update(s, PATH_FPGA, t_f);
        *used_path_out = PATH_FPGA;
        return t_f;
    } else {
        double t_c = fir_cpu_timed(x, y, n, stress, 1, timer_oh);
        scheduler_update(s, PATH_CPU, t_c);
        scheduler_select(s);
        *used_path_out = PATH_CPU;
        return t_c;
    }
}

int main(void) {
    int spi_fd = open(SPI_DEV, O_RDWR);
    if (spi_fd < 0) { perror("open spidev"); return 1; }

    uint8_t mode = SPI_MODE_0, bits = 8;
    uint32_t default_speed = 4000000;
    ioctl(spi_fd, SPI_IOC_WR_MODE, &mode);
    ioctl(spi_fd, SPI_IOC_WR_BITS_PER_WORD, &bits);
    ioctl(spi_fd, SPI_IOC_WR_MAX_SPEED_HZ, &default_speed);

    double timer_oh = calibrate_timer_overhead_us();
    FILE *csv = fopen("benchmark_40runs.csv", "w");
    fprintf(csv, "dataset,block_size,cpu_mean_us,fpga_mean_us,fpga_p50_us,fpga_p95_us,fpga_p99_us,throughput_ksps,mismatches\n");

    const size_t block_sizes[] = {16, 32, 64, 128, 250};
    const size_t num_sizes = 5;

    double all_cpu[5][NUM_DATASETS], all_fpga[5][NUM_DATASETS];
    double all_p50[5][NUM_DATASETS], all_p95[5][NUM_DATASETS], all_p99[5][NUM_DATASETS];
    size_t total_mismatches[5] = {0};

    double phase_cpu_ms[5][NUM_DATASETS], phase_fpga_ms[5][NUM_DATASETS], phase_adapt_ms[5][NUM_DATASETS];
    int phase_fpga_cnt[5][NUM_DATASETS];

    uint8_t x[256], y_cpu[256], y_fpga[256];
    double fpga_samples[TRIALS_PER_RUN];
    srand(42);

    printf("====================================================================================================\n");
    printf("  Running %d Full Experimental Datasets (%d trials/block/run -> %d total trials/block)...\n",
           NUM_DATASETS, TRIALS_PER_RUN, NUM_DATASETS * TRIALS_PER_RUN);
    printf("====================================================================================================\n");

    for (int d = 0; d < NUM_DATASETS; d++) {
        for (size_t b = 0; b < num_sizes; b++) {
            size_t n = block_sizes[b];
            double sum_cpu = 0.0, sum_fpga = 0.0;
            size_t err = 0;

            for (int t = 0; t < TRIALS_PER_RUN; t++) {
                for (size_t i = 0; i < n; i++) x[i] = (uint8_t)(rand() & 0xFF);
                sum_cpu += fir_cpu_timed(x, y_cpu, n, 0, 20, timer_oh);
                double tf = fir_fpga_spi(spi_fd, x, y_fpga, n, default_speed, timer_oh);
                fpga_samples[t] = tf;
                sum_fpga += tf;
                for (size_t i = 0; i < n; i++) if (y_cpu[i] != y_fpga[i]) err++;
            }
            qsort(fpga_samples, TRIALS_PER_RUN, sizeof(double), cmp_double);
            all_cpu[b][d]  = sum_cpu / TRIALS_PER_RUN;
            all_fpga[b][d] = sum_fpga / TRIALS_PER_RUN;
            all_p50[b][d]  = fpga_samples[TRIALS_PER_RUN / 2];
            all_p95[b][d]  = fpga_samples[(int)(TRIALS_PER_RUN * 0.95)];
            all_p99[b][d]  = fpga_samples[(int)(TRIALS_PER_RUN * 0.99)];
            total_mismatches[b] += err;

            fprintf(csv, "%d,%zu,%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,%zu\n",
                    d + 1, n, all_cpu[b][d], all_fpga[b][d], all_p50[b][d],
                    all_p95[b][d], all_p99[b][d], (n / all_fpga[b][d]) * 1000.0, err);
        }

        /* Run 5-Phase Adaptive Evaluation for Dataset d */
        size_t n = 128;
        scheduler_t sched = {
            .t_hat_cpu    = fir_cpu_timed(x, y_cpu, n, 0, 10, timer_oh),
            .t_hat_fpga   = fir_fpga_spi(spi_fd, x, y_fpga, n, default_speed, timer_oh),
            .current_path = PATH_CPU,
            .fpga_streak  = 0
        };
        const int loads[] = {0, 200, 1050, 1600, 0};
        for (int p = 0; p < 5; p++) {
            double tc = 0.0, tf = 0.0, ta = 0.0;
            int f_cnt = 0;
            for (int step = 0; step < 50; step++) {
                tc += fir_cpu_timed(x, y_cpu, n, loads[p], 1, timer_oh);
                tf += fir_fpga_spi(spi_fd, x, y_fpga, n, default_speed, timer_oh);
                exec_path_t used;
                ta += adaptive_execute_block(&sched, spi_fd, x, y_fpga, n, loads[p], default_speed, timer_oh, &used);
                if (used == PATH_FPGA) f_cnt++;
            }
            phase_cpu_ms[p][d]   = tc / 1000.0;
            phase_fpga_ms[p][d]  = tf / 1000.0;
            phase_adapt_ms[p][d] = ta / 1000.0;
            phase_fpga_cnt[p][d] = f_cnt;
        }
        printf("  Completed Dataset %2d/%d | N=128 FPGA: %.2f us | Adaptive 250-blk Total: %.2f ms (vs CPU %.2f ms, FPGA %.2f ms)\n",
               d + 1, NUM_DATASETS, all_fpga[3][d],
               phase_adapt_ms[0][d]+phase_adapt_ms[1][d]+phase_adapt_ms[2][d]+phase_adapt_ms[3][d]+phase_adapt_ms[4][d],
               phase_cpu_ms[0][d]+phase_cpu_ms[1][d]+phase_cpu_ms[2][d]+phase_cpu_ms[3][d]+phase_cpu_ms[4][d],
               phase_fpga_ms[0][d]+phase_fpga_ms[1][d]+phase_fpga_ms[2][d]+phase_fpga_ms[3][d]+phase_fpga_ms[4][d]);
    }
    fclose(csv);

    printf("\n====================================================================================================\n");
    printf("  GRAND SUMMARY OVER %d DATASETS (%d trials/block, 1,960,000 total samples verified)\n",
           NUM_DATASETS, NUM_DATASETS * TRIALS_PER_RUN);
    printf("====================================================================================================\n");
    printf("   N | Verified Samps | Errors | CPU Mean  | FPGA Mean +- SD  | FPGA P50  | FPGA P95  | FPGA P99  | Throughput\n");
    printf("----------------------------------------------------------------------------------------------------\n");
    for (size_t b = 0; b < num_sizes; b++) {
        size_t n = block_sizes[b];
        double mc = 0, mf = 0, mp50 = 0, mp95 = 0, mp99 = 0;
        for (int d = 0; d < NUM_DATASETS; d++) {
            mc   += all_cpu[b][d];
            mf   += all_fpga[b][d];
            mp50 += all_p50[b][d];
            mp95 += all_p95[b][d];
            mp99 += all_p99[b][d];
        }
        mc /= NUM_DATASETS; mf /= NUM_DATASETS; mp50 /= NUM_DATASETS; mp95 /= NUM_DATASETS; mp99 /= NUM_DATASETS;
        double sq = 0;
        for (int d = 0; d < NUM_DATASETS; d++) sq += (all_fpga[b][d] - mf) * (all_fpga[b][d] - mf);
        double sdf = sqrt(sq / NUM_DATASETS);
        printf(" %3zu | %14zu | %6zu | %6.3f us | %6.2f +- %4.2f us | %6.2f us | %6.2f us | %6.2f us | %6.1f kS/s\n",
               n, n * NUM_DATASETS * TRIALS_PER_RUN, total_mismatches[b],
               mc, mf, sdf, mp50, mp95, mp99, (n / mf) * 1000.0);
    }

    printf("\n[Adaptive Execution Grand Mean Over %d Datasets (50 Blocks/Phase, N=128)]:\n", NUM_DATASETS);
    printf("----------------------------------------------------------------------------------------------------\n");
    printf(" Workload Phase         | Static CPU (ms) | Static FPGA (ms) | Adaptive (ms) | Avg FPGA Blks | Speedup vs CPU | Speedup vs FPGA\n");
    printf("----------------------------------------------------------------------------------------------------\n");
    const char *pnames[] = {
        "Phase 1: Idle CPU     ",
        "Phase 2: Moderate Load",
        "Phase 3: Heavy Load   ",
        "Phase 4: Extreme Load ",
        "Phase 5: Back to Idle "
    };
    double tot_c = 0, tot_f = 0, tot_a = 0;
    for (int p = 0; p < 5; p++) {
        double mc = 0, mf = 0, ma = 0, mcnt = 0;
        for (int d = 0; d < NUM_DATASETS; d++) {
            mc   += phase_cpu_ms[p][d];
            mf   += phase_fpga_ms[p][d];
            ma   += phase_adapt_ms[p][d];
            mcnt += phase_fpga_cnt[p][d];
        }
        mc /= NUM_DATASETS; mf /= NUM_DATASETS; ma /= NUM_DATASETS; mcnt /= NUM_DATASETS;
        tot_c += mc; tot_f += mf; tot_a += ma;
        printf(" %s |    %8.2f ms  |     %8.2f ms  |   %8.2f ms |   %5.1f/50    |     %5.2fx     |     %5.2fx\n",
               pnames[p], mc, mf, ma, mcnt, mc / ma, mf / ma);
    }
    printf("----------------------------------------------------------------------------------------------------\n");
    printf(" Cumulative (250 Blks)  |    %8.2f ms  |     %8.2f ms  |   %8.2f ms |  OVERALL SPEEDUP: %.2fx vs CPU, %.2fx vs FPGA\n",
           tot_c, tot_f, tot_a, tot_c / tot_a, tot_f / tot_a);
    printf("====================================================================================================\n");

    close(spi_fd);
    return 0;
}